/**
 * rbot Ultra-Performance 60FPS Industrial Robot Simulator
 * FEATURE: 5cm High-Precision Target Pin Docking & Restored High-Tech Industrial UI
 *
 * Developed for Robolabs AI (rlxai)
 */

class RobotSimulation {
    constructor(simCanvas, slamCanvas) {
        this.simCanvas = simCanvas;
        this.simCtx = simCanvas.getContext('2d');
        this.slamCanvas = slamCanvas;
        this.slamCtx = slamCanvas.getContext('2d');

        // World Dimensions
        this.worldWidth = 16.0;  // meters
        this.worldHeight = 16.0; // meters

        // Robot State (Humanoid Bipedal Robot)
        this.robot = {
            x: 2.0,
            y: 2.0,
            theta: 0.0,
            radius: 0.35,          // 70cm footprint
            diameter: 0.70,
            safetyMargin2cm: 0.02, // 2cm Ultra-close stopping guard
            minPassableGap: 0.85,
            v: 0.0,
            w: 0.0,
            targetV: 0.0,
            targetW: 0.0,
            maxV: 1.6,
            maxW: 4.0,             // Angular rotation speed (up to 8.0 rad/s)
            accelV: 4.0,
            accelW: 12.0,
            status: 'IDLE',
            walkPhase: 0.0,
            armSwing: 0.0,
            legStride: 0.0,
            lidarRotation: 0.0
        };

        // Navigation Target & Path State
        this.autoPatrol = false;
        this.targetLocation = null;
        this.globalPath = [];
        this.pathIndex = 0;
        this.navStats = {
            remainingDist: 0.0,
            etaSec: 0.0,
            pathNodeCount: 0
        };

        // AI Gap Measurement State
        this.gapAnalysis = {
            gaps: [],
            activeCorridor: null
        };

        // LiDAR Sensor Specifications
        this.lidar = {
            numRays: 72,
            maxRange: 9.0,
            minRange: 0.02,
            fov: Math.PI * 2,
            scans: [],
            wavePulse: 0.0,
            waveSpeed: 6.0
        };

        // Proximity Diagnostics
        this.proximity = {
            front: 9.0, rear: 9.0, left: 9.0, right: 9.0,
            closest: 9.0, closestAngle: 0.0, riskLevel: 'SAFE'
        };

        // SLAM Occupancy Grid Map
        this.gridResolution = 0.1;
        this.gridCols = Math.floor(this.worldWidth / this.gridResolution);
        this.gridRows = Math.floor(this.worldHeight / this.gridResolution);
        this.occupancyGrid = new Float32Array(this.gridCols * this.gridRows).fill(0.5);

        // Stuck Recovery State
        this.stuckState = {
            lastX: 2.0, lastY: 2.0, stuckTimer: 0.0,
            recoveryPhase: 'NONE', recoveryTimer: 0.0, rotateDir: 1.0
        };

        // Industrial Obstacles & Dynamic Bots
        this.obstacles = [];
        this.dynamicObstacles = [];
        this.industrialDecorations = [];
        this.loadWorld('industry_warehouse');

        // Timing Tickers
        this.lastTime = performance.now();
        this.lastPhysicsTick = performance.now();
        this.isEStop = false;

        this.onLog = null;
        this.onTelemetryUpdate = null;
        this.onProximityUpdate = null;
        this.onNavStatsUpdate = null;
        this.onGapAnalysisUpdate = null;
    }

    loadWorld(worldName) {
        this.obstacles = [];
        this.dynamicObstacles = [];
        this.industrialDecorations = [];

        const w = this.worldWidth;
        const h = this.worldHeight;
        const thickness = 0.3;

        // Outer Bounding Walls
        this.obstacles.push(
            { id: 'W1', x: w/2, y: thickness/2, width: w, height: thickness, type: 'wall' },
            { id: 'W2', x: w/2, y: h - thickness/2, width: w, height: thickness, type: 'wall' },
            { id: 'W3', x: thickness/2, y: h/2, width: thickness, height: h, type: 'wall' },
            { id: 'W4', x: w - thickness/2, y: h/2, width: thickness, height: h, type: 'wall' }
        );

        // Storage Racks & Machinery
        this.obstacles.push(
            { id: 'R1', x: 3.8, y: 4.5, width: 0.8, height: 5.5, type: 'rack', label: 'RACK-A1' },
            { id: 'R2', x: 6.8, y: 4.5, width: 0.8, height: 5.5, type: 'rack', label: 'RACK-A2' },
            { id: 'R3', x: 10.2, y: 4.5, width: 0.8, height: 5.5, type: 'rack', label: 'RACK-B1' },

            { id: 'R4', x: 11.45, y: 4.5, width: 0.8, height: 5.5, type: 'rack', label: 'NARROW-BOOTH' },
            { id: 'R5', x: 13.5, y: 4.5, width: 0.8, height: 5.5, type: 'rack', label: 'RACK-B2' },

            { id: 'R6', x: 3.8, y: 12.0, width: 0.8, height: 4.5, type: 'rack', label: 'RACK-C1' },
            { id: 'R7', x: 6.8, y: 12.0, width: 0.8, height: 4.5, type: 'rack', label: 'RACK-C2' },
            { id: 'R8', x: 10.2, y: 12.0, width: 0.8, height: 4.5, type: 'rack', label: 'RACK-D1' },
            { id: 'R9', x: 13.5, y: 12.0, width: 0.8, height: 4.5, type: 'rack', label: 'RACK-D2' },

            { id: 'M1', x: 8.5, y: 8.2, width: 2.0, height: 2.0, type: 'machine', label: 'CNC MACH-01' },
            { id: 'M2', x: 14.8, y: 8.5, width: 1.6, height: 1.6, type: 'machine', label: 'POWER CELL' },

            { id: 'P1', x: 1.8, y: 8.0, width: 0.9, height: 0.9, type: 'pallet' },
            { id: 'B1', x: 8.5, y: 1.8, width: 0.8, height: 0.8, type: 'barrel' },
            { id: 'B2', x: 8.5, y: 14.2, width: 0.8, height: 0.8, type: 'barrel' }
        );

        // Quadruped Assistants
        this.dynamicObstacles.push(
            { x: 8.5, y: 4.0, radius: 0.45, vx: 0.9, vy: 0.0, minX: 7.5, maxX: 9.5, minY: 4.0, maxY: 4.0, label: 'QUAD-BOT 01', walkPhase: 0 },
            { x: 8.5, y: 12.5, radius: 0.45, vx: -0.9, vy: 0.0, minX: 7.5, maxX: 9.5, minY: 12.5, maxY: 12.5, label: 'QUAD-BOT 02', walkPhase: 1.5 }
        );

        this.industrialDecorations.push(
            { x: 2.0, y: 2.0, width: 1.5, height: 1.5, type: 'charging_dock', label: 'DOCK 01' },
            { x: 8.5, y: 8.2, width: 3.5, height: 3.5, type: 'hazard_zone' }
        );

        this.preAnalyzeObstacleGaps();

        // Reset Robot
        this.robot.x = 2.0;
        this.robot.y = 2.0;
        this.robot.theta = 0.0;
        this.robot.v = 0.0;
        this.robot.w = 0.0;
        this.robot.targetV = 0.0;
        this.robot.targetW = 0.0;

        this.occupancyGrid.fill(0.5);
        this.globalPath = [];
        this.targetLocation = null;

        if (this.onLog) this.onLog(`[INFO] [target_precision]: High-precision 5cm target pin accuracy enabled.`, 'info');
    }

    preAnalyzeObstacleGaps() {
        this.gapAnalysis.gaps = [];
        const pairs = [
            { id1: 'R1', id2: 'R2', label: 'AISLE A1-A2' },
            { id1: 'R2', id2: 'R3', label: 'AISLE A2-B1' },
            { id1: 'R3', id2: 'R4', label: 'AISLE B1-NARROW' },
            { id1: 'R4', id2: 'R5', label: 'AISLE NARROW-B2' },
            { id1: 'R6', id2: 'R7', label: 'AISLE C1-C2' },
            { id1: 'R7', id2: 'R8', label: 'AISLE C2-D1' },
            { id1: 'R8', id2: 'R9', label: 'AISLE D1-D2' }
        ];

        for (let p of pairs) {
            const o1 = this.obstacles.find(o => o.id === p.id1);
            const o2 = this.obstacles.find(o => o.id === p.id2);
            if (o1 && o2) {
                const dist = Math.max(0, Math.hypot(o2.x - o1.x, o2.y - o1.y) - (o1.width/2 + o2.width/2));
                const isPassable = dist >= this.robot.minPassableGap;

                this.gapAnalysis.gaps.push({
                    p1: { x: o1.x, y: o1.y },
                    p2: { x: o2.x, y: o2.y },
                    mid: { x: (o1.x + o2.x)/2, y: (o1.y + o2.y)/2 },
                    dist: dist,
                    isPassable: isPassable,
                    label: `${p.label}: ${dist.toFixed(2)}m (${isPassable ? 'PASSABLE' : 'BLOCKED'})`
                });
            }
        }
    }

    setMarkedLocation(targetX, targetY) {
        const clampedX = Math.max(0.5, Math.min(this.worldWidth - 0.5, targetX));
        const clampedY = Math.max(0.5, Math.min(this.worldHeight - 0.5, targetY));

        this.targetLocation = { x: clampedX, y: clampedY, startTime: performance.now() };

        if (this.isLineOfSightClear(this.robot.x, this.robot.y, clampedX, clampedY)) {
            this.globalPath = [{ x: clampedX, y: clampedY }];
        } else {
            let rawPath = this.planGridAStarPath(this.robot.x, this.robot.y, clampedX, clampedY);
            this.globalPath = this.smoothPathStringPulling(rawPath, clampedX, clampedY);
        }

        this.pathIndex = 0;
        this.stuckState.isStuck = false;
        this.stuckState.recoveryPhase = 'NONE';

        if (this.globalPath.length > 0) {
            this.robot.status = 'FAST_TARGET_DISPATCH';
            this.calculateNavStats();
            if (this.onLog) this.onLog(`[HIGH-PRECISION TARGET] Pin set to (${clampedX.toFixed(2)}, ${clampedY.toFixed(2)}). 5cm Docking precision.`, 'success');
        } else {
            this.robot.status = 'IDLE';
            if (this.onLog) this.onLog(`[ERROR] Location unreachable! Obstacles blocking path.`, 'error');
        }
    }

    isLineOfSightClear(x1, y1, x2, y2) {
        const steps = 35;
        for (let i = 0; i <= steps; i++) {
            const px = x1 + (x2 - x1) * (i / steps);
            const py = y1 + (y2 - y1) * (i / steps);
            if (this.checkCircleObstacleCollision(px, py, this.robot.radius + this.robot.safetyMargin2cm)) return false;
        }
        return true;
    }

    planGridAStarPath(startX, startY, goalX, goalY) {
        const res = this.gridResolution;
        const startCol = Math.floor(startX / res);
        const startRow = Math.floor(startY / res);
        const goalCol = Math.floor(goalX / res);
        const goalRow = Math.floor(goalY / res);

        const openSet = [];
        const cameFrom = new Map();
        const gScore = new Map();
        const fScore = new Map();

        const key = (c, r) => `${c},${r}`;
        const heuristic = (c1, r1, c2, r2) => Math.hypot(c1 - c2, r1 - r2);

        const startKey = key(startCol, startRow);
        openSet.push({ col: startCol, row: startRow, key: startKey });
        gScore.set(startKey, 0);
        fScore.set(startKey, heuristic(startCol, startRow, goalCol, goalRow));

        const directions = [
            { c: 1, r: 0, cost: 1 }, { c: -1, r: 0, cost: 1 },
            { c: 0, r: 1, cost: 1 }, { c: 0, r: -1, cost: 1 },
            { c: 1, r: 1, cost: 1.414 }, { c: -1, r: 1, cost: 1.414 },
            { c: 1, r: -1, cost: 1.414 }, { c: -1, r: -1, cost: 1.414 }
        ];

        let iterations = 0;
        while (openSet.length > 0 && iterations++ < 6000) {
            openSet.sort((a, b) => fScore.get(a.key) - fScore.get(b.key));
            const current = openSet.shift();

            if (Math.hypot(current.col - goalCol, current.row - goalRow) <= 1.5) {
                const path = [];
                let currKey = current.key;
                while (cameFrom.has(currKey)) {
                    const [c, r] = currKey.split(',').map(Number);
                    path.unshift({ x: (c + 0.5) * res, y: (r + 0.5) * res });
                    currKey = cameFrom.get(currKey);
                }
                path.push({ x: goalX, y: goalY });
                return path;
            }

            for (let dir of directions) {
                const nc = current.col + dir.c;
                const nr = current.row + dir.r;
                if (nc < 0 || nc >= this.gridCols || nr < 0 || nr >= this.gridRows) continue;

                const worldX = (nc + 0.5) * res;
                const worldY = (nr + 0.5) * res;

                if (this.checkCircleObstacleCollision(worldX, worldY, this.robot.radius + this.robot.safetyMargin2cm)) continue;

                const nKey = key(nc, nr);
                const tentativeG = gScore.get(current.key) + dir.cost;

                if (!gScore.has(nKey) || tentativeG < gScore.get(nKey)) {
                    cameFrom.set(nKey, current.key);
                    gScore.set(nKey, tentativeG);
                    fScore.set(nKey, tentativeG + heuristic(nc, nr, goalCol, goalRow));
                    if (!openSet.some(item => item.key === nKey)) {
                        openSet.push({ col: nc, row: nr, key: nKey });
                    }
                }
            }
        }
        return [{ x: goalX, y: goalY }];
    }

    smoothPathStringPulling(rawPath, goalX, goalY) {
        if (rawPath.length <= 2) return rawPath;

        const smoothed = [rawPath[0]];
        let currIdx = 0;

        while (currIdx < rawPath.length - 1) {
            let nextIdx = rawPath.length - 1;
            for (let j = rawPath.length - 1; j > currIdx; j--) {
                if (this.isLineOfSightClear(rawPath[currIdx].x, rawPath[currIdx].y, rawPath[j].x, rawPath[j].y)) {
                    nextIdx = j;
                    break;
                }
            }
            smoothed.push(rawPath[nextIdx]);
            currIdx = nextIdx;
        }

        if (smoothed.length === 0 || Math.hypot(smoothed[smoothed.length - 1].x - goalX, smoothed[smoothed.length - 1].y - goalY) > 0.02) {
            smoothed.push({ x: goalX, y: goalY });
        }

        return smoothed;
    }

    setEStop(active) {
        this.isEStop = active;
        if (active) {
            this.robot.v = 0; this.robot.w = 0; this.robot.targetV = 0; this.robot.targetW = 0;
            this.robot.status = 'EMERGENCY_STOP';
            if (this.onLog) this.onLog(`[EMERGENCY STOP] System Halted.`, 'error');
        } else {
            this.robot.status = this.targetLocation ? 'FAST_TARGET_DISPATCH' : 'IDLE';
            if (this.onLog) this.onLog(`[EMERGENCY STOP] Clear signal received.`, 'success');
        }
    }

    update(now) {
        const dt = Math.min((now - this.lastTime) / 1000, 0.1);
        this.lastTime = now;

        if (this.isEStop) {
            this.render();
            return;
        }

        // 1. Gait Animation
        const currentSpeed = Math.abs(this.robot.v) + Math.abs(this.robot.w) * 0.4;
        if (currentSpeed > 0.05) {
            this.robot.walkPhase += currentSpeed * 9.0 * dt;
            this.robot.armSwing = Math.sin(this.robot.walkPhase) * 0.5;
            this.robot.legStride = Math.sin(this.robot.walkPhase) * 0.4;
        } else {
            this.robot.armSwing *= 0.8;
            this.robot.legStride *= 0.8;
        }

        // 2. Dynamic Quadruped Bots
        for (let obs of this.dynamicObstacles) {
            const nextX = obs.x + obs.vx * dt;
            const nextY = obs.y + obs.vy * dt;

            if (!this.checkCircleObstacleCollision(nextX, nextY, obs.radius)) {
                obs.x = nextX;
                obs.y = nextY;
            } else {
                obs.vx *= -1;
                obs.vy *= -1;
            }

            obs.walkPhase += 10.0 * dt;
            if (obs.x <= obs.minX || obs.x >= obs.maxX) obs.vx *= -1;
            if (obs.y <= obs.minY || obs.y >= obs.maxY) obs.vy *= -1;
        }

        // 3. LiDAR Wave & Scanner Animation
        this.lidar.wavePulse = (this.lidar.wavePulse + this.lidar.waveSpeed * dt) % this.lidar.maxRange;
        this.robot.lidarRotation = (this.robot.lidarRotation + (12.0 + Math.abs(this.robot.w) * 3) * dt) % (Math.PI * 2);

        // Decoupled Physics Ticker (10Hz)
        if (now - this.lastPhysicsTick > 100) {
            this.lastPhysicsTick = now;
            this.performLidarScan();
            this.calculateProximityDiagnostics();
            this.updateSlamMap();

            if (this.onTelemetryUpdate) {
                this.onTelemetryUpdate({
                    x: this.robot.x, y: this.robot.y, theta: this.robot.theta,
                    v: this.robot.v, w: this.robot.w, lidarCount: this.lidar.numRays,
                    navState: this.robot.status, goalPose: this.targetLocation, pathLen: this.globalPath.length
                });
            }
            if (this.onProximityUpdate) this.onProximityUpdate(this.proximity);
            if (this.onNavStatsUpdate) this.onNavStatsUpdate(this.navStats);
            if (this.onGapAnalysisUpdate) this.onGapAnalysisUpdate(this.gapAnalysis);
        }

        // 4. Navigation Controller
        if (this.robot.status === 'FAST_TARGET_DISPATCH' && this.targetLocation) {
            this.updateFastTimeNavigation(dt);
        } else if (this.autoPatrol && this.robot.status === 'AUTONOMOUS_PATROL') {
            this.updateAutomaticObstacleAvoidance(dt);
        }

        // 5. Kinematics Integration
        const dv = this.robot.targetV - this.robot.v;
        const dw = this.robot.targetW - this.robot.w;
        this.robot.v += Math.sign(dv) * Math.min(Math.abs(dv), this.robot.accelV * dt);
        this.robot.w += Math.sign(dw) * Math.min(Math.abs(dw), this.robot.accelW * dt);

        const newX = this.robot.x + this.robot.v * Math.cos(this.robot.theta) * dt;
        const newY = this.robot.y + this.robot.v * Math.sin(this.robot.theta) * dt;
        const newTheta = this.robot.theta + this.robot.w * dt;

        if (!this.checkRobotCollision2cm(newX, newY)) {
            this.robot.x = newX;
            this.robot.y = newY;
            this.robot.theta = (newTheta + Math.PI * 2) % (Math.PI * 2);
        } else {
            this.robot.v = 0.0;
            this.robot.targetV = 0.0;
            this.robot.targetW = (this.proximity.left >= this.proximity.right ? 1.0 : -1.0) * this.robot.maxW;
            this.robot.theta = (newTheta + Math.PI * 2) % (Math.PI * 2);
        }

        this.render();
    }

    checkRobotCollision2cm(x, y) {
        const totalRadius = this.robot.radius + this.robot.safetyMargin2cm;
        for (let obs of this.obstacles) {
            const nearestX = Math.max(obs.x - obs.width/2, Math.min(x, obs.x + obs.width/2));
            const nearestY = Math.max(obs.y - obs.height/2, Math.min(y, obs.y + obs.height/2));
            const distX = x - nearestX;
            const distY = y - nearestY;
            if ((distX * distX + distY * distY) < (totalRadius * totalRadius)) return true;
        }
        for (let obs of this.dynamicObstacles) {
            const dx = x - obs.x; const dy = y - obs.y;
            const minDist = totalRadius + obs.radius;
            if ((dx * dx + dy * dy) < (minDist * minDist)) return true;
        }
        return false;
    }

    /**
     * HIGH-PRECISION 5CM DOCKING TARGET DISPATCH CONTROLLER
     */
    updateFastTimeNavigation(dt) {
        if (!this.targetLocation) return;

        const directDistToGoal = Math.hypot(this.targetLocation.x - this.robot.x, this.targetLocation.y - this.robot.y);

        // HIGH-PRECISION DOCKING (5cm threshold)
        if (directDistToGoal <= 0.05) {
            this.robot.x = this.targetLocation.x; // Snap precisely to clicked pin!
            this.robot.y = this.targetLocation.y;
            this.robot.targetV = 0;
            this.robot.targetW = 0;
            this.robot.v = 0;
            this.robot.w = 0;
            this.robot.status = 'GOAL_REACHED';
            this.navStats.remainingDist = 0;
            this.navStats.etaSec = 0;
            if (this.onLog) this.onLog(`[GOAL REACHED] Humanoid arrived EXACTLY at target pin (${this.targetLocation.x.toFixed(2)}, ${this.targetLocation.y.toFixed(2)}) with 5cm accuracy!`, 'success');
            return;
        }

        if (this.pathIndex >= this.globalPath.length) {
            this.pathIndex = this.globalPath.length - 1;
        }

        const waypoint = this.globalPath[this.pathIndex];
        const dx = waypoint.x - this.robot.x;
        const dy = waypoint.y - this.robot.y;
        const distToWaypoint = Math.hypot(dx, dy);

        if (distToWaypoint < 0.35 && this.pathIndex < this.globalPath.length - 1) {
            this.pathIndex++;
        }

        const targetAngle = Math.atan2(dy, dx);
        let angleError = targetAngle - this.robot.theta;
        while (angleError > Math.PI) angleError -= Math.PI * 2;
        while (angleError < -Math.PI) angleError += Math.PI * 2;

        const userSetSpeed = this.robot.maxV;
        const userSetAngularSpeed = this.robot.maxW;

        if (this.proximity.front <= 0.05) {
            this.robot.targetV = 0.0;
            this.robot.targetW = Math.sign(angleError || 1.0) * userSetAngularSpeed;
        } else if (Math.abs(angleError) > 0.15) {
            this.robot.targetV = userSetSpeed * 0.1;
            this.robot.targetW = Math.sign(angleError) * Math.min(userSetAngularSpeed, Math.abs(angleError) * 5.0);
        } else {
            const decelerationFactor = Math.min(1.0, Math.max(0.15, directDistToGoal / 0.8));
            this.robot.targetV = userSetSpeed * decelerationFactor;
            this.robot.targetW = angleError * 3.5;
        }

        this.calculateNavStats();
    }

    calculateNavStats() {
        if (!this.targetLocation) return;
        const directDist = Math.hypot(this.targetLocation.x - this.robot.x, this.targetLocation.y - this.robot.y);
        this.navStats.remainingDist = directDist;
        const currentSpeed = Math.max(0.4, this.robot.v > 0.1 ? this.robot.v : this.robot.maxV * 0.8);
        this.navStats.etaSec = directDist / currentSpeed;
        this.navStats.pathNodeCount = Math.max(1, this.globalPath.length - this.pathIndex);
    }

    updateAutomaticObstacleAvoidance(dt) {
        this.robot.status = 'AUTONOMOUS_PATROL';
        if (!this.targetLocation || Math.hypot(this.targetLocation.x - this.robot.x, this.targetLocation.y - this.robot.y) < 0.5) {
            const target = this.generateRandomPatrolTarget();
            this.setMarkedLocation(target.x, target.y);
        }
    }

    generateRandomPatrolTarget() {
        const openSpots = [
            { x: 2.0, y: 14.5 }, { x: 14.8, y: 14.5 },
            { x: 14.8, y: 2.0 }, { x: 8.5, y: 6.0 },
            { x: 8.5, y: 10.4 }, { x: 14.8, y: 11.0 }
        ];
        return openSpots[Math.floor(Math.random() * openSpots.length)];
    }

    calculateProximityDiagnostics() {
        let frontMin = this.lidar.maxRange;
        let rearMin = this.lidar.maxRange;
        let leftMin = this.lidar.maxRange;
        let rightMin = this.lidar.maxRange;
        let absoluteMin = this.lidar.maxRange;
        let minAngle = 0;

        for (let scan of this.lidar.scans) {
            let relAngle = scan.angle - this.robot.theta;
            while (relAngle > Math.PI) relAngle -= Math.PI * 2;
            while (relAngle < -Math.PI) relAngle += Math.PI * 2;

            const d = scan.distance;
            if (d < absoluteMin) { absoluteMin = d; minAngle = relAngle; }

            if (Math.abs(relAngle) < Math.PI / 4) { if (d < frontMin) frontMin = d; }
            else if (Math.abs(relAngle) > 3 * Math.PI / 4) { if (d < rearMin) rearMin = d; }
            else if (relAngle >= Math.PI / 4 && relAngle <= 3 * Math.PI / 4) { if (d < leftMin) leftMin = d; }
            else if (relAngle <= -Math.PI / 4 && relAngle >= -3 * Math.PI / 4) { if (d < rightMin) rightMin = d; }
        }

        this.proximity.front = frontMin;
        this.proximity.rear = rearMin;
        this.proximity.left = leftMin;
        this.proximity.right = rightMin;
        this.proximity.closest = absoluteMin;
        this.proximity.closestAngle = minAngle * 180 / Math.PI;

        if (absoluteMin <= 0.05) this.proximity.riskLevel = 'DANGER';
        else if (absoluteMin < 1.0) this.proximity.riskLevel = 'CAUTION';
        else this.proximity.riskLevel = 'SAFE';
    }

    performLidarScan() {
        this.lidar.scans = [];
        const startAngle = this.robot.theta - this.lidar.fov / 2;
        const angleStep = this.lidar.fov / this.lidar.numRays;

        for (let i = 0; i < this.lidar.numRays; i++) {
            const rayAngle = startAngle + i * angleStep;
            const rayDirX = Math.cos(rayAngle);
            const rayDirY = Math.sin(rayAngle);

            let minDistance = this.lidar.maxRange;

            for (let obs of this.obstacles) {
                const dist = this.raycastRect(
                    this.robot.x, this.robot.y, rayDirX, rayDirY,
                    obs.x - obs.width/2, obs.y - obs.height/2, obs.width, obs.height
                );
                if (dist !== null && dist < minDistance) minDistance = dist;
            }

            for (let obs of this.dynamicObstacles) {
                const dist = this.raycastCircle(
                    this.robot.x, this.robot.y, rayDirX, rayDirY,
                    obs.x, obs.y, obs.radius
                );
                if (dist !== null && dist < minDistance) minDistance = dist;
            }

            this.lidar.scans.push({ angle: rayAngle, distance: Math.max(this.lidar.minRange, Math.min(this.lidar.maxRange, minDistance)) });
        }
    }

    raycastRect(rx, ry, dx, dy, x, y, width, height) {
        let tmin = 0; let tmax = 1000.0;
        if (Math.abs(dx) < 1e-6) {
            if (rx < x || rx > x + width) return null;
        } else {
            let t1 = (x - rx) / dx; let t2 = (x + width - rx) / dx;
            tmin = Math.max(tmin, Math.min(t1, t2));
            tmax = Math.min(tmax, Math.max(t1, t2));
        }

        if (Math.abs(dy) < 1e-6) {
            if (ry < y || ry > y + height) return null;
        } else {
            let t1 = (y - ry) / dy; let t2 = (y + height - ry) / dy;
            tmin = Math.max(tmin, Math.min(t1, t2));
            tmax = Math.min(tmax, Math.max(t1, t2));
        }

        if (tmax >= tmin && tmin >= 0) return tmin;
        return null;
    }

    raycastCircle(rx, ry, dx, dy, cx, cy, radius) {
        const ocX = rx - cx; const ocY = ry - cy;
        const b = 2 * (ocX * dx + ocY * dy);
        const c = (ocX * ocX + ocY * ocY) - radius * radius;
        const discriminant = b * b - 4 * c;
        if (discriminant < 0) return null;
        const t = (-b - Math.sqrt(discriminant)) / 2;
        return t >= 0 ? t : null;
    }

    checkCircleObstacleCollision(x, y, radius) {
        for (let obs of this.obstacles) {
            const nearestX = Math.max(obs.x - obs.width/2, Math.min(x, obs.x + obs.width/2));
            const nearestY = Math.max(obs.y - obs.height/2, Math.min(y, obs.y + obs.height/2));
            const distX = x - nearestX; const distY = y - nearestY;
            if ((distX * distX + distY * distY) < (radius * radius)) return true;
        }
        return false;
    }

    updateSlamMap() {
        const botCol = Math.floor(this.robot.x / this.gridResolution);
        const botRow = Math.floor(this.robot.y / this.gridResolution);

        for (let scan of this.lidar.scans) {
            const hitX = this.robot.x + scan.distance * Math.cos(scan.angle);
            const hitY = this.robot.y + scan.distance * Math.sin(scan.angle);

            const hitCol = Math.floor(hitX / this.gridResolution);
            const hitRow = Math.floor(hitY / this.gridResolution);

            if (hitCol >= 0 && hitCol < this.gridCols && hitRow >= 0 && hitRow < this.gridRows) {
                const idx = hitRow * this.gridCols + hitCol;
                this.occupancyGrid[idx] = Math.min(0.95, this.occupancyGrid[idx] + 0.15);
            }
        }
    }

    // -------------------------------------------------------------
    // RENDERER
    // -------------------------------------------------------------
    render() {
        this.renderRealisticSimView();
        this.renderSlamView();
    }

    renderRealisticSimView() {
        const ctx = this.simCtx;
        const w = this.simCanvas.width;
        const h = this.simCanvas.height;

        const scaleX = w / this.worldWidth;
        const scaleY = h / this.worldHeight;

        ctx.clearRect(0, 0, w, h);

        // Epoxy Floor
        const floorGrad = ctx.createRadialGradient(w/2, h/2, 50, w/2, h/2, w);
        floorGrad.addColorStop(0, '#131b28');
        floorGrad.addColorStop(1, '#090d15');
        ctx.fillStyle = floorGrad;
        ctx.fillRect(0, 0, w, h);

        // Grid
        ctx.strokeStyle = 'rgba(51, 65, 85, 0.25)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let x = 0; x <= this.worldWidth; x += 2) {
            ctx.moveTo(x * scaleX, 0); ctx.lineTo(x * scaleX, h);
        }
        for (let y = 0; y <= this.worldHeight; y += 2) {
            ctx.moveTo(0, y * scaleY); ctx.lineTo(w, y * scaleY);
        }
        ctx.stroke();

        // Zone Markings
        for (let dec of this.industrialDecorations) {
            const sx = (dec.x - dec.width/2) * scaleX;
            const sy = (dec.y - dec.height/2) * scaleY;
            const sw = dec.width * scaleX;
            const sh = dec.height * scaleY;

            if (dec.type === 'charging_dock') {
                ctx.fillStyle = 'rgba(16, 185, 129, 0.15)';
                ctx.strokeStyle = '#10b981';
                ctx.lineWidth = 2;
                ctx.fillRect(sx, sy, sw, sh);
                ctx.strokeRect(sx, sy, sw, sh);
                ctx.fillStyle = '#10b981';
                ctx.font = 'bold 11px JetBrains Mono';
                ctx.fillText(dec.label, sx + 8, sy + 18);
            } else if (dec.type === 'hazard_zone') {
                ctx.strokeStyle = 'rgba(245, 158, 11, 0.4)';
                ctx.lineWidth = 3;
                ctx.setLineDash([8, 8]);
                ctx.strokeRect(sx, sy, sw, sh);
                ctx.setLineDash([]);
            }
        }

        // Industrial Obstacles
        for (let obs of this.obstacles) {
            const sx = (obs.x - obs.width/2) * scaleX;
            const sy = (obs.y - obs.height/2) * scaleY;
            const sw = obs.width * scaleX;
            const sh = obs.height * scaleY;

            if (obs.type === 'wall') {
                ctx.fillStyle = '#1e293b'; ctx.fillRect(sx, sy, sw, sh);
                ctx.strokeStyle = '#475569'; ctx.lineWidth = 2; ctx.strokeRect(sx, sy, sw, sh);
            } else if (obs.type === 'rack') {
                ctx.fillStyle = obs.id === 'R4' ? '#451a03' : '#334155';
                ctx.fillRect(sx, sy, sw, sh);
                ctx.strokeStyle = obs.id === 'R4' ? '#f59e0b' : '#3b82f6';
                ctx.lineWidth = 2; ctx.strokeRect(sx, sy, sw, sh);
                ctx.fillStyle = '#94a3b8'; ctx.font = '9px JetBrains Mono'; ctx.fillText(obs.label || 'RACK', sx + 4, sy + 12);
            } else if (obs.type === 'machine') {
                ctx.fillStyle = '#1e1b4b'; ctx.fillRect(sx, sy, sw, sh);
                ctx.strokeStyle = '#818cf8'; ctx.lineWidth = 3; ctx.strokeRect(sx, sy, sw, sh);
                ctx.fillStyle = '#10b981'; ctx.beginPath(); ctx.arc(sx + 12, sy + 12, 4, 0, Math.PI * 2); ctx.fill();
                ctx.fillStyle = '#c7d2fe'; ctx.font = 'bold 10px JetBrains Mono'; ctx.fillText(obs.label || 'MACHINE', sx + 22, sy + 16);
            } else if (obs.type === 'pallet') {
                ctx.fillStyle = '#78350f'; ctx.fillRect(sx, sy, sw, sh);
                ctx.strokeStyle = '#b45309'; ctx.lineWidth = 2; ctx.strokeRect(sx, sy, sw, sh);
            } else if (obs.type === 'barrel') {
                ctx.fillStyle = '#b91c1c'; ctx.beginPath(); ctx.arc(obs.x * scaleX, obs.y * scaleY, obs.width/2 * scaleX, 0, Math.PI * 2); ctx.fill();
                ctx.strokeStyle = '#f87171'; ctx.lineWidth = 2; ctx.stroke();
            }
        }

        // PRE-ANALYSIS GAP OVERLAYS
        for (let gap of this.gapAnalysis.gaps) {
            const p1x = gap.p1.x * scaleX;
            const p1y = gap.p1.y * scaleY;
            const p2x = gap.p2.x * scaleX;
            const p2y = gap.p2.y * scaleY;

            ctx.strokeStyle = gap.isPassable ? 'rgba(16, 185, 129, 0.4)' : 'rgba(239, 68, 68, 0.6)';
            ctx.lineWidth = 2;
            ctx.setLineDash([4, 4]);
            ctx.beginPath();
            ctx.moveTo(p1x, p1y);
            ctx.lineTo(p2x, p2y);
            ctx.stroke();
            ctx.setLineDash([]);

            ctx.fillStyle = gap.isPassable ? '#34d399' : '#f87171';
            ctx.font = 'bold 9px JetBrains Mono';
            ctx.fillText(`${gap.dist.toFixed(2)}m ${gap.isPassable ? '✓ PASS' : '✖ BLOCKED'}`, gap.mid.x * scaleX - 25, gap.mid.y * scaleY);
        }

        // Quadruped Bots
        for (let obs of this.dynamicObstacles) {
            const sx = obs.x * scaleX;
            const sy = obs.y * scaleY;
            const legLen = 14;
            const walkOffset = Math.sin(obs.walkPhase) * 6;

            ctx.save();
            ctx.translate(sx, sy);
            ctx.rotate(Math.atan2(obs.vy, obs.vx));

            ctx.strokeStyle = '#10b981'; ctx.lineWidth = 3;
            ctx.beginPath(); ctx.moveTo(10, -10); ctx.lineTo(10 + walkOffset, -10 - legLen); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(10, 10); ctx.lineTo(10 - walkOffset, 10 + legLen); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(-10, -10); ctx.lineTo(-10 - walkOffset, -10 - legLen); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(-10, 10); ctx.lineTo(-10 + walkOffset, 10 + legLen); ctx.stroke();

            ctx.fillStyle = '#065f46'; ctx.strokeStyle = '#34d399'; ctx.lineWidth = 2;
            ctx.fillRect(-14, -10, 28, 20); ctx.strokeRect(-14, -10, 28, 20);
            ctx.fillStyle = '#10b981'; ctx.beginPath(); ctx.arc(14, 0, 5, 0, Math.PI * 2); ctx.fill();
            ctx.restore();

            ctx.fillStyle = '#a7f3d0'; ctx.font = 'bold 9px JetBrains Mono';
            ctx.fillText(obs.label, sx - 20, sy - 20);
        }

        // BATCHED LIDAR RAYS RENDERER
        const botSX = this.robot.x * scaleX;
        const botSY = this.robot.y * scaleY;

        const waveRadiusScreen = this.lidar.wavePulse * scaleX;
        ctx.strokeStyle = 'rgba(14, 165, 233, 0.35)'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(botSX, botSY, waveRadiusScreen, 0, Math.PI * 2); ctx.stroke();

        ctx.strokeStyle = 'rgba(56, 189, 248, 0.15)'; ctx.lineWidth = 1;
        ctx.beginPath();
        for (let scan of this.lidar.scans) {
            const hitX = this.robot.x + scan.distance * Math.cos(scan.angle);
            const hitY = this.robot.y + scan.distance * Math.sin(scan.angle);
            ctx.moveTo(botSX, botSY);
            ctx.lineTo(hitX * scaleX, hitY * scaleY);
        }
        ctx.stroke();

        // 2CM SAFETY GUARD CIRCLE
        const guardRadiusPx = (this.robot.radius + this.robot.safetyMargin2cm) * scaleX;
        ctx.strokeStyle = this.proximity.front <= 0.05 ? 'rgba(239, 68, 68, 0.8)' : 'rgba(16, 185, 129, 0.4)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.arc(botSX, botSY, guardRadiusPx, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);

        // INTERACTIVE TARGET PIN & PATH LINE
        if (this.targetLocation) {
            const tx = this.targetLocation.x * scaleX;
            const ty = this.targetLocation.y * scaleY;

            if (this.globalPath.length > 0) {
                ctx.strokeStyle = '#10b981'; ctx.lineWidth = 3.5;
                ctx.beginPath();
                ctx.moveTo(botSX, botSY);
                for (let i = this.pathIndex; i < this.globalPath.length; i++) {
                    ctx.lineTo(this.globalPath[i].x * scaleX, this.globalPath[i].y * scaleY);
                }
                ctx.stroke();
            }

            ctx.fillStyle = 'rgba(16, 185, 129, 0.25)'; ctx.beginPath(); ctx.arc(tx, ty, 14, 0, Math.PI * 2); ctx.fill();
            ctx.strokeStyle = '#10b981'; ctx.lineWidth = 2.5; ctx.stroke();
            ctx.fillStyle = '#10b981'; ctx.beginPath(); ctx.arc(tx, ty, 5, 0, Math.PI * 2); ctx.fill();
            ctx.fillStyle = '#ffffff'; ctx.font = 'bold 10px JetBrains Mono';
            ctx.fillText(`🎯 TARGET (${this.targetLocation.x.toFixed(2)}, ${this.targetLocation.y.toFixed(2)})`, tx + 12, ty - 8);
        }

        // HUMANOID WALKING ROBOT
        const armSwingPx = this.robot.armSwing * 24;
        const legStridePx = this.robot.legStride * 20;

        ctx.save();
        ctx.translate(botSX, botSY);
        ctx.rotate(this.robot.theta);

        ctx.lineWidth = 6; ctx.lineCap = 'round';
        ctx.strokeStyle = '#1e3a8a'; ctx.beginPath(); ctx.moveTo(-6, -12); ctx.lineTo(-6 + legStridePx, -22); ctx.stroke();
        ctx.fillStyle = '#3b82f6'; ctx.fillRect(-8 + legStridePx, -26, 8, 6);

        ctx.strokeStyle = '#1d4ed8'; ctx.beginPath(); ctx.moveTo(-6, 12); ctx.lineTo(-6 - legStridePx, 22); ctx.stroke();
        ctx.fillRect(-8 - legStridePx, 20, 8, 6);

        ctx.lineWidth = 5;
        ctx.strokeStyle = '#60a5fa'; ctx.beginPath(); ctx.moveTo(4, -18); ctx.lineTo(4 - armSwingPx, -28); ctx.stroke();
        ctx.fillStyle = '#93c5fd'; ctx.beginPath(); ctx.arc(4 - armSwingPx, -29, 3, 0, Math.PI * 2); ctx.fill();

        ctx.beginPath(); ctx.moveTo(4, 18); ctx.lineTo(4 + armSwingPx, 28); ctx.stroke();
        ctx.beginPath(); ctx.arc(4 + armSwingPx, 29, 3, 0, Math.PI * 2); ctx.fill();

        ctx.fillStyle = '#0f172a'; ctx.strokeStyle = '#3b82f6'; ctx.lineWidth = 3;
        ctx.fillRect(-14, -14, 28, 28); ctx.strokeRect(-14, -14, 28, 28);

        ctx.fillStyle = '#2563eb'; ctx.fillRect(0, -18, 12, 6); ctx.fillRect(0, 12, 6, 6);

        ctx.fillStyle = '#06b6d4'; ctx.shadowColor = '#06b6d4'; ctx.shadowBlur = 10;
        ctx.beginPath(); ctx.arc(2, 0, 5, 0, Math.PI * 2); ctx.fill(); ctx.shadowBlur = 0;

        ctx.fillStyle = '#1e293b'; ctx.strokeStyle = '#60a5fa'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(8, 0, 9, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

        let visorColor = '#38bdf8';
        if (this.isEStop || this.proximity.riskLevel === 'DANGER') visorColor = '#ef4444';
        else if (this.robot.status === 'FAST_TARGET_DISPATCH' || this.robot.status === 'AUTONOMOUS_PATROL') visorColor = '#10b981';

        ctx.fillStyle = visorColor; ctx.shadowColor = visorColor; ctx.shadowBlur = 8;
        ctx.fillRect(10, -5, 4, 10); ctx.shadowBlur = 0;

        ctx.save();
        ctx.translate(-4, 0);
        ctx.rotate(this.robot.lidarRotation);
        ctx.fillStyle = '#090d16'; ctx.beginPath(); ctx.arc(0, 0, 6, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1.5; ctx.stroke();
        ctx.fillStyle = '#38bdf8'; ctx.fillRect(0, -1.5, 7, 3);
        ctx.restore();

        ctx.restore();
    }

    renderSlamView() {
        const ctx = this.slamCtx;
        const w = this.slamCanvas.width;
        const h = this.slamCanvas.height;

        const cellW = w / this.gridCols;
        const cellH = h / this.gridRows;

        ctx.clearRect(0, 0, w, h);

        for (let r = 0; r < this.gridRows; r++) {
            for (let c = 0; c < this.gridCols; c++) {
                const idx = r * this.gridCols + c;
                const prob = this.occupancyGrid[idx];

                if (prob > 0.6) ctx.fillStyle = '#090d16';
                else if (prob < 0.3) ctx.fillStyle = '#e2e8f0';
                else ctx.fillStyle = '#1e293b';
                ctx.fillRect(c * cellW, r * cellH, cellW + 0.5, cellH + 0.5);
            }
        }

        const scaleX = w / this.worldWidth;
        const scaleY = h / this.worldHeight;

        if (this.targetLocation) {
            ctx.fillStyle = '#10b981';
            ctx.beginPath(); ctx.arc(this.targetLocation.x * scaleX, this.targetLocation.y * scaleY, 6, 0, Math.PI * 2); ctx.fill();
        }

        ctx.fillStyle = '#3b82f6';
        ctx.beginPath(); ctx.arc(this.robot.x * scaleX, this.robot.y * scaleY, 7, 0, Math.PI * 2); ctx.fill();

        ctx.strokeStyle = '#10b981'; ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(this.robot.x * scaleX, this.robot.y * scaleY);
        ctx.lineTo((this.robot.x + 0.7 * Math.cos(this.robot.theta)) * scaleX, (this.robot.y + 0.7 * Math.sin(this.robot.theta)) * scaleY);
        ctx.stroke();
    }
}
