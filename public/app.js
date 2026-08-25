/**
 * rbot Web Application Controller
 * Binds UI inputs, canvas clicks, speed sliders, and diagnostic displays
 */

document.addEventListener('DOMContentLoaded', () => {
    const simCanvas = document.getElementById('sim-canvas');
    const slamCanvas = document.getElementById('slam-canvas');

    if (!simCanvas || !slamCanvas) return;

    // Initialize Simulation Engine
    const sim = new RobotSimulation(simCanvas, slamCanvas);

    // UI Elements
    const logStream = document.getElementById('log-stream');
    const estopBtn = document.getElementById('estop-btn');
    const statusBadge = document.getElementById('robot-status-badge');
    const navModeBadge = document.getElementById('nav-mode-badge');
    const autoPatrolBtn = document.getElementById('auto-patrol-btn');
    const clearTargetBtn = document.getElementById('clear-target-btn');

    // Speed Sliders
    const linearSpeedSlider = document.getElementById('linear-speed-slider');
    const linearSpeedVal = document.getElementById('linear-speed-val');
    const angularSpeedSlider = document.getElementById('angular-speed-slider');
    const angularSpeedVal = document.getElementById('angular-speed-val');

    // Target Metrics
    const targetCoordsDisplay = document.getElementById('target-coords-display');
    const navRemainingDist = document.getElementById('nav-remaining-dist');
    const navEtaDisplay = document.getElementById('nav-eta-display');
    const navNodeCount = document.getElementById('nav-node-count');

    // Proximity Dashboard Meters
    const distFrontVal = document.getElementById('dist-front-val');
    const distRearVal = document.getElementById('dist-rear-val');
    const distLeftVal = document.getElementById('dist-left-val');
    const distRightVal = document.getElementById('dist-right-val');

    const meterFront = document.getElementById('meter-front');
    const meterRear = document.getElementById('meter-rear');
    const meterLeft = document.getElementById('meter-left');
    const meterRight = document.getElementById('meter-right');

    const closestDistVal = document.getElementById('closest-dist-val');
    const closestAngleVal = document.getElementById('closest-angle-val');
    const riskLevelBadge = document.getElementById('risk-level-badge');

    // D-Pad Controls
    const btnUp = document.getElementById('btn-up');
    const btnDown = document.getElementById('btn-down');
    const btnLeft = document.getElementById('btn-left');
    const btnRight = document.getElementById('btn-right');
    const btnStop = document.getElementById('btn-stop');

    // System Logging Function
    sim.onLog = (msg, type = 'info') => {
        if (!logStream) return;
        const line = document.createElement('div');
        line.className = `log-line ${type}`;
        line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
        logStream.appendChild(line);
        logStream.scrollTop = logStream.scrollHeight;
    };

    // Telemetry Callback
    sim.onTelemetryUpdate = (data) => {
        if (statusBadge) {
            statusBadge.textContent = data.navState;
            statusBadge.className = 'telemetry-badge ' + (data.navState === 'GOAL_REACHED' ? 'badge-success' : 'badge-info');
        }
        if (navModeBadge) {
            navModeBadge.textContent = data.navState;
        }
    };

    // Navigation Stats Callback
    sim.onNavStatsUpdate = (stats) => {
        if (navRemainingDist) navRemainingDist.textContent = `${stats.remainingDist.toFixed(2)} m`;
        if (navEtaDisplay) navEtaDisplay.textContent = `${stats.etaSec.toFixed(1)} s`;
        if (navNodeCount) navNodeCount.textContent = stats.pathNodeCount;

        if (sim.targetLocation && targetCoordsDisplay) {
            targetCoordsDisplay.textContent = `(${sim.targetLocation.x.toFixed(2)}, ${sim.targetLocation.y.toFixed(2)})`;
        }
    };

    // Proximity Distance Callback
    sim.onProximityUpdate = (prox) => {
        const formatDist = (d) => d >= 9.0 ? 'CLEAR (>9m)' : `${d.toFixed(2)} m`;
        const getPct = (d) => Math.min(100, (d / 9.0) * 100);

        if (distFrontVal) distFrontVal.textContent = formatDist(prox.front);
        if (distRearVal) distRearVal.textContent = formatDist(prox.rear);
        if (distLeftVal) distLeftVal.textContent = formatDist(prox.left);
        if (distRightVal) distRightVal.textContent = formatDist(prox.right);

        if (meterFront) meterFront.style.width = `${getPct(prox.front)}%`;
        if (meterRear) meterRear.style.width = `${getPct(prox.rear)}%`;
        if (meterLeft) meterLeft.style.width = `${getPct(prox.left)}%`;
        if (meterRight) meterRight.style.width = `${getPct(prox.right)}%`;

        if (closestDistVal) closestDistVal.textContent = `${prox.closest.toFixed(2)} m`;
        if (closestAngleVal) closestAngleVal.textContent = `${prox.closestAngle.toFixed(0)}°`;

        if (riskLevelBadge) {
            riskLevelBadge.textContent = prox.riskLevel;
            riskLevelBadge.className = `risk-badge risk-${prox.riskLevel.toLowerCase()}`;
        }
    };

    // -------------------------------------------------------------
    // SPEED TUNING SLIDERS (Linear & Angular Speed)
    // -------------------------------------------------------------
    if (linearSpeedSlider) {
        linearSpeedSlider.addEventListener('input', (e) => {
            const val = parseFloat(e.target.value);
            sim.robot.maxV = val;
            if (linearSpeedVal) linearSpeedVal.textContent = `${val.toFixed(1)} m/s`;
            sim.onLog(`[SPEED TUNER] Linear Velocity set to ${val.toFixed(1)} m/s`, 'info');
        });
    }

    if (angularSpeedSlider) {
        angularSpeedSlider.addEventListener('input', (e) => {
            const val = parseFloat(e.target.value);
            sim.robot.maxW = val;
            if (angularSpeedVal) angularSpeedVal.textContent = `${val.toFixed(1)} rad/s`;
            sim.onLog(`[SPEED TUNER] Max Angular Rotation Velocity set to ${val.toFixed(1)} rad/s`, 'info');
        });
    }

    // -------------------------------------------------------------
    // CANVAS CLICK TO MARK TARGET PIN
    // -------------------------------------------------------------
    simCanvas.addEventListener('click', (e) => {
        const rect = simCanvas.getBoundingClientRect();
        const clickX = e.clientX - rect.left;
        const clickY = e.clientY - rect.top;

        const worldX = (clickX / simCanvas.width) * sim.worldWidth;
        const worldY = (clickY / simCanvas.height) * sim.worldHeight;

        sim.setMarkedLocation(worldX, worldY);
    });

    // -------------------------------------------------------------
    // CONTROL BUTTON HANDLERS
    // -------------------------------------------------------------
    if (autoPatrolBtn) {
        autoPatrolBtn.addEventListener('click', () => {
            sim.autoPatrol = !sim.autoPatrol;
            if (sim.autoPatrol) {
                autoPatrolBtn.textContent = '⏹ Stop Patrol';
                autoPatrolBtn.className = 'btn btn-danger';
                sim.robot.status = 'AUTONOMOUS_PATROL';
                sim.updateAutomaticObstacleAvoidance(0.1);
            } else {
                autoPatrolBtn.textContent = '🔄 Enable Auto Patrol';
                autoPatrolBtn.className = 'btn btn-primary';
                sim.robot.status = 'IDLE';
                sim.robot.targetV = 0;
                sim.robot.targetW = 0;
            }
        });
    }

    if (clearTargetBtn) {
        clearTargetBtn.addEventListener('click', () => {
            sim.targetLocation = null;
            sim.globalPath = [];
            sim.robot.status = 'IDLE';
            sim.robot.targetV = 0;
            sim.robot.targetW = 0;
            if (targetCoordsDisplay) targetCoordsDisplay.textContent = 'Not Set';
            if (navRemainingDist) navRemainingDist.textContent = '0.00 m';
            if (navEtaDisplay) navEtaDisplay.textContent = '0.0 s';
            sim.onLog('[TARGET] Target location cleared.', 'info');
        });
    }

    if (estopBtn) {
        estopBtn.addEventListener('click', () => {
            const isEstop = !sim.isEStop;
            sim.setEStop(isEstop);
            estopBtn.textContent = isEstop ? '▶ RESUME SYSTEM' : '🛑 EMERGENCY STOP';
            estopBtn.className = isEstop ? 'btn btn-success' : 'btn btn-danger';
        });
    }

    // -------------------------------------------------------------
    // MANUAL TELEOP DPAD & KEYBOARD
    // -------------------------------------------------------------
    const driveForward = () => { sim.robot.status = 'MANUAL_TELEOP'; sim.robot.targetV = sim.robot.maxV; sim.robot.targetW = 0; };
    const driveBackward = () => { sim.robot.status = 'MANUAL_TELEOP'; sim.robot.targetV = -sim.robot.maxV * 0.6; sim.robot.targetW = 0; };
    const turnLeft = () => { sim.robot.status = 'MANUAL_TELEOP'; sim.robot.targetW = sim.robot.maxW; };
    const turnRight = () => { sim.robot.status = 'MANUAL_TELEOP'; sim.robot.targetW = -sim.robot.maxW; };
    const stopRobot = () => { sim.robot.status = 'IDLE'; sim.robot.targetV = 0; sim.robot.targetW = 0; };

    if (btnUp) btnUp.addEventListener('mousedown', driveForward);
    if (btnDown) btnDown.addEventListener('mousedown', driveBackward);
    if (btnLeft) btnLeft.addEventListener('mousedown', turnLeft);
    if (btnRight) btnRight.addEventListener('mousedown', turnRight);
    if (btnStop) btnStop.addEventListener('mousedown', stopRobot);

    document.addEventListener('mouseup', () => {
        if (sim.robot.status === 'MANUAL_TELEOP') stopRobot();
    });

    document.addEventListener('keydown', (e) => {
        if (e.key === 'ArrowUp' || e.key === 'w' || e.key === 'W') driveForward();
        else if (e.key === 'ArrowDown' || e.key === 's' || e.key === 'S') driveBackward();
        else if (e.key === 'ArrowLeft' || e.key === 'a' || e.key === 'A') turnLeft();
        else if (e.key === 'ArrowRight' || e.key === 'd' || e.key === 'D') turnRight();
        else if (e.key === ' ') stopRobot();
    });

    document.addEventListener('keyup', (e) => {
        if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'w', 'W', 's', 'S', 'a', 'A', 'd', 'D', ' '].includes(e.key)) {
            stopRobot();
        }
    });

    // Start 60FPS Main Animation Loop
    function animationLoop(now) {
        sim.update(now);
        requestAnimationFrame(animationLoop);
    }
    requestAnimationFrame(animationLoop);
});
