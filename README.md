# 🤖 SpectraNav-AMR

> **ROS 2 Jazzy & Gazebo Harmonic Reference Stack — High-Performance Web-Based Industrial Humanoid & Quadruped Simulator**

![SpectraNav-AMR Banner](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-blue?style=for-the-badge&logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange?style=for-the-badge&logo=gazebo)
![License](https://img.shields.io/badge/License-MIT-green?style=for-the-badge)
![FPS](https://img.shields.io/badge/Performance-60_FPS-emerald?style=for-the-badge)

---

## 🌟 Key Features

* **🤖 Articulated Humanoid Bipedal Robot**: Animated walking gait with bipedal legs, swinging arms/grippers, armored chest plate with cyan arc reactor core, glowing LED visor, and top-mounted spinning 3D LiDAR turret dome.
* **🐕 Dynamic Quadruped Assistant AGVs (`QUAD-BOTS`)**: Autonomous 4-legged walking bots patrolling cross-aisles with hard obstacle collision boundary bouncing.
* **⚡ 60 FPS Decoupled Web Engine**: High-frequency rendering (60Hz) decoupled from 10Hz heavy SLAM grid raytracing and sensor telemetry updates.
* **📡 360° LiDAR Sensor Wave Pulse & SLAM Mapping**: Radiating sonar pulse waves and 72 LiDAR scan rays generating real-time 2D SLAM Occupancy Grid Maps (0.1m resolution RViz view).
* **🧠 Pre-Analysis Obstacle Gap Clearance Analyzer**: Pre-measures distances between adjacent warehouse obstacles ($D_{gap}$ vs $D_{robot} + \text{Safety Margin}$), classifying corridors as `✓ PASS` or `✖ BLOCKED` before entering.
* **🎯 Guaranteed Target Pin Arrival (Dynamic Grid A* + Raycast String-Pulling)**: Click anywhere on the factory floor to mark a target pin. Generates 100% obstacle-free polygonal routes with **5 cm high-precision target pin docking**.
* **🛡️ 2 cm Ultra-Close Collision Safety Guard**: Detects wall and obstacle proximity down to 2 cm, halting forward velocity immediately before colliding.
* **🎛️ Live Linear & Angular Rotation Speed Tuners**: Real-time sliders for Linear Speed (`0.2 m/s` to `3.0 m/s`) and Angular Axis Rotation Speed (`0.5 rad/s` to `8.0 rad/s`).

---

## 🚀 Quick Start (Local Setup)

No heavy installation or Ubuntu WSL required! Runs natively on Windows, macOS, or Linux.

### Prerequisites
* Node.js (v16+)

### Run Simulator Engine
```bash
# Clone the repository
git clone https://github.com/Anurag1692005/SpectraNav-AMR.git
cd SpectraNav-AMR

# Install dependencies
npm install

# Start Express Server
npm start
```

Or simply double-click `public/index.html` to open directly in any modern browser!

---

## 🎮 How to Control

1. **Mark Destination**: Click anywhere on the **Industrial Warehouse Floor Map** to set a target pin.
2. **Speed Tuning**: Use the **Max Sprint Speed** and **Max Angular Rotation Speed** sliders to adjust walking velocity and turning speed in real-time.
3. **Manual Teleop**: Use keyboard arrow keys (`W`, `A`, `S`, `D`) or the on-screen D-Pad to drive manually.
4. **Auto Patrol**: Click **Enable Auto Patrol** to let the humanoid continuously explore open factory aisles autonomously.

---

## 📄 License
This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.
