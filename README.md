# KinetiSim – Robotic Arm Teleoperation Interface
_Hackathon 2025 · Johnson & Johnson MedTech_

## Overview

KinetiSim is a 6-DOF robotic arm teleoperation interface built for a Johnson & Johnson MedTech hackathon.
It combines a web-based control dashboard with a Python-powered 3D robot simulation, allowing users to:

- Control the robot with sliders (X, Y, Z, Roll, Pitch, Yaw)
- Visualize motion in a live 3D plot
- Record, replay, and export telemetry
- Customize ranges, units, and trajectory display

---

## Tech Stack

**Frontend**

- React + TypeScript
- Vite
- motion / `AnimatePresence` for animations

**Backend & Simulation**

- Python 3
- Flask + Flask-CORS (REST API)
- PyQt6 (desktop teleop window)
- Matplotlib (3D plotting)
- NumPy (kinematics math)
- Pandas (telemetry logging)

---

## Architecture

```text
Frontend (React/Vite)
  └── slider values (HTTP POST JSON)
        ↓
Backend (Flask API @ /simulate)
  └── updates PyQt Teleop Window
        ↓
SerialRobotSim (IK + FK)
  └── Matplotlib 3D robot visualization
```
