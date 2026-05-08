# Manipulation Experiments

PyBullet simulation of KUKA iiwa arm trajectories and gantry scanning, combined with a ROS2 serial bridge tested on a physical Waveshare RoArm M2 robotic arm.

## Overview

This repository collects three interconnected experiments in robotic arm manipulation and scanning. The first uses PyBullet to simulate IK-based trajectory following and end-effector camera scanning on a KUKA iiwa 7-DOF arm. The second implements a 2-axis XY gantry in simulation, and extends it to a combined arm-and-gantry system that performs boustrophedon raster scanning. The third bridges simulation to real hardware: a ROS2 node translates joint state commands into JSON serial messages and sends them to a physical Waveshare RoArm M2 over USB. The KUKA iiwa and RoArm M1 components are simulation-only; the RoArm M2 bridge was tested on real hardware.

## Repository Structure

```
manipulation-experiments/
├── README.md
├── LICENSE
├── .gitignore
├── requirements.txt
├── pybullet_arm/
│   ├── simple_motion.py             # KUKA iiwa IK waypoint following
│   ├── camera_arm.py                # End-effector camera zig-zag scan
│   ├── video_arm.py                 # Video capture during arm motion
│   ├── upside_down_video_arm.py     # Inverted camera orientation variant
│   ├── xy_gantry.py                 # 2-axis sinusoidal gantry sweep
│   ├── record_trajectory.py         # Frame capture → arm_motion.gif
│   ├── capture_trajectory.py        # Joint trajectory recording
│   ├── table_arm.py                 # Tabletop environment interaction
│   ├── ladder_motion.py             # Ladder-like motion pattern
│   └── gantry.urdf
├── gantry_system/
│   ├── cam_gantry.py                # Gantry + camera simulation
│   ├── scan_gantry.py               # Scanning motion patterns
│   ├── visualize.py                 # Gantry visualization
│   └── gantry.urdf
├── arm_gantry_scanner/
│   ├── arm_gantry_scanner.py        # Arm+gantry boustrophedon state machine
│   └── integration.py
├── roarm_m2/
│   └── roarm_ws_em1/
│       └── src/
│           ├── serial_ctrl/
│           │   └── serial_ctrl_py.py    # ROS2 → serial JSON bridge
│           └── roarm/
│               ├── launch/
│               │   └── roarm.launch.py  # ROS2 launch (joint GUI + RViz2)
│               ├── urdf/
│               │   ├── roarm.urdf
│               │   └── roarm_gantry.urdf
│               └── meshes/              # STL mesh files (base, L1–L4)
└── results/
    ├── tracked_output.mp4
    ├── raster_scan_output.avi
    └── frames/                          # 640×480 PNG frame sequence
```

## Sub-experiments

### 1. PyBullet KUKA iiwa Simulation

IK-based trajectory following for a 7-DOF KUKA iiwa arm. Waypoints are defined in Cartesian space; `calculateInverseKinematics()` converts them to joint angles at each interpolated step. A separate script mounts a virtual camera at the end-effector and sweeps a 3×3 zig-zag grid, rendering the view in real time with OpenCV.

| Parameter | Value |
|---|---|
| Robot | KUKA iiwa 7R800, 7-DOF, PyBullet model database |
| IK solver | `p.calculateInverseKinematics()` |
| Joint damping | [0.1] × 7 |
| Interpolation | 200 steps per waypoint segment |
| Control mode | `POSITION_CONTROL`, 200 N |
| Gravity | −9.81 m/s² |
| Timestep | 1/240 Hz |
| Camera grid | 3×3 zig-zag, X [0.3, 0.7] m, Y [−0.4, 0.4] m, Z = 0.5 m |
| Camera resolution | 320×240, 60° FOV, PyBullet hardware OpenGL |

### 2. XY Gantry Simulation

A 2-prismatic-joint URDF models an XY gantry crane. Both axes sweep sinusoidally under position control, with the camera platform capturing rendered views throughout the motion.

| Parameter | Value |
|---|---|
| Joints | 2 prismatic (X-rail, Y-rail) |
| Sweep amplitude | ±0.15 m |
| X period | 400 steps |
| Y offset period | 200 steps |
| Control mode | `POSITION_CONTROL` |
| Table | 1.7 m × 0.9 m, textured surface |

### 3. Arm + Gantry Raster Scanner

A RoArm M1 (4-DOF) arm is mounted on the XY gantry in simulation. A state machine drives a boustrophedon scan over a 5×5 grid, alternating between two arm poses per row. The camera view is written to an AVI file throughout.

| Parameter | Value |
|---|---|
| Arm | RoArm M1, 4-DOF (Base → L1 → L2 → L3 → L4) — simulation only |
| Scan grid | 5×5, 25 points total |
| X-rail range | −2.5 to 0.0 m |
| Camera-base range | −1.5 to 0.0 m |
| Pattern | Boustrophedon; alternates arm poses A/B per row |
| Output video | XVID codec, 320×240, 20 fps |
| Waypoint tolerance | ±0.05 m |

### 4. RoArm M2 ROS2 Hardware Bridge

A ROS2 node subscribes to `/joint_states` and converts joint angles to servo position commands sent over USB serial to a physical Waveshare RoArm M2. A ROS2 launch file brings up `joint_state_publisher_gui`, `robot_state_publisher`, and RViz2 for interactive joint control and visualization. This is the only sub-experiment that ran on real hardware.

| Parameter | Value |
|---|---|
| Hardware | Waveshare RoArm M2 Pro, 4-DOF, serial-bus servos |
| ROS2 distro | Jazzy |
| Subscribed topic | `/joint_states` (sensor_msgs/JointState) |
| Serial port | `/dev/ttyUSB0`, 115200 baud |
| Protocol | JSON over UART |
| Position formula | `pos = 2047 + (dir × angle / π × 2048 × mult)` |
| Command format | `{"T": 102, "base": …, "shoulder": …, "elbow": …, "hand": …, "spd": 0, "acc": 0}` |

## Results

https://github.com/UltraViolet28/manipulation-experiments/raw/main/results/tracked_output.mp4

`results/tracked_output.mp4` — KUKA iiwa arm following a smooth waypoint trajectory in PyBullet.

`results/raster_scan_output.avi` — camera view during the arm+gantry boustrophedon raster scan.

`results/frames/` — 640×480 PNG frame sequence captured by `record_trajectory.py`.

## How to Run

**Prerequisites:**
```
pip install pybullet==3.2.6 opencv-python imageio numpy pyserial
```
ROS2 Jazzy is required only for the RoArm M2 bridge; install via apt.

**KUKA iiwa IK simulation:**
```bash
python pybullet_arm/simple_motion.py
```

**End-effector camera scan:**
```bash
python pybullet_arm/camera_arm.py
```

**XY gantry sweep:**
```bash
python pybullet_arm/xy_gantry.py
```

**Arm + gantry raster scanner:**
```bash
python arm_gantry_scanner/arm_gantry_scanner.py
```

**RoArm M2 ROS2 bridge (requires ROS2 Jazzy + RoArm M2 connected on /dev/ttyUSB0):**
```bash
cd roarm_m2/roarm_ws_em1
colcon build
source install/setup.bash
ros2 launch roarm roarm.launch.py
# In a second terminal:
ros2 run serial_ctrl serial_ctrl_py
```

## License

MIT — see [LICENSE](LICENSE).

## Context

Personal research and exploration, 2024–2025, independent of any employer.
