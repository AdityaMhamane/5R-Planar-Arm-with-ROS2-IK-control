# 5R Planar Closed-Chain Manipulator

Design, fabrication, analytical inverse kinematics, MuJoCo digital twin, and ROS 2 hardware control for a 5R planar closed-chain parallel manipulator.

<p align="center">
  <img src="Images&Videos/Render.png" alt="5R Planar CAD Render" width="49%">
  <img src="Images&Videos/pencil_verification.jpg" alt="Physical 5R Planar Robot with Pencil Verification and MuJoCo Digital Twin" width="49%">
</p>

## Application: High-Speed Pick and Place

Because both actuators are mounted on the fixed base rather than carried on moving links, a 5R parallel arm has much lower moving inertia and higher structural stiffness than a serial SCARA arm. This allows faster acceleration and higher-speed pick-and-place cycles.

<p align="center">
  <img src="https://benchrobotics.com/wp-content/uploads/2025/05/five-bar-parallel-robot-scara.gif" alt="Five-bar parallel robot vs SCARA pick and place" width="520">
</p>

## Table of Contents

- [CAD and Mechanism Parameters](#cad-and-mechanism-parameters)
- [Why MuJoCo and Custom MJCF](#why-mujoco-and-custom-mjcf)
- [ROS 2 Architecture](#ros-2-architecture)
- [Hardware Connections](#hardware-connections)
- [IK Verification and Plotting Results](#ik-verification-and-plotting-results)
- [Terminal Commands](#terminal-commands)
- [Project Files](#project-files)
- [Videos and Media](#videos-and-media)
- [Sources](#sources)

## CAD and Mechanism Parameters

The robot was modeled in Autodesk Fusion 360 and SolidWorks, then 3D-printed and assembled using two NEMA 17 steppers, three 690ZZ bearings, aluminum shaft couplings, and a 10 mm OD tube at the passive end-effector joint. See [`Build/README.md`](Build/README.md) for the STEP assembly, BOM, and build photos.

<p align="center">
  <img src="Images&Videos/Cad.gif" alt="5R Planar CAD Assembly Animation" width="600">
</p>

| Parameter | Value |
| --- | --- |
| Base motor A / B (IK frame) | `(-0.020, 0)` m / `(+0.020, 0)` m (`40 mm` separation) |
| Active link length (`l1`) | `0.100 m` (`100 mm`) |
| Passive link length (`l2`) | `0.185 m` (`185 mm`) |
| Zero-reference posture (`qA = 0, qB = 0`) | `(0, -0.141)` m from base center |

## Why MuJoCo and Custom MJCF

Standard URDF and TF2 represent robots strictly as kinematic trees, so closed kinematic loops cannot be modeled directly without workarounds. Gazebo's actively supported simulator (GazeboSim) also lacks native closed-chain support ([gazebosim/gz-physics#25](https://github.com/gazebosim/gz-physics/issues/25)), and MuJoCo Menagerie did not include a parallel-mechanism model ([google-deepmind/mujoco_menagerie#289](https://github.com/google-deepmind/mujoco_menagerie/issues/289)).

To simulate the mechanism accurately, we exported our custom CAD meshes (`meshes/*.STL`) and wrote a custom MJCF file ([`5BarPlanar.xml`](5BarPlanar.xml)) using MuJoCo's `<equality><connect .../></equality>` constraint to close the five-bar loop at the end effector.

<p align="center">
  <img src="Images&Videos/XML_mjcf.gif" alt="MuJoCo Simulation with Closed-Loop Equality Constraint" width="600">
</p>

## ROS 2 Architecture

Target coordinates published to `/target_position` are solved analytically using the Law of Cosines and interpolated with a joint-space trapezoidal velocity profile at 50 Hz in `five_r_ik_node.py`. Joint commands are broadcast simultaneously to the MuJoCo digital twin and the Arduino serial bridge.

<p align="center">
  <img src="Images&Videos/ros2_node_graph.png" alt="ROS 2 rqt_graph Node and Topic Overview" width="680">
</p>

1. `/five_r_ik_node` subscribes to `/target_position` (`geometry_msgs/msg/Point`).
2. It publishes `/joint_states` (`sensor_msgs/msg/JointState`), `/sim_joint_commands` (`std_msgs/msg/Float64MultiArray`), and `/stepper_commands` (`std_msgs/msg/Int32MultiArray`).
3. `/mujoco_ros_sim` mirrors `/sim_joint_commands` in MuJoCo.
4. `/stepper_serial_bridge` forwards `/stepper_commands` over USB serial (`115200` baud) as `A:<stepA>,B:<stepB>\n`.

## Hardware Connections

Two NEMA 17 stepper motors are driven open-loop via TB6600 drivers connected to an Arduino Nano running [`nano_stepper_controller.ino`](nano_stepper_controller/nano_stepper_controller.ino).

| Subsystem / Signal | Arduino Nano Pin | TB6600 Driver Interface |
| --- | --- | --- |
| Motor A (Left Actuator) | `D2` (STEP), `D3` (DIR), `D4` (EN) | `PUL+`, `DIR+`, `ENA+` |
| Motor B (Right Actuator) | `D5` (STEP), `D6` (DIR), `D7` (EN) | `PUL+`, `DIR+`, `ENA+` |
| Logic Common Ground | `GND` | `PUL-`, `DIR-`, `ENA-` |
| Microstepping | Hardware DIP switches | `1/16` microstepping (`3200` steps/rev) |
| Host Serial Link | USB UART (`/dev/ttyUSB0`) | `115200` baud, `A:<stepA>,B:<stepB>\n` |

## IK Verification and Plotting Results of Physical Hardware

To verify the inverse kinematics and trajectory execution on physical hardware, a pencil was inserted through the 10 mm end-effector tube to mark commanded Cartesian targets on graph paper while running through the ROS 2 pipeline.

**We got sub millimeter accuracy in simulation alone,because of analytical IK approach (which is considered to be computationally better and accurate than iterative IK approaches). Therefore only hardware application errors are included**

<p align="center">
  <img src="Images&Videos/plotting.gif" alt="IK Verification with Pencil in End-Effector Tube via ROS 2" width="600">
</p>

### Graph-Paper Runs and Error Analysis

| Run A | Run B | Run C |
| --- | --- | --- |
| ![Run A graph paper plot](<Images&Videos/Run A.jpg>) | ![Run B graph paper plot](<Images&Videos/Run B.jpg>) | ![Run C graph paper plot](<Images&Videos/Run C.jpg>) |

<p align="center">
  <img src="Images&Videos/error_analysis.png" alt="Accumulated Workspace Scatter Plot and Positional Error per Test" width="720">
</p>

Across the five workspace test points (`(20, -141)`, `(0, -161)`, `(0, -250)`, `(-100, -141)`, and `(100, -141)` mm), the open-loop prototype measured:

- Mean positional error: `13.80 mm`
- Maximum positional error: `20.59 mm`
- RMSE: `15.32 mm`

The curved paths confirm joint-space trapezoidal interpolation, while positional error and directional hysteresis stem from open-loop stepper step loss (3-4 deg drift on Actuator A) and secondary smoothing inside Arduino's `AccelStepper` library. Adding shaft encoders (such as AS5600) for closed-loop control is the direct next step.

## Terminal Commands

Run all Python commands from the repository root so `5BarPlanar.xml` resolves `meshes/`.

### Install Python Dependencies

```bash
pip install mujoco pyserial
```

### Standalone MuJoCo Simulation

```bash
# View the closed-chain model
python3 scene.py

# Run the standalone IK and trapezoidal trajectory demo
python3 IK.py
```

### ROS 2 Digital Twin and Hardware Pipeline

Flash [`nano_stepper_controller/nano_stepper_controller.ino`](nano_stepper_controller/nano_stepper_controller.ino) to the Arduino Nano (requires the `AccelStepper` library), then run each command in a separate sourced ROS 2 terminal:

```bash
# Terminal 1: IK and trajectory node
python3 five_r_ik_node.py

# Terminal 2: MuJoCo ROS 2 digital twin
python3 mujoco_ros2_sim.py

# Terminal 3: Arduino serial bridge (falls back to dry-run if port is unavailable)
python3 serial_bridge_node.py

# Terminal 4: Send a Cartesian target (in meters)
ros2 topic pub /target_position geometry_msgs/msg/Point "{x: 0.0, y: -0.25}" -1
```

## Project Files

| Path | Description |
| --- | --- |
| [`5BarPlanar.xml`](5BarPlanar.xml) | Custom MJCF robot model with CAD meshes and closed-loop equality constraint |
| [`IK.py`](IK.py) | Standalone MuJoCo analytical IK and trapezoidal trajectory script |
| [`scene.py`](scene.py) | Minimal MuJoCo viewer launcher for `5BarPlanar.xml` |
| [`five_r_ik_node.py`](five_r_ik_node.py) | ROS 2 analytical IK and 50 Hz trajectory generator node |
| [`mujoco_ros2_sim.py`](mujoco_ros2_sim.py) | ROS 2 subscriber driving the MuJoCo digital twin |
| [`serial_bridge_node.py`](serial_bridge_node.py) | ROS 2 to Arduino Nano serial bridge (`115200` baud) |
| [`nano_stepper_controller/`](nano_stepper_controller/nano_stepper_controller.ino) | Arduino Nano `AccelStepper` firmware for dual TB6600 drivers |
| [`meshes/`](meshes/) | Custom exported STL meshes used by MuJoCo |
| [`Build/`](Build/README.md) | STEP CAD assembly, BOM, and fabrication photos |
| [`Presentation&Report/`](Presentation&Report/) | Project report and presentation slides |

## Videos and Media

All project videos, CAD files, and report documents are hosted in the [ACPS 2026-2027 Project Media and CAD Folder](https://drive.google.com/drive/folders/1fNrxKtx6HB5Ilp7HNpM2XBXxYTxK3C6S?usp=drive_link).

### Team Explanation Videos

- Global Coordinate System Overview: [Global Coordinate System Explanation Video](https://drive.google.com/file/d/1CRVc5-T10Ol06r8BlOEkoMtVVAMeIMYj/view?usp=drive_link)
- Electrical Connection Overview: [Overview for Connection and Data Flow Video](https://drive.google.com/file/d/1-5xxZl8AHt7gyoVPflbKuEGJ2MgLu0fC/view?usp=drive_link)
- ROS 2 & Hardware Synchronization: [Complete Digital Twin Explanation Video](https://drive.google.com/file/d/1GGDWi4i7SmxUr2Kyu0vrGAVC_lGwQT0T/view?usp=drive_link)

### Demo and Screen Recordings

- Plotting Run A: [Plotting Demonstration Video](https://drive.google.com/file/d/1COE1qikzNw4PKKfqtkfK2NJ9TLZJTDS6/view?usp=drive_link)
- Plotting Run 0: [Joint Space X-Axis Motion on Graph Paper Video](https://drive.google.com/file/d/1BbdD_ahHAtEWDzLFMqZJDZ68skc-mDTZ/view?usp=drive_link)
- Hardware & ROS 2 Synchronization: [Working Digital Twin Video](https://drive.google.com/file/d/1ggRLAKWLokKv5Q_I3EEa3umXTuOLcytu/view?usp=sharing)
- MuJoCo & RQT Simulation Recording: [Simulation and RQT Screencast](https://drive.google.com/file/d/1StfIaTNnV_unOnyvT3KD_rR4T4ucyeJ3/view?usp=drive_link)

## Sources

- Inverse Kinematics Reference: [Bench Robotics 5-Bar Parallel Mechanism Analysis](https://benchrobotics.com/arduino/five-bar-parallel-mechanism-planar-robot-arm/)
- Trajectory Planning Reference: [Modern Robotics: Mechanics, Planning, and Control (Lynch & Park)](https://hades.mech.northwestern.edu/images/7/7f/MR.pdf)
- GazeboSim closed-chain issue: [gazebosim/gz-physics#25](https://github.com/gazebosim/gz-physics/issues/25)
- MuJoCo Menagerie parallel-mechanism issue: [google-deepmind/mujoco_menagerie#289](https://github.com/google-deepmind/mujoco_menagerie/issues/289)
- Full report and presentation: [`Presentation&Report/5R_Planar_Manipulator_Report_Draft.docx`](Presentation&Report/5R_Planar_Manipulator_Report_Draft.docx), [`Presentation&Report/ACPS Presentation-1.pdf`](Presentation&Report/ACPS%20Presentation-1.pdf)
