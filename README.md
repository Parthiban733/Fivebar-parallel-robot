# Design and Development of 5-Bar Planar Parallel Robot — Digital Twin & Hardware Control

[![Python](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![GUI](https://img.shields.io/badge/UI-Tkinter%20Desktop%20App-brightgreen.svg)]()
[![CAN Bus](https://img.shields.io/badge/Bus-CAN%201Mbps%20(slcan)-orange.svg)]()
[![Hardware](https://img.shields.io/badge/Motors-RobStride%20RS--01%20BLDC-red.svg)]()
[![Firmware](https://img.shields.io/badge/Firmware-Teensy%204.1%20(Z--Pneumatic)-lightgrey.svg)]()
[![Academic](https://img.shields.io/badge/Academic-Final%20Year%20Phase%201-purple.svg)]()

> **Final Year — 7th Semester Phase 1 Project (Project Work 1)**  
> **Degree**: Bachelor of Engineering (B.E.) in **Robotics and Automation Engineering**  
> **Institution**: **PSG College of Technology**, Coimbatore – 641 004 (Autonomous Institution, Affiliated with Anna University)  
> **Academic Session**: November 2026  

---

## 👥 Project Team & Mentorship

### Student Project Team
* **Parthiban M** — Roll No: `23R226`
* **Srikumaran T** — Roll No: `23R244`
* **Subasridar K N** (*Suba Sridhar*) — Roll No: `23R245`
* **Udhayamathi S** — Roll No: `23R252`

### Faculty Mentors & Department Leadership
* **Project Mentor / Faculty Guide**: **Ms. Vishwapriya V**, Assistant Professor (Sr. Gr.), Department of Robotics and Automation Engineering
* **Head of the Department**: **Dr. B. Vinod**, Professor and Head In-charge, Department of Robotics and Automation Engineering
* **Program Coordinator**: **Dr. G. Subashini**, Professor and Program Coordinator, Department of Robotics and Automation Engineering

---

## 📌 Project Overview

This repository contains the complete design, digital twin simulation, URDF kinematic package, and real-time hardware control software for a **2-DOF 5-Bar Planar Parallel Robot**.

Parallel robotic manipulators offer substantial advantages over serial architectures for high-speed planar operations:
* **High Structural Rigidity & Payload-to-Weight Ratio**: Both primary actuators are fixed rigidly to the stationary base, keeping moving inertia minimal.
* **Direct Drive Precision**: Actuated by dual RobStride RS-01 Brushless DC (BLDC) motors communicating over a 1 Mbps CAN bus.
* **Guaranteed Safety via Digital Twin**: Every trajectory command (whether simulated or sent to physical motors) passes through a **3D continuous capsule-capsule collision checker** that acts as the single source of truth.
* **Dual Application Validation**: Built and tested for both precision **trajectory writing** and **pick-and-place** operations using a Teensy 4.1-controlled pneumatic Z-axis actuator.

---

## 🎥 Physical Robot Demonstration (Teach Pendant in Action)

The physical robot was calibrated and operated using the integrated **Teach Pendant** interface, validating smooth forward and backward trajectory playback, jog movements, and pneumatic Z-actuation.

* 📹 **Demo Video**: [`media/fivebar_teach_pendant_demo.mp4`](media/fivebar_teach_pendant_demo.mp4)

https://github.com/user-attachments/assets/demo-video-placeholder (or download [`media/fivebar_teach_pendant_demo.mp4`](media/fivebar_teach_pendant_demo.mp4))

> *The video highlights point-to-point teaching, Cartesian jog controls, and real-time motion playback on the physical 5-bar prototype.*

---

## 📐 URDF Model & Mechanical Architecture

The complete URDF package and SolidWorks CAD exports are located in [`URDF/5BAR_urdf/Final.SLDASM`](URDF/5BAR_urdf/Final.SLDASM).

### Kinematic & Link Dimensions
| Parameter | Symbol | Value | Description |
| :--- | :---: | :---: | :--- |
| **Left Proximal Link** | $L_{1a}$ | **210.0 mm** | Left motor driven upper link |
| **Right Proximal Link** | $L_{1b}$ | **235.0 mm** | Right motor driven upper link |
| **Left Distal Link** | $L_{2a}$ | **375.0 mm** | Left passive coupler link |
| **Right Distal Link** | $L_{2b}$ | **395.0 mm** | Right passive coupler link |
| **Base Separation** | $d$ | **325.0 mm** | Shaft-to-shaft distance along base X-axis |
| **Plane Offset** | $dh$ | **45.0 mm** | Vertical offset between left ($z=0$) and right ($z=dh$) link planes |
| **Maximum Reach** | $R_{max}$ | **~400 mm** | Workspace forward envelope |
| **Payload Capacity** | $m_p$ | **230 – 250 g** | End-effector tool & payload limit |

### URDF Package Structure
* **Meshes** (`URDF/5BAR_urdf/Final.SLDASM/meshes/`):
  * `base_link.STL` — Stationary base mount for both BLDC motors.
  * `proximal_1.STL` & `proximal_2.STL` — Actuated motor crank links.
  * `distal_1.STL` & `distal_2.STL` — Coupler arms with bearing housings.
  * `Endeffector.STL` — Common pivot housing for pen / gripper mounting.
* **ROS Launch Files**:
  * `launch/display.launch` — RViz 3D visualizer.
  * `launch/gazebo.launch` — Gazebo physics simulation environment.
* **Robot Description**: `urdf/Final.SLDASM.urdf` and `package.xml`.

---

## 🖥️ Digital Twin & Software Architecture

The desktop application (`app.py`) provides an interactive digital twin with safety interlocking:

```
fivebar_twin/
├─ app.py                     # Main Tkinter Digital Twin desktop application
├─ set_zero.py                # Standalone motor calibration & zero-tare utility
├─ scan_motors.py             # Diagnostic tool to scan active CAN IDs on bus
├─ make_workspace_map.py      # Generates workspace heatmap (safe/forbidden/unreachable)
├─ rotate_motor.py            # Motor jogging & testing script
├─ requirements.txt           # Python package dependencies
├─ run.bat                    # Double-click launcher for Windows
├─ workspace_map.png          # Visual representation of the classified workspace
│
├─ fivebar/                   # Core Python library
│  ├─ config.py               # Central configuration for geometry, limits & CAN
│  ├─ kinematics.py           # Forward & Inverse Kinematics (closed-loop 5-bar)
│  ├─ collision.py            # 3D capsule continuous collision engine
│  ├─ workspace.py            # Point classification & workspace rasterizer
│  ├─ planner.py              # Joint-space trajectory interpolation & safety check
│  ├─ command.py              # Unified command dispatcher (Twin <-> Hardware)
│  ├─ backends.py             # Simulation Backend & RobStride CAN Hardware Backend
│  ├─ teach_pendant.py        # Teach pendant GUI: jog, waypoint recording, playback
│  ├─ pen_writer.py           # Trajectory execution for writing letters & shapes
│  └─ z_controller.py         # Teensy 4.1 USB serial pneumatic cylinder driver
│
├─ teensy_firmware/           # Firmware for Teensy 4.1
│  ├─ teensy_pneumatic_relay.ino  # Serial protocol for relay & servo actuation
│  └─ README.md               # Teensy wiring and command protocol docs
│
├─ URDF/                      # URDF and CAD models
│  └─ 5BAR_urdf/Final.SLDASM/ # ROS/URDF package with complete STL meshes
│
├─ media/                     # Demonstrations & media assets
│  └─ fivebar_teach_pendant_demo.mp4 # Video of physical robot in Teach Pendant mode
│
├─ Python_Sample-main/        # RobStride Dynamics CAN motor SDK
└─ tests/                     # Automated unit test suite (32 tests)
```

### Digital Twin Capabilities
1. **Interactive Jogging & Cartesian Positioning**: Click anywhere on the vector view or jog individual motors. The twin animates joint states smoothly.
2. **Teach Pendant Interface**:
   * Cartesian steps ($\pm X, \pm Y$ in mm) and Joint steps ($\pm \theta_1, \pm \theta_2$ in degrees).
   * Record, reorder, edit, and save waypoints to JSON sequences.
   * Forward and Backward trajectory execution with variable speed.
   * Direct control over the pneumatic cylinder (UP / DOWN) and gripper (OPEN / CLOSE).
3. **Workspace Classification**:
   * 🟢 **Green (Safe)**: Valid IK solution and free from collisions.
   * 🔴 **Red (Forbidden)**: Solvable IK, but physical links or hubs intersect.
   * ⚫ **Dark (Unreachable)**: Geometric singularity or outside the linkage reach.
4. **Hardware Mirroring**: When switched to **Live (CAN)** mode, the twin displays actual encoder feedback from both motors in real time.

---

## ⚡ Electronics & Hardware Setup

```
   [ Host PC (Windows) ]
       │               │
  (USB / SLCAN)    (USB Serial)
       │               │
       ▼               ▼
[ CANable 2.0 ]   [ Teensy 4.1 ]
       │ (1 Mbps)      │
       ├──────────┐    └─► [ Relay Driver ] ──► [ Pneumatic Solenoid ] ──► [ Z-Axis Cylinder ]
       ▼          ▼
   [ RS-01 ]  [ RS-01 ]
   Motor 1    Motor 2
   (Left)     (Right)
```

* **Actuators**: 2x RobStride RS-01 direct drive brushless motors.
* **CAN Interface**: CANable adapter operating in `slcan` mode at 1,000,000 bps (1 Mbps).
* **Z-Axis Mechanism**: Single-acting pneumatic cylinder for pen raising/lowering, driven by a 12V/24V solenoid valve actuated via Teensy 4.1 digital outputs.

---

## 🚀 Getting Started

### 1. Requirements
* **Python 3.10+** (64-bit Windows recommended). Ensure "Add Python to PATH" is enabled.
* Install required Python dependencies:
  ```bash
  pip install -r requirements.txt
  ```

### 2. Run the Digital Twin
Simply run:
```bash
python app.py
```
*(Or double-click `run.bat` on Windows)*

### 3. Motor Zeroing & Calibration (Physical Robot)
1. Physically position both proximal arms vertically upright (pointing along $+Y$ at $90^\circ$).
2. Run the zero calibration script:
   ```bash
   python set_zero.py
   ```
3. To scan and verify motor IDs on the CAN bus:
   ```bash
   python scan_motors.py
   ```

### 4. Running the Automated Test Suite
Run the 32 comprehensive unit tests covering kinematics, collision checking, workspace classification, teach pendant logic, and planner safety:
```bash
python -m unittest discover -s tests
```

---

## 📑 Project Report Reference

The comprehensive 64-page project dissertation report is available for reference in:
* [`Report/Project Work 1_Report.pdf`](Report/Project%20Work%201_Report.pdf)

It covers:
* Literature survey & patent search on planar parallel mechanisms.
* Mathematical kinematic derivation (Forward & Inverse closed-loop kinematics, Jacobian determinant, singularity analysis).
* Structural design, FEA, and Taguchi optimization.
* Motor sizing and power transmission analysis.
* Experimental validation of trajectory writing and pneumatic pick-and-place tasks.

---

## 📜 Acknowledgements

We express our sincere gratitude to **PSG College of Technology**, the Department of Robotics and Automation Engineering, our faculty guide **Ms. Vishwapriya V**, Head of Department **Dr. B. Vinod**, and Program Coordinator **Dr. G. Subashini** for their continuous support, guidance, and laboratory facilities throughout the development of Phase 1 of this project.
