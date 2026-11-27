# Teleoperation UGV – Controlling AgileX Limo Pro Using Logitech G923 TRUEFORCE

**Project Folder:** `ICVProject`  
**ROS 2 Package:** `icv_teleop`

---

## 1. Project Introduction

This project implements a complete, modular, safety-first teleoperation system for controlling an **AgileX Limo Pro** Unmanned Ground Vehicle (UGV) using a **Logitech G923 TRUEFORCE Racing Wheel and Pedals** over **ROS 2**.

The wheel and pedals behave like a real vehicle cockpit: turning the wheel steers the robot left or right, pressing the accelerator controls forward speed, pressing the brake decelerates or commands a full stop, and dedicated safety interlocks (Emergency Stop, Dead-Man enable, watchdog timeouts, and disconnect lockouts) prevent unintended robot motion.

---

## 2. Project Objectives

- Detect and calibrate a Logitech G923 racing wheel and pedal set without hardcoding driver axis indices.
- Process raw wheel and pedal axes with normalization, dead zones, configurable sensitivity curves, and smoothing.
- Convert operator inputs into safe `geometry_msgs/msg/Twist` velocity commands supporting both **Differential** and **Ackermann** Limo Pro drive modes.
- Enforce multi-layer safety: zero-velocity startup, deliberate dead-man enable, hardware/software Emergency Stop, stale-input watchdog, and non-auto-resuming disconnect lockout.
- Provide a real-time **PySide6** control dashboard (`TELEOPERATION UGV CONTROL SYSTEM`) that never blocks the GUI thread.
- Provide an isolated **Simulation Mode** (default) so the entire control, safety, and visualization pipeline can be verified without physical hardware.

---

## 3. Hardware Requirements

- **UGV:** AgileX Limo Pro (supporting Differential or Ackermann mode via `limo_ros2` / `limo_base`)
- **Controller:** Logitech G923 TRUEFORCE Racing Wheel & Pedals (PlayStation/PC USB ID `046d:c266`/`c267` or Xbox/PC `046d:c26e`/`c26d`)
- **Host PC:** x86_64 Linux workstation/laptop running Ubuntu (tested environment: Ubuntu 26.04.1 LTS)
- **Connectivity:** USB connection to G923; Wi-Fi / Ethernet / USB-CAN link to Limo Pro

---

## 4. Software Requirements

- **OS:** Ubuntu Linux (24.04 / 26.04 LTS)
- **ROS 2:** ROS 2 **Lyrical** (recommended for Ubuntu 26.04 Resolute) or Jazzy/Humble
- **Python:** Python 3.10+ (tested on Python 3.14.4)
- **Python Libraries:** `PySide6`, `PyYAML`, `evdev`, `pytest`
- **ROS 2 Packages:** `rclpy`, `sensor_msgs`, `geometry_msgs`, `std_msgs`, `nav_msgs`, `joy`, `ament_index_python`, `colcon`
- **Robot Driver (for physical robot):** `limo_ros2` (`limo_base`, `limo_msgs`)
- **IDE:** Visual Studio Code

---

## 5. System Architecture

The system separates pure-Python control/safety logic from ROS 2 wrappers and the GUI:

1. **Hardware Input Layer** (`hardware_g923.py`, `g923_input_node.py`, `input_calibration.py`):
   - Discovers the Logitech G923 via `/proc/bus/input/devices` and reads `evdev` (or ROS `/joy` or `SimulatedWheel`).
   - Detects controller disconnection immediately.
2. **Input Processing Layer** (`input_processing.py`):
   - Normalizes steering to `[-1.0 (left), +1.0 (right)]` and pedals to `[0.0 (released), 1.0 (pressed)]`.
   - Applies dead zones, sensitivity curves, EMA smoothing, and rejects `NaN`/`Inf`/short frames.
3. **Safety Layer** (`safety.py`, `safety_monitor_node.py`):
   - Enforces zero velocity at startup, dead-man switch, latched E-stop, input staleness timeout (`250 ms`), disconnect lockout, and strict simulation topic isolation.
4. **Vehicle Control Layer** (`vehicle_control.py`, `vehicle_controller_node.py`):
   - Single authoritative `Twist` publisher (avoids conflicting duplicate publishers on `/cmd_vel`).
   - Applies acceleration/deceleration limits, coasting slowdown, braking stop, and Differential (`rad/s`) vs Ackermann (`rad` steering) mapping.
5. **ROS 2 Communication & Status Layer** (`robot_status_node.py`, `teleoperation.launch.py`):
   - Monitors `/limo_status` (`LimoStatus`), `/odom`, and `/imu` and checks chassis `motion_mode` compatibility.
6. **Dashboard & Simulation Layer** (`teleop_dashboard.py`, `simulation/`):
   - Live PySide6 dashboard communicating via a non-blocking ROS 2 background spin thread or standalone `SimulationController`.

---

## 6. Project Folder Structure

```text
ICVProject/
├── .vscode/
│   ├── launch.json               # VS Code debug configurations
│   ├── settings.json             # Python venv & pytest configuration
│   └── tasks.json                # One-click build, sim, calibration, robot, test tasks
├── config/
│   ├── g923_config.yaml          # Calibrated wheel/pedal axes & button mappings
│   ├── robot_config.yaml         # Limo Pro mode, topics, and velocity limits
│   └── safety_config.yaml        # E-stop, dead-man, and watchdog settings
├── launch/
│   └── teleoperation.launch.py   # Starts all ROS 2 nodes + dashboard
├── resource/
│   └── icv_teleop                # ament_index package marker required by colcon
├── scripts/
│   ├── build_project.sh          # Sources ROS 2 and builds with colcon
│   ├── calibrate_g923.sh         # Runs G923 axis monitor / interactive calibrator
│   ├── run_robot.sh              # Launches real robot teleoperation safely
│   ├── run_simulation.sh         # Launches isolated simulation (GUI or headless)
│   ├── setup_environment.sh      # Detects & sources ROS 2, workspace overlay, and .venv
│   └── stop_teleoperation.sh     # Safely triggers E-stop, sends zero Twist, stops nodes
├── simulation/
│   ├── __init__.py
│   ├── simulated_wheel.py        # Sample steering/pedal trajectory generator
│   └── simulation_controller.py  # Isolated simulation pipeline runner
├── src/
│   └── icv_teleop/               # ROS 2 ament_python package source directory
│       ├── __init__.py
│       ├── config_loader.py
│       ├── g923_input_node.py
│       ├── hardware_g923.py
│       ├── input_calibration.py
│       ├── input_processing.py
│       ├── robot_status_node.py
│       ├── safety.py
│       ├── safety_monitor_node.py
│       ├── teleop_dashboard.py
│       └── vehicle_control.py
│       └── vehicle_controller_node.py
├── tests/
│   ├── test_input_processing.py
│   ├── test_safety.py
│   └── test_vehicle_controller.py
├── .gitignore
├── package.xml
├── README.md
├── setup.cfg
└── setup.py
```

*Note on Workspace Design:* `ICVProject` is self-contained as a single-package ROS 2 workspace (`package.xml` + `src/icv_teleop/` + `resource/icv_teleop`). Running `colcon build` inside `ICVProject` places `build/`, `install/`, and `log/` locally inside `ICVProject/` (ignored by `.gitignore`) so no external workspace directory is needed.

---

## 7. Installation Instructions

### Step 7.1: Install Python Environment (Already Configured Locally)

Inside `ICVProject`:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install PyYAML PySide6 evdev pytest
```

### Step 7.2: Install ROS 2 (Ubuntu 26.04 Resolute -> ROS 2 Lyrical)

On Ubuntu 26.04 LTS, install ROS 2 Lyrical and `colcon` when you are ready to run full ROS 2 nodes and the physical robot:

```bash
sudo apt update
sudo apt install -y ros-lyrical-ros-base ros-lyrical-joy ros-lyrical-teleop-tools \
  python3-colcon-common-extensions joystick
```

---

## 8. ROS 2 Setup & Build

1. Source the environment helper (it automatically detects `/opt/ros/lyrical` or other ROS 2 distros):
   ```bash
   source scripts/setup_environment.sh
   ```
2. Build the `icv_teleop` package with `colcon`:
   ```bash
   ./scripts/build_project.sh
   ```

---

## 9. Logitech G923 Connection

1. Plug the Logitech G923 USB cable into your Linux PC and connect its 24V power adapter (required for wheel centering/calibration).
2. Verify Linux detects the device:
   ```bash
   lsusb | grep -i logitech
   cat /proc/bus/input/devices | grep -A 5 -i "G923"
   ```
3. If opening `/dev/input/event*` returns `Permission denied`, check `groups` to ensure your user belongs to the `input` group (`sudo usermod -aG input $USER`, then log out and back in) or configure a udev rule for Vendor `046d`.

---

## 10. G923 Calibration Procedure

**Never rely on assumed axis numbers.** Run the calibration utility before driving the physical robot:

1. List detected G923 devices:
   ```bash
   ./scripts/calibrate_g923.sh --list
   ```
2. Inspect all raw axes and buttons in real time while turning the wheel and pressing each pedal:
   ```bash
   ./scripts/calibrate_g923.sh --monitor
   ```
3. Run the guided interactive calibrator to record steering (`min`, `center`, `max`), accelerator (`released`, `pressed`), brake (`released`, `pressed`), dead-man button, and E-stop button into `config/g923_config.yaml`:
   ```bash
   ./scripts/calibrate_g923.sh
   ```
   This sets `calibrated: true` in `config/g923_config.yaml`.

---

## 11. AgileX Limo Pro Connection

1. Ensure the Limo Pro ROS 2 driver (`limo_ros2`) is installed/sourced on the robot or host and verify its active topics:
   ```bash
   ros2 topic list
   ros2 topic info /cmd_vel
   ros2 topic echo /limo_status --once
   ```
2. Check `motion_mode` on `/limo_status` (`0 = differential`, `1 = ackermann`) and set `drive_mode` in `config/robot_config.yaml` to match your physical chassis setup.
   - **Differential mode:** `linear.x` = forward speed (`m/s`), `angular.z` = yaw rate (`rad/s`).
   - **Ackermann mode:** `linear.x` = forward speed (`m/s`), `angular.z` = steering angle/curvature (`rad`), bounded by `max_steering_angle_rad`.

---

## 12. Simulation Instructions (Default Mode)

Simulation mode is enabled by default (`operating_mode: "simulation"`) and **strictly isolated** from `/cmd_vel`.

- **Launch the PySide6 Dashboard in Simulation Mode:**
  ```bash
  ./scripts/run_simulation.sh
  ```
  Click **Start Teleoperation**, toggle **Enable Control (Dead-Man): ON**, and select scenarios (`slalom`, `figure8`, `accelerate_brake`, `estop_test`, or `manual` sliders).

- **Run Headless CLI Simulation:**
  ```bash
  ./scripts/run_simulation.sh headless slalom
  ```

---

## 13. Real Robot Execution Instructions

Only run after calibrating the G923 and lifting the Limo Pro wheels off the ground for initial verification:

```bash
# Differential drive chassis
./scripts/run_robot.sh differential

# OR Ackermann steering chassis
./scripts/run_robot.sh ackermann
```

To stop immediately at any time:
- Press the **EMERGENCY STOP** button in the dashboard or on the G923 wheel, **OR**
- Run `./scripts/stop_teleoperation.sh`.

---

## 14. VS Code Execution Instructions

Open `ICVProject` directly in Visual Studio Code (`code /home/ahmad/Downloads/ICVProject`).

Press **`Ctrl+Shift+P` -> `Tasks: Run Task`** and choose:
- **Run Simulation (Dashboard)** — Launches the PySide6 control dashboard in isolated simulation mode.
- **Run Simulation (Headless CLI)** — Streams simulated telemetry to the VS Code terminal.
- **Run Unit Tests (pytest)** — Executes the automated test suite.
- **Run Hardware Calibration (G923)** / **Monitor Raw G923 Axes** — Inspects and calibrates the physical wheel.
- **Build ROS 2 Project** — Sources ROS 2 and runs `colcon build`.
- **Start Real Robot Teleoperation (Differential / Ackermann)** — Launches full ROS 2 teleoperation.
- **Stop Teleoperation Safely** — Triggers E-stop, publishes zero velocity, and terminates nodes.

---

## 15. Troubleshooting

| Issue | Likely Cause | Fix |
|---|---|---|
| `colcon: command not found` | ROS 2 not installed yet | Install `ros-lyrical-ros-base` and `python3-colcon-common-extensions` |
| `Permission denied` on `/dev/input/event*` | User lacks `input` group access | Add user to `input` group and re-login |
| Wheel turns wrong direction | Driver axis polarity inverted | Set `axes.steering.invert: true` in `config/g923_config.yaml` |
| Robot stuck in `CALIBRATION_REQUIRED` | Physical wheel not calibrated yet | Run `./scripts/calibrate_g923.sh` |
| Robot stuck in `DISCONNECTED_LATCHED` | Controller unplugged mid-run | Reconnect wheel, then press Reset E-Stop / Re-enable |
| Robot stuck in `MODE_MISMATCH` | Config `drive_mode` != Limo chassis mode | Match `drive_mode` in `config/robot_config.yaml` to `/limo_status` |

---

## 16. Safety Instructions

1. **Always start with the Limo Pro wheels lifted** or in a wide, obstacle-free test area.
2. **Keep the physical hardware E-stop switch** on the Limo Pro within arm's reach at all times.
3. **Never bypass the dead-man enable** or raise `max_linear_velocity_mps` above `0.50 m/s` until steering polarity, braking, and E-stop have been verified.
4. **Never auto-resume after disconnection:** if the wheel disconnects, the robot stops and stays locked out until you deliberately reset and re-enable.
5. **Verify Ackermann vs Differential mode** before commanding movement so steering angles are never misapplied as angular velocities.
