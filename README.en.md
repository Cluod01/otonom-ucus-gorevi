<div align="center">

<a href="./README.md">🇹🇷 Türkçe</a> | <b>🇬🇧 English</b>

</div>

https://github.com/user-attachments/assets/f25f4cb8-5507-4805-b1dd-489fd50183f2

# PX4 SITL + Gazebo Harmonic + ROS 2 Humble UAV Offboard Control

A guide to setting up an autonomous UAV simulation, building the communication bridge, and executing a state-machine-based mission using **Gazebo Harmonic**, **PX4 Autopilot (SITL)**, **Micro XRCE-DDS Agent**, and **ROS 2 Humble (Python)** on Ubuntu 22.04.

## System Architecture

Gazebo, PX4, and the Python control script run as separate processes communicating over network sockets:

```text
[ Python Code (iha_kontrol.py) ]
               ↕  (ROS 2 Topics — px4_msgs)
   [ Micro XRCE-DDS Agent ]   (UDP 8888 Bridge)
               ↕  (uORB Messages)
     [ PX4 SITL Autopilot ]   (Flight Controller)
               ↕  (gz_bridge — Physics/Sensor Data)
    [ Gazebo Harmonic Sim ]   (3D World and Physics Engine)
```

| Component | Role |
| :--- | :--- |
| **Gazebo Sim (`gz sim`)** | Simulates gravity, aerodynamics, motor thrust, and sensors (IMU, GPS, barometer). |
| **PX4 SITL** | Runs EKF/PID stabilization and safety arming checks as the virtual flight controller. |
| **Micro XRCE-DDS Agent** | UDP bridge translating PX4 uORB messages to and from ROS 2 DDS topics. |
| **`px4_msgs`** | Message definitions required for Python code to interpret PX4 commands and telemetry. |
| **`iha_kontrol.py`** | High-level autonomy node built with `rclpy`. |

---

## Requirements

* **Operating System:** Ubuntu 22.04 LTS
* **ROS Distribution:** ROS 2 Humble Hawksbill
* **Simulator:** Gazebo Harmonic (installed via PX4's `ubuntu.sh` script)
* **Autopilot:** PX4-Autopilot (`v1.18.0-beta1` or current `main` branch)

---

## Installation (One-Time)

### 1. ROS 2 Humble
```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. PX4-Autopilot and Gazebo Dependencies
```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
```
> Reboot your computer after installation completes and verify Gazebo is installed with `gz sim --version`.

### 3. Micro XRCE-DDS Agent
```bash
cd ~
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```

### 4. Building `px4_msgs`
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/PX4/px4_msgs.git
cd ~/ros2_ws
colcon build --packages-select px4_msgs
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## Running the Simulation

Use **3 separate terminals** each time you launch the simulation:

### 0. Cleanup (If Needed)
To terminate leftover processes and lock files from a previous session:
```bash
pkill -9 -f px4; pkill -9 -f "gz sim"; pkill -9 -f MicroXRCEAgent; rm -f /tmp/px4_lock-* /tmp/px4-sock-*
```

### Terminal 1 — Gazebo + PX4 SITL
Launch with the `baylands` world and `gz_standard_vtol` model:
```bash
cd ~/PX4-Autopilot && PX4_GZ_WORLD=baylands make px4_sitl gz_standard_vtol
```
> Wait until `INFO [commander] Ready for takeoff!` appears in the terminal.
> On the first run, enter these commands once in the `pxh>` console to allow arming without a GCS connection:
> ```bash
> param set NAV_DLL_ACT 0
> param save
> ```

### Terminal 2 — Micro XRCE-DDS Bridge
```bash
MicroXRCEAgent udp4 -p 8888
```
> The bridge is ready once `synchronized with time offset...` lines appear in Terminal 1.

### Terminal 3 — Python Control Script
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
python3 iha_kontrol.py
```

---

## Mission Flow (`iha_kontrol.py`)

The script uses a **state machine** driven by `/fmu/out/vehicle_local_position_v1` position feedback rather than fixed timers:

1. **INIT:** Streams `OffboardControlMode` and `TrajectorySetpoint` for 1 second (10 Hz), then switches to Offboard mode and arms the motors.
2. **TAKEOFF:** Climbs to 5 m altitude (`z = -5.0` in NED coordinates).
3. **FORWARD:** Moves 10 m North (`x = 10.0`).
4. **TURN_LEFT:** Yaws 90° left in place (`yaw = -π/2`).
5. **MOVE_LEFT:** Moves 5 m in the new heading direction (`y = -5.0`).
6. **LAND:** Lands using the `VEHICLE_CMD_NAV_LAND` command.

### Technical Notes
* **Coordinate Frame (NED):** `+X` North (forward), `+Y` East (right), `-Y` West (left), `-Z` Up (altitude).
* **QoS Profile:** Uses `BEST_EFFORT` and `TRANSIENT_LOCAL` for PX4 compatibility.
* **Heartbeat Rule:** PX4 requires at least `2 Hz` setpoint streaming in Offboard mode for safety (`10 Hz` is used here).
* **Target Tolerance:** Advances to the next state when the Euclidean distance between the current position and target drops below `0.6 m`.

---

## Troubleshooting

| Error / Warning | Cause | Solution |
| :--- | :--- | :--- |
| `Preflight Fail: No connection to the GCS` | The `standard_vtol` profile requires a GCS link by default. | Run `param set NAV_DLL_ACT 0` and `param save` in `pxh>` (or open QGroundControl). |
| `previous session found on the agent` → `Segmentation fault` | An old `MicroXRCEAgent` remained running while PX4 restarted. | Stop the Agent before restarting; start PX4+Gazebo first, then start the Agent. |
| `PX4 server already running for instance 0` | A background PX4 process or `/tmp/px4_lock-*` file remains. | Clean up with `pkill -9` and `rm -f /tmp/px4_lock-* /tmp/px4-sock-*`. |
| Topics are visible but commands do not reach PX4 | PX4 `v1.18` appends `_v1` version suffixes to topic names. | Check active names with `ros2 topic list \| grep fmu` (`/fmu/in/vehicle_command_v1`). |
| `RCLError: rcl_shutdown already called` on `Ctrl + C` | `shutdown()` is called twice when ROS 2 Humble auto-triggers shutdown. | Guard with `if rclpy.ok(): rclpy.shutdown()`. |
