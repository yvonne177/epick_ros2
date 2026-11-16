# ePick ROS 2

ROS 2 Jazzy driver and operator GUI for controlling and recording a Robotiq ePick
vacuum gripper over Modbus RTU.

## Build

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths epick_ros2 --ignore-src -r -y
colcon build --packages-select epick_ros2
source install/setup.bash
```

## Run

Launch the driver and GUI:

```bash
ros2 launch epick_ros2 epick.launch.py
```

The GUI requires a graphical display. To leave the graph and suction-level
indicators visible while an upper-level ROS policy controls the gripper, run:

```bash
ros2 launch epick_ros2 epick.launch.py manual:=false
```

In monitor-only mode the GUI disables its connection, activation, settings, and
grip/release controls; telemetry, the live graph, and red/yellow/green suction
indicators remain visible. The upper-level node controls the driver through its
ROS services.

To use a specific serial port or parameter file, replace the example paths:

```bash
ros2 launch epick_ros2 epick.launch.py device:=/path/to/serial-device
ros2 launch epick_ros2 epick.launch.py config:=/absolute/path/to/parameters.yaml
```

## Hardware and operation

- Connect a USB-to-RS-485 adapter to the Linux system. In WSL2, forward the
  adapter into WSL with USB/IP; a Windows COM port does not automatically map
  to a WSL serial device.
- To forward the adapter, find its bus ID with `usbipd list` in Windows
  PowerShell. In **Administrator PowerShell**, bind it once:

  ```powershell
  usbipd bind --busid <BUSID>
  ```

  Then attach it for the current WSL session from regular PowerShell:

  ```powershell
  usbipd list
  usbipd attach --wsl --busid <BUSID>
  ```

  In WSL, check that it is visible and note its Linux device path:

  ```bash
  lsusb
  ls /dev/ttyUSB*
  ```

- Defaults are adapter `auto`, 115200 baud, 8N1, and Modbus slave ID 9. See
  [epick.yaml](epick_ros2/config/epick.yaml) to change defaults.
- Startup does not connect, grip, or release automatically. Connect/reconnect
  verifies status and requests activation; activation does not start the pump.
  If the gripper is not ready, activation resets/reasserts its activation bit, so
  do not connect or reconnect while relying on it to hold a load. Issue Grip
  explicitly when vacuum is needed.
- Recordings are saved under `~/.ros/epick_data/` by default.

To open only the GUI when a driver is already running:

```bash
ros2 run epick_ros2 epick_gui
```

## Connect a higher-level ROS system

The driver owns the serial port; the higher-level ROS node uses services and
topics instead of communicating with the gripper directly. Start the launch
with `manual:=false` to keep the GUI as a monitor while your node controls the
driver. This disables GUI control buttons, but does not prevent other ROS
clients from sending commands.

1. Source ROS in each terminal. On the driver machine, also source this
   workspace's `install/setup.bash`. Use the same `ROS_DOMAIN_ID` on both
   systems and ensure ROS 2 discovery and traffic can reach across the network
   (including WSL networking, if applicable).
2. Verify discovery with `ros2 service list` and `ros2 topic list`. Call
   `/epick/connect` and check its response. Connect requests activation if
   needed; wait for `ready` in `/epick/state` before commanding the gripper.
3. Configure the driver through ROS parameters, then call `/epick/grip` or
   `/epick/release`. Check each service response and monitor telemetry for
   completion, faults, and object status. A successful response is a Modbus
   acknowledgement, not proof that an object is held.

All commands below use `std_srvs/srv/Trigger` and return `success` and `message`:

| Service | Purpose |
|---|---|
| `/epick/connect`, `/epick/reconnect`, `/epick/disconnect` | Control the serial connection |
| `/epick/activate`, `/epick/grip`, `/epick/release`, `/epick/hold` | Command the gripper |
| `/epick/start_recording`, `/epick/stop_recording` | Control recording |

| Topic | Type and contents |
|---|---|
| `/epick/state` | `std_msgs/msg/String`: JSON with `ready`, `object_status`, `fault_code`, `vacuum_percent`, `pressure_kpa`, and timestamps |
| `/epick/connected` | `std_msgs/msg/Bool`: connection status |
| `/epick/vacuum_pressure` | `std_msgs/msg/Float64`: pressure in kPa relative to ambient (negative during vacuum) |
| `/epick/commands` | `std_msgs/msg/String`: JSON command results |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`: device and driver diagnostics |

`/epick/connected` uses transient-local durability; use matching QoS when a
late-joining subscriber needs the retained status. Telemetry is published only
while connected, so treat missing or stale samples as unknown.

Example commands from a sourced ROS terminal:

```bash
ros2 service call /epick/connect std_srvs/srv/Trigger '{}'
ros2 topic echo /epick/state
# In another terminal, set a grip timeout and request a grip:
ros2 param set /epick_driver grip_timeout 5.0
ros2 service call /epick/grip std_srvs/srv/Trigger '{}'
ros2 service call /epick/release std_srvs/srv/Trigger '{}'
```

Set interdependent parameters atomically using the driver's
`set_parameters_atomically` service. `/epick/hold` is not an emergency stop or
a guarantee of load retention; support loads and monitor faults and pressure.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
/usr/bin/python3 -m pytest epick_ros2/test -q
```
