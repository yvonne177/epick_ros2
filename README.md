# ePick ROS 2

ROS 2 Jazzy driver and operator GUI for a Robotiq ePick vacuum gripper.

## Build

Connect the gripper through a USB-to-RS-485 adapter. In WSL2, attach the adapter
with USB/IP first; a Windows COM port is not automatically available in Linux.
The default serial settings are auto-detected port, 115200 baud, 8N1, and slave
ID 9. See [epick.yaml](epick_ros2/config/epick.yaml) for configuration.

From this workspace:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths epick_ros2 --ignore-src -r -y
colcon build --packages-select epick_ros2
source install/setup.bash
```

## Integrate with a dVRK system

The ePick driver owns the serial port. The rest of the system controls it
through ROS services and records its topics with
[dvrk_data](https://github.com/jhu-dvrk/dvrk_data).

1. Source ROS and the ePick workspace on the driver machine. Start the driver
   and operator GUI (a graphical display is required):

   ```bash
   ros2 launch epick_ros2 epick.launch.py
   ```

   Set `device:=/path/to/serial-device` or
   `config:=/absolute/path/to/parameters.yaml` if needed. Monitor-only mode
   is optional: add `manual:=false` only when an external ROS controller owns
   gripper control. It disables GUI controls but does not disable ROS services.

2. Source ROS and the dvrk_data workspace on the recording machine. Use the same
   `ROS_DOMAIN_ID` across machines and ensure ROS discovery and traffic can
   reach each machine, including across WSL networking.

3. Add the ePick configuration to your existing dvrk_data recording command:

   ```bash
   ros2 run dvrk_data record -c /path/to/your-record-config.json \
     -c /path/to/dvrk_data_epick.json
   ```

   The file is installed at
   `$(ros2 pkg prefix epick_ros2)/share/epick_ros2/config/dvrk_data_epick.json`
   on the ePick machine. Copy it to the recording machine if necessary. You can
   instead copy [dvrk_data_epick.json](epick_ros2/config/dvrk_data_epick.json)
   beside your existing configuration and add its filename to
   `configuration_files`. This requires a dvrk_data version supporting the
   `dvrk_data:record@1.0.0` format.

4. Once the recorder has discovered the topics, connect the gripper and check
   its response and state:

   ```bash
   ros2 service call /epick/connect std_srvs/srv/Trigger '{}'
   ros2 topic echo /epick/state
   ```

   Wait for `ready` before calling `/epick/grip` or `/epick/release` with
   `std_srvs/srv/Trigger`. Check each response and monitor state, object status,
   and faults; an acknowledged command does not prove an object is held.

5. In dvrk_data, confirm the ePick topics are found and enabled, then start the
   system recording. The session's `rosbag` contains ePick and system data
   together; inspect it with `ros2 bag info /path/to/session/rosbag`.

The configuration records `/epick/state`, `/epick/commands`, `/epick/settings`,
`/epick/connected`, `/epick/vacuum_pressure`, and `/epick/status`. State and
command messages contain JSON with timestamps and grip settings; pressure is
in kPa relative to ambient. dvrk_data timestamps bag messages on receipt, so
account for network latency and clock differences when aligning data.

Topics are configured as `continuous`: they record after the first acquisition
starts, including between video intervals. Set `continuous` to `false` in a
local copy to record only during active intervals. dvrk_data uses volatile
subscriptions, so settings and connection changes published before subscription
are not replayed; grip settings are also present in each state sample and
command result. Telemetry stops when disconnected: missing data is unknown,
not evidence of a particular connection state.

Startup does not connect, grip, or release automatically. Connect/reconnect
requests activation, which may reset the gripper; do not connect while relying
on it to hold a load. `/epick/hold` is not an emergency stop or a guarantee of
load retention. Support loads and monitor pressure and faults.

## Standalone operation

Run `ros2 launch epick_ros2 epick.launch.py` for the manual GUI, or
`ros2 run epick_ros2 epick_gui` when the driver is already running. The GUI
or `/epick/start_recording` and `/epick/stop_recording` services can create a
separate recording under `~/.ros/epick_data/` by default. The folder selected
in the GUI is the output base; each recording creates a timestamped session
folder containing a ROS bag, `telemetry.csv`, `events.csv`, `vacuum.csv`,
`vacuum.png`, and `session.json`. The vacuum CSV includes UTC timestamps,
elapsed seconds, vacuum percentage, and pressure in kPa, so the complete
telemetry curve can be recreated in spreadsheet software. Session metadata
records the recording start, stop, and duration. This recorder is independent
of dvrk_data.

Other `std_srvs/srv/Trigger` services include `/epick/reconnect`,
`/epick/disconnect`, `/epick/activate`, and `/epick/hold`. Configure the driver
through ROS parameters; set interdependent parameters atomically using
`set_parameters_atomically`. `/epick/connected` uses transient-local durability
for subscribers that need its retained value.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
/usr/bin/python3 -m pytest epick_ros2/test -q
```
