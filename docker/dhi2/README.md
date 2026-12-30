# AI Worker DHI 2 development

Run these commands at the repository root with Git, Python 3, PyYAML,
Docker and the Compose plugin installed on the host.

A checkout under `dhi2/ai_worker` selects the development container automatically.
In other directories, set the project name before the first start. The local
`.dhi2/` directory also identifies a development workspace.

```bash
export AI_WORKER_DHI2_PROJECT=dhi2-ai-led
./docker/container.sh start
./docker/container.sh enter
```

The start helper reads the exact [SDK #710](https://github.com/ROBOTIS-GIT/DynamixelSDK/pull/710)
and [DHI #131](https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface/pull/131)
commits from `ai_worker_ci.repos`. The first run downloads only the two driver
checkouts into the ignored `.dhi2/` directory. The shared drivers and
OpenMANIPULATOR workspace are independent. A checkout at the wrong commit stops
startup. Preserve your local edits and move that checkout aside before retrying.
Edits at the pinned HEAD stay in place.

Startup builds the ROS SDK 5.0.0 package, DHI 2.0.0 and all AI Worker packages
together on the AI Worker 2.5.2 Jazzy image. It checks the ROS package prefixes,
the Python SDK used for hand detection and the SDK library selected by DHI.
A local Zenoh router listens on loopback in this container. Use the normal
bringup launch files without extra LED or driver options. The development
container has no host devices. Use mock hardware or private pseudo-terminals.

| Container path | Storage |
| --- | --- |
| `/work/ai_worker/src/DynamixelSDK` | Writable host `ai_worker/.dhi2/DynamixelSDK` |
| `/work/ai_worker/src/dynamixel_hardware_interface` | Writable host `ai_worker/.dhi2/dynamixel_hardware_interface` |
| `/work/ai_worker/src/ai_worker` | Writable host AI Worker checkout |
| `/work/ai_worker/{build,install,log}` | Volume per Compose project and pair of driver commits |

Edit the ROS SDK under `src/DynamixelSDK/ros/dynamixel_sdk`. Run `cb` or
`colcon build` in the container at `/work/ai_worker` and restart the ROS
processes using the rebuilt libraries. Both `ros2 pkg prefix dynamixel_sdk` and
`ros2 pkg prefix dynamixel_hardware_interface` should print
`/work/ai_worker/install`. Run `./docker/container.sh stop` on the host to
remove this container and keep its volume. The default project is
`dhi2-ai-worker`. For isolated runs use the same `AI_WORKER_DHI2_PROJECT`
for start, enter and stop.

## Serial port ownership

Use one owner for each physical bus. Serialize each transaction through RX,
including separate TX and RX calls. The SDK's `is_using_` flag provides no
mutual exclusion. Different device names can point to the same serial device.
Check aliases before using real ports. Avoid parallel full-follower and
standalone-base launches on the same hardware. Stop other port probes and
maintenance tools first. Hand auto-detection finishes before DHI opens the bus.

The profiles keep their existing serial protocol selection and built-in
`/param/dxl_model` tables. No HUB or Optimized Sync setting is needed. If
using Optimized Sync in a separate integration, allow one active group per
port and reconfigure it after reopening the port or changing the HUB baud rate.

## Models

| Bringup configuration | Default DHI 2 diagnostics per component | Model-specific behavior |
| --- | --- | --- |
| BG2 rev2, rev3, rev4 and W1 | 19 follower devices | Rev4 and W1 include Cartesian teleoperation and a dedicated ID 91 LED bus. Rev2 and rev3 keep native joint trajectory controllers when their revision-specific teleoperation configuration is absent. |
| BH5 rev1 | 17 directly connected follower motors | Both HX5 hands retain their joint, effort and GPIO interfaces. |
| SH5 rev1 | 20 directly connected follower motors, 4 base devices, 2 sensor devices | The robot manager claims the eight head LED outputs and monitors fresh follower diagnostics with its existing 500 ms watchdog. Both hand controllers and pressure broadcasters remain available. |
| A1 and A2 leaders | 18 per leader | Use each leader's original joystick and trigger controller configuration. |
| LG2 leader | 9 per side | Left and right buses have distinct component names on the diagnostics topic. |
| Standalone mobile base (SG2 or W2 controller layout) | 3 steering, 4 drive, 2 sensor devices | Uses the shared SG2 base description and the selected controller layout. |
| W2 and SG2 full followers | 22 follower devices | The existing DHI 2 LED and IMU paths are preserved. |

The SH5 and BH5 follower descriptions select `diagnostics_device_scope=direct_motors` for their shared arm/hand bus. This selects GPIOs of type `dxl` for per-device reports while retaining the full bus configuration for control. Other components default to all configured identities when diagnostics are enabled. The per-component capacity is 32.

## DHI feedback and commands

The development profiles omit DXL management service and legacy state topic names.
The manager never sends register, reboot or torque requests. It drives the eight
head LED command interfaces on W1, BG2 rev4, W2, SG2 and SH5. The DHI sensor driver writes
changed bytes. LED commands are not device acknowledgements.

The arm has an explicit `ffw_watchdog_source` marker. The manager observes its
`<component>/bus` report on `/diagnostics` using the controller executor.
The 500 ms watchdog uses advancing `valid_group_responses` and the age of
the last response including report transit time. Red stays latched through controller deactivation until
reactivation if the LED bus is available. The periodic update does not spin or ask DHI for a register.
Device ticks show recovery between reports. W1 and BG2 rev4 read a single
two-byte Realtime Tick on ID 1 without battery feedback. W2, SG2 and SH5
require both battery ticks to advance. Missing diagnostics still trigger the watchdog.

On W2, SG2 and SH5 the arm group reads a two-byte `Realtime Tick` with `Present Input Voltage` on
IDs 1 and 61. The first tick is a baseline. A new tick and positive finite voltage
allow a publication on the corresponding battery topic. Held handles during a
group read failure pause publication on both sides. Consumers must expire old
messages. The stamp records observation by the manager. The two handles are
separate and do not constitute an atomic SDK receive timestamp. Mock, simulation
and public descriptions do not request these additional fields.

`disable_torque_on_error` is read-only and defaults to false. Enabling it
rejects the five managed follower launches before hardware startup. The controller
also rejects the setting if loaded directly. Fault indication and controller
state do not certify torque OFF. The driver owns its existing startup and
shutdown behavior. Use `/joint_states`, `/dynamic_joint_states` and
`/diagnostics` for the feedback they expose.

The G40 IMU accelerometer and gyro axes exposed through `/dynamic_joint_states` carry raw 16-bit values on SH5, SG2, W2 and the standalone base. Interpret the six axes as signed 16-bit samples when decoding negative values.
