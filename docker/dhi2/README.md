# AI Worker DHI 2 development

Run these commands at the repository root with Git, Python 3, PyYAML,
Docker and the Compose plugin installed on the host.

A checkout under `dhi2/ai_worker` selects the development container automatically.
In other directories, set the project name below before the first start.
Keep it unique for each checkout. The local `.dhi2/` directory also identifies
a development workspace. Unmarked release checkouts retain the release workflow.

```bash
export AI_WORKER_DHI2_PROJECT=dhi2-ai-led
./docker/container.sh start
./docker/container.sh enter
```

Inside that isolated container, run a software-only smoke test.

```bash
cd /work/ai_worker
ros2 pkg prefix dynamixel_hardware_interface
ros2 pkg prefix dynamixel_sdk
build/ffw_robot_manager/test_bringup_readiness
build/ffw_robot_manager/test_head_led
python3 -m pytest -q -p no:cacheprovider src/ai_worker/ffw_bringup/test/test_dhi2.py
ros2 launch ffw_bringup w2_follower_ai.launch.py use_mock_hardware:=true \
  init_position:=false launch_cameras:=false launch_lidar:=false start_rviz:=false
```

This mock launch checks the ROS graph. The green pulse requires DHI reports
and cannot be demonstrated with GenericSystem. A PTY fixture must emulate
the arm ticks and every required DHI bus to test the LED path offline.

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
| BG2 rev2, rev3, rev4 and W1 | 19 follower devices, one head device on rev4 and W1 | Rev4 and W1 include Cartesian teleoperation and a dedicated ID 91 LED bus. Rev2 and rev3 keep native joint trajectory controllers when their revision-specific teleoperation configuration is absent. |
| BH5 rev1 | 17 directly connected follower motors | Both HX5 hands retain their joint, effort and GPIO interfaces. |
| SH5 rev1 | 20 directly connected follower motors, 4 base devices, 2 sensor devices | The robot manager claims the eight head LED outputs and monitors fresh follower diagnostics with its existing 500 ms watchdog. Both hand controllers and pressure broadcasters remain available. |
| A1 and A2 leaders | 18 per leader | Use each leader's original joystick and trigger controller configuration. |
| LG2 leader | 9 per side | Left and right buses have distinct component names on the diagnostics topic. |
| Standalone mobile base (SG2 or W2 controller layout) | 3 steering, 4 drive, 2 sensor devices | Uses the shared SG2 base description and the selected controller layout. |
| W2 and SG2 full followers | 22 follower devices, 4 base and 2 sensor devices | The existing DHI 2 LED and IMU paths are preserved. |

The SH5 and BH5 follower descriptions select `diagnostics_device_scope=direct_motors` for their shared arm/hand bus. This selects GPIOs of type `dxl` for per-device reports while retaining the full bus configuration for control. Other components default to all configured identities when diagnostics are enabled. The per-component capacity is 32.

## Recognizing a running follower

Use the regular follower launch from the DHI 2 container. No LED flag or second
serial owner is needed. **Watch for a short green pulse, a return to the source
color, then another pulse.** Allow about eight seconds to observe the pattern.
A single color, even green, does not establish readiness. This display covers
the configured control stack only. It cannot authorize motion, certify torque
or E-stop state, or confirm that a camera, lidar, app or model is working.

| Indication on both sides unless noted | Meaning and action |
| --- | --- |
| Amber breathing | Waiting for startup, initial motion or source selection. |
| Solid red | Startup or source switching exceeded the deadline. Look for the last `Bringup LED` log line. New evidence can still complete startup. |
| Blinking amber | A previously ready system has lost a required controller, hardware, device clock, RX evidence, manager report or control source. |
| Blinking red | Arm watchdog, hardware error, reported active E-stop, failed DHI phase or control error. A latched fault survives controller deactivation. Resolve it before reactivation. |
| Blinking purple | Changing control source. No ready pulse during the transition. |
| Green for 600 ms every 4 s, between source colors | The host is actively refreshing a ready indication. Both sides use static RGB for green. Firmware blinking alone cannot produce this sequence. |
| Breathing cyan between green pulses | External model control selected. This says nothing about inference or incoming motion commands. |
| White or yellow between green pulses | Teleoperation or swerve. Each selected arm is solid, each other arm breathes. |
| Solid cyan | A clean manager deactivation requested shutdown. A fault takes precedence. This is not confirmation of shutdown. |

The manager requests the eight ID 91 bytes through DHI. The driver serializes
changes, acknowledges at most one changed byte per sensor write cycle and backs
off for 500 ms after an error. Brief mixed colors are possible. A rejected byte
can leave different indications on the two sides. Treat asymmetric or frozen
green as unconfirmed. If the process
exits before the next writes, the port disconnects, the sensor interface stops
or startup never reaches the manager, the old color or effect can remain.
There is no independent board timeout in this software path. A command or
acknowledgement cannot prove that the lamps actually changed. A stuck display
requires independent inspection. A board-side watchdog would be needed to
guarantee a local fallback after loss of the writer.

### What qualifies as ready

Configure `required_hardware`, `required_controllers` and `bringup_timeout_ms`
(default 30000, measured from manager activation) in the model's
`*_ai_hardware_controller.yaml` under `ffw_robot_manager.ros__parameters`.
A missing or incomplete profile blocks a ready indication. Follow the component
names in the expanded URDF and include all final controllers. The temporary
steering initialization controller does not qualify as the drive controller.

| Managed profiles | Required hardware | Required controllers |
| --- | --- | --- |
| W1, BG2 rev4 | Follower and head sensor | Joint state broadcaster, robot manager, both arms, head and lift (6) |
| W2, SG2 | Follower, base and sensor | The same six and swerve drive (7) |
| SH5 | Follower, base and sensor | The same seven plus both hand and both effort controllers and both pressure broadcasters (13) |

Standard and smooth variants use the same criteria where both exist. Other
revisions, leaders, the standalone mobile base and BH5 do not own this head
display. GenericSystem and simulation cannot supply physical RX evidence.

1. DHI 2 starts the manager early in the controller spawner. A new activation
   discards previous observations. Jazzy `/controller_manager/activity` is
   event driven. Every required lifecycle ID and label must be active. The
   manager's periodic `/diagnostics` entries for Controllers Activity and
   Hardware Components Activity must also list each required name as active
   within 2.5 s. Reports from a leader with different component names cannot
   grant, refresh or clear the follower status. Aggregate timing severity is
   separate from the lifecycle state.
2. Each configured DHI 2 bus must have matching identity and port, RUNNING
   phase, verified reads, successful read and write results, advancing group
   replies and two reports in the same producer session. Device reports must
   match the publication and have valid fresh samples where states are read.
   Bus and device evidence expires in 500 ms including ROS delivery time.
   Increasing `write_failures` blocks readiness until fresh reports span one
   second without another failure. This covers two GPIO retry intervals.
   A new producer needs fresh replies and controller evidence. An unchanged
   active lifecycle never extends the lifetime of RX data.
3. A command-only LED or parent RCU can report NOT_CHECKED. This exception
   applies only to entries with no state handles. A device without an error
   register still needs fresh data. Mobile profiles use the sensor group RX.
   W1 and BG2 rev4 request ID 91 `Millis` on the otherwise write-only bus.
   Check firmware support before field use. SH5 reports direct motors on the
   shared arm bus. Hand controller state is checked separately. None of these
   checks proves the health of every device behind a controller.
4. The arm watchdog and advancing Realtime Tick checks remain mandatory.
   A live and unambiguous `/control/status` publisher must have selected an
   accepted source with state HOLDING or ACTIVE. This topic is event driven.
   A volatile subscription stays open while the controller is inactive.
   A controller-only restart can reuse a selection seen in this configuration
   after confirming the publisher again. Older retained messages are ignored.
   Publisher discovery is checked outside the control loop every 250 ms.
   Endpoint discovery cannot detect every hung process.

Use `ros2 topic echo --once /controller_manager/activity --qos-durability transient_local`,
`ros2 topic echo /diagnostics` and the manager's `Bringup LED` transitions for
troubleshooting. The LED controller uses subscriptions on the existing executor,
without a DXL service, a separate port or a spin in the controller update.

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

### W2 diagnostics and automatic tool selection

Install the shared cyclo_diagnostics package from the same Cyclo Status
revision as the observer and source its overlay. Both w2_follower_ai and
w2_hx5_follower_ai accept cyclo_status:=true (default false). Use the existing
guarded DHI 2 hardware environment for the chosen model. W2 gripper startup
requires AI_WORKER_DHI2=true and AI_WORKER_DHI2_W2=true. Mock and simulated
hardware cannot publish through this option.

The launch checks both wrist attachments, the DHI resources and diagnostics
settings in the expanded robot description before hardware startup. It starts
the shared state broadcaster only after the main controller spawner succeeds.
The Web service remains external. Keep Status in the same domain and namespace
as robot_description and diagnostics, using either bundled W2 observer preset.
No per-swap Status YAML edit is required. The running URDF describes the
configured tools and cannot verify the physical installation.

Use w2_follower_ai for two HX2 D1 grippers and w2_hx5_follower_ai for two
HX5 D20 Rev3 hands. Mixed hardware needs a corresponding control layout and
publisher profile before bringup. The FFW15 preflight still requires two HX5
hands. Run the setup-only tests in a sourced Jazzy workspace with
python3 -m pytest ffw_bringup/test/test_w2_status.py.
