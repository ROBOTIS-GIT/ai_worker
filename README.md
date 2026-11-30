# ROBOTIS AI Worker ROS 2 Packages

This repository contains the official ROS 2 packages for the ROBOTIS AI Worker platform. These packages provide the necessary interfaces and tools to control the robot, integrate with its sensors, and develop physical AI applications, including those utilizing frameworks like LeRobot. For detailed usage instructions, please refer to the documentation below.
  - [Documentation for AI Worker](https://ai.robotis.com/)

To learn more about the Physical AI Tools, visit:
  - [Physical AI Tools](https://github.com/ROBOTIS-GIT/physical_ai_tools)

To explore our open-source platforms in a simulation environment, visit:
  - [Simulation Models](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie)

For usage instructions and demonstrations of the AI Worker, check out:
  - [Tutorial Videos](https://www.youtube.com/@ROBOTISOpenSourceTeam)

To access datasets and pre-trained models for our open-source platforms, see:
  - [AI Models & Datasets](https://huggingface.co/ROBOTIS)

To use the Docker image for running ROS packages and Physical AI tools with the AI Worker, visit:
  - [Docker Images](https://hub.docker.com/r/robotis/ros/tags)

## A2 leader foot switch

To use the PCsensor three-pedal switch with the A2 leader, run

```sh
ros2 launch ffw_bringup ffw_a2_leader_ai.launch.py pedal:=true
```

Without the flag, the leader uses the selected `style` as usual. With the flag, the leader uses per-arm INIT triggers and the following button mapping. Arm and drive requests require the `teleop` source. Recording events use the existing Cyclo recording session.

| Operator input | Action |
| --- | --- |
| Left or right pedal, press | Request READY (preset 1) for that arm through `/set_preset` |
| Center pedal held | Enable stick input in the selected mode with a 0.6 deadzone |
| Center pedal released | Suppress stick axes (effective deadzone 1.0) |
| Single button, short, center pedal released | Toggle teleoperation for that arm through `/control/teleoperation` |
| Right button, short, center pedal held | Send `right` to `/leader/joystick_controller/tact_trigger` to start or save a recording |
| Left button, short, center pedal held | Send `left` to the same topic to cancel the active recording |
| Both buttons together, short, center pedal released | Toggle each arm's teleoperation state |
| Both buttons together, short, center pedal held | Switch between drive/lift (initial mode) and manual head/lift control |
| Both buttons held together for 0.5 seconds | Switch between `teleop` and `model_action` once through `/toggle_source`, with the center pedal held or released |
| One button alone held for 2 seconds | Send its `left_long_time` or `right_long_time` event once |

Keep the center pedal in the same position throughout a button gesture. The controller suppresses stick axes and pedal-mode button actions when the pedal heartbeat expires after 250 ms. For a different Linux input device path, pass `pedal_device:=/dev/input/...` at launch. The switch must emit A, B and C for the left, center and right pedals.
