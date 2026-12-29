^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ffw_bringup
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.3 (2026-12-28)
------------------
* Support mixed HX5-D20 Rev.2 and Rev.3 hands on SH5 and BH5
* Contributors: Hyunwoo Nam

2.5.2 (2026-12-18)
------------------
* Start ``ffw_robot_manager`` with the W1 and BG2 rev4 follower controllers for head LED feedback
* Contributors: Hyungyu Kim

2.5.1 (2026-12-16)
------------------
* None

2.5.0 (2026-12-15)
------------------
* Add an A2 Data Factory launch with three-pedal input and leader heartbeat forwarding
* Add an optional Data Factory camera profile while keeping the default camera settings
* Configure MoveJ INIT for six followers and adjust SH5 and BH5 READY poses and hand startup tolerances
* Load Gazebo hand resources from the installed hand description package
* Contributors: Yeonguk Kim

2.4.0 (2026-12-11)
------------------
* None

2.3.8 (2026-12-08)
------------------
* Added automatic hand revision detection before hardware startup, with manual selection through the hand launch argument
* Contributors: Hyunwoo Nam

2.3.7 (2026-12-07)
------------------
* Restored the previous A2 launch and trigger settings, camera defaults and SG2 initial pose
* Removed the foot switch node
* Contributors: Taehyeong Kim

2.3.6 (2026-12-01)
------------------
* None

2.3.5 (2026-11-30)
------------------
* Added pedal and pedal_device arguments to A2 bringup and a PCsensor foot switch reader for per-arm READY requests
* Set wrist RealSense streams to 640x480 at 15 FPS and the ZED Mini to HD720 at 15 FPS with depth disabled by default
* Made A2 per-arm INIT triggers immediate while retaining the two-second bilateral hold for source switching
* Configured a two-second SG2 joint-mode INIT target
* Contributors: Taehyeong Kim

2.3.4 (2026-11-16)
------------------
* Renamed F1 and F2 launch files and configurations to W1 and W2
* Updated packing, mobile-base, and Cyclo model paths to use the new names
* Contributors: Yeonguk Kim

2.3.3 (2026-11-11)
------------------
* Add a leader heartbeat timeout setting for Cyclo-enabled followers
* Clarify default-style start and stop instructions
* Contributors: Yeonguk Kim

2.3.2 (2026-11-02)
------------------
* None

2.3.1 (2026-10-26)
------------------
* Added selectable control styles and Cyclo-based LG2 leader bringup
* Selected A1 as the default leader in F1 and F2 combined bringups
* Added F2 mobile-base configuration selection and updated swerve wheel offsets
* Selected dedicated BG2 collision-policy files
* Contributors: Yeonguk Kim

2.3.0 (2026-10-19)
------------------
* Added A1 and A2 leader bringup with separate hardware and reference-model settings
* Integrated Cyclo control into SG2, BG2, F1, F2, SH5, and BH5 hardware and Gazebo bringups
* Added follower-specific control modes, arm presets, and initial/exit pose sequences
* Preserved existing follower command topics and sequenced Cyclo startup after controller initialization
* Contributors: Yeonguk Kim

2.2.9 (2026-10-19)
------------------
* None

2.2.8 (2026-09-18)
------------------
* None

2.2.7 (2026-09-14)
------------------
* None

2.2.6 (2026-09-04)
------------------
* None

2.2.5 (2026-08-19)
------------------
* None

2.2.4 (2026-08-12)
------------------
* Standardized F1 and F2 AI launch names and service aliases
* Added F2 pack positions and F1/F2 support to the shared pack pose launcher
* Contributors: Yeonguk Kim

2.2.3 (2026-08-12)
------------------
* None

2.2.2 (2026-08-10)
------------------
* Updated the head camera target frame name
* Disabled ZED wrapper URDF publication by default
* Contributors: Yeonguk Kim

2.2.1 (2026-08-03)
------------------
* None

2.2.0 (2026-07-22)
------------------
* Added tactile sensor topic broadcaster
* Contributors: Hyunwoo Nam

2.1.0 (2026-07-14)
------------------
* Added support for F1 and F2
* Added automatic camera role detection and multi-camera bringup support
* Contributors: Yeonguk Kim, Dongyun Kim

2.0.2 (2026-07-09)
------------------
* Added mobile base AI launch file
* Contributors: Howon Kim

2.0.1 (2026-06-30)
------------------
* Fixed zenohd alias command to run rmw_zenoh_cpp rmw_zenohd
* Contributors: kimtaehyeong99

2.0.0 (2026-06-17)
------------------
* Set rmw_zenoh_cpp as the default RMW in Docker images
* Contributors: Hyungyu Kim

1.3.2 (2026-06-02)
------------------
* Updated wheel radius parameters for SH5, SG2
* Contributors: Howon Kim

1.3.1 (2026-05-14)
------------------
* Added dual_laser_merger for SH5
* Added unified ffw_pack.launch file
* Removed bg2 pack launch file
* Add pack position yaml files in each robot type config folder
* Contributors: Howon Kim, Hyungyu Kim

1.3.0 (2026-05-04)
------------------
* Bumped package version to 1.3.0

1.2.2 (2026-04-27)
------------------
* None

1.2.1 (2026-04-09)
------------------
* None

1.2.0 (2026-04-01)
------------------
* Added support for SH5, BH5
* Contributors: Hyunwoo Nam

1.1.21 (2026-03-26)
-------------------
* None

1.1.20 (2026-03-12)
-------------------
* None

1.1.19 (2026-02-19)
-------------------
* None

1.1.18 (2026-02-09)
-------------------
* None

1.1.17 (2026-01-27)
-------------------
* None

1.1.16 (2026-01-20)
-------------------
* Added dual_laser_merger for SG2
* Configured ros_gz_bridge via YAML
* Updated Gazebo world and spawn parameters
* Contributors: Yongjun Kwon

1.1.15 (2025-12-09)
-------------------
* Added head eef tracker feature
* Added support for FFW SG2 lakibeam lidar
* Fixed deprecated fake_hardware to mock_hardware
* Contributors: Woojin Wie, Wonho Yun

1.1.14 (2025-10-14)
-------------------
* None

1.1.13 (2025-10-14)
-------------------
* None

1.1.12 (2025-09-17)
-------------------
* None

1.1.11 (2025-08-13)
-------------------
* None

1.1.10 (2025-07-22)
-------------------
* Merged two joint_trajectory_command_broadcaster into one
* Contributors: Wonho Yun

1.1.9 (2025-07-18)
------------------
* Added Swerve Steer initialization feature
* Fixed Gazebo simulation issue
* Contributors: Woojin Wie

1.1.8 (2025-07-14)
------------------
* None

1.1.7 (2025-07-11)
------------------
* None

1.1.6 (2025-07-07)
------------------
* None

1.1.5 (2025-06-30)
------------------
* None

1.1.4 (2025-06-27)
------------------
* None

1.1.3 (2025-06-26)
------------------
* Modified jog scale for ffw_lg2_leader
* Added dependencies to the package.xml file for image_transport_plugins
* Contributors: Woojin Wie

1.1.2 (2025-06-26)
------------------
* Added dependencies to the package.xml file
* Contributors: Woojin Wie

1.1.1 (2025-06-26)
------------------
* None

1.1.0 (2025-06-16)
------------------
* Support ffw_sg2_rev1 Model
* Contributors: Woojin Wie

1.0.9 (2025-06-09)
------------------
* Modified Gazebo launch file
* Contributors: Wonho Yun

1.0.8 (2025-06-02)
------------------
* None

1.0.7 (2025-05-30)
------------------
* None

1.0.6 (2025-05-28)
------------------
* Added RealSense and ZED launch files
* Contributors: Woojin Wie

1.0.5 (2025-05-09)
------------------
* None

1.0.4 (2025-05-08)
------------------
* None

1.0.3 (2025-04-28)
------------------
* None

1.0.2 (2025-04-16)
------------------
* Added support for ROBOTIS RH Gripper
* Added differentiation between slow and fast versions
* Updated codebase to comply with flake8 linting standards
* Contributors: Wonho Yun

1.0.1 (2025-04-07)
------------------
* Modified the profile velocity parameters for enhanced arm and hand teleoperation performance
* Modified the README file to reflect usage instructions for this package
* Removed unused files and redundant comments to streamline the codebase
* Contributors: Wonho Yun, Pyo

1.0.0 (2025-04-06)
------------------
* Added the initial version of the FFW ROS package
* Added arm and hand teleoperation support for FFW
* Added integrated controller compatibility for Inspire Robot Hand
* Contributors: Sungho Woo, Woojin Wie, Wonho Yun, Pyo

0.1.0 (2025-03-27)
------------------
* Added bringup scripts for system initialization
* Added robot description files for visualization and planning
* Added base controller functionalities
* Added MoveIt for motion planning support
* Contributors: Sungho Woo, Woojin Wie
