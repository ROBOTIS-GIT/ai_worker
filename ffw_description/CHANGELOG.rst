^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ffw_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.3 (2026-12-28)
------------------
* Support mixed HX5-D20 Rev.2 and Rev.3 hands on SH5 and BH5
* Align model-specific Gazebo macros and fix their calls, link/joint references, and prefixes
* Contributors: Hyunwoo Nam

2.5.2 (2026-12-18)
------------------
* Add the head LED controller (DYNAMIXEL ID 91 on ``/dev/ttyUSB1``) to the W1 and BG2 rev4 robot descriptions
* Move the W1 and BG2 rev4 DYNAMIXEL state topic in smooth mode from ``/dynamixel_hardware_interface/dxl_state`` to ``/ffw_follower/dxl_state``
* Contributors: Hyungyu Kim

2.5.1 (2026-12-16)
------------------
* None

2.5.0 (2026-12-15)
------------------
* Refine follower collision meshes and Gazebo contact geometry
* Add Gazebo mimic joint interfaces for two-finger grippers
* Update W1 and W2 neck pitch limits in the robot and motor descriptions
* Contributors: Yeonguk Kim

2.4.0 (2026-12-11)
------------------
* None

2.3.8 (2026-12-08)
------------------
* Added HX5-D20 rev3 hand support for BH5 and SH5 bringup, robot descriptions, and Gazebo simulation
* Contributors: Hyunwoo Nam

2.3.7 (2026-12-07)
------------------
* Restored the SG2 torso and lift collision geometry used before PR #151
* Contributors: Taehyeong Kim

2.3.6 (2026-12-01)
------------------
* None

2.3.5 (2026-11-30)
------------------
* Replaced SG2 torso and lift collision geometry with boxes for the shoulders, torso, mast, and bracket in the Xacro and URDF models
* Contributors: Taehyeong Kim

2.3.4 (2026-11-16)
------------------
* Renamed F1 and F2 descriptions, simulation models, and viewers to W1 and W2
* Renamed shared F-series mesh and body paths to W-series paths
* Contributors: Yeonguk Kim

2.3.3 (2026-11-11)
------------------
* None

2.3.2 (2026-11-02)
------------------
* None

2.3.1 (2026-10-26)
------------------
* Updated F1 and F2 meshes, joint mounting transforms, and upper-body inertial properties
* Added the F1 lift structure and aligned F2 sensor and wheel mounting positions
* Added F1 and F2 MuJoCo models and scenes
* Contributors: Yeonguk Kim

2.3.0 (2026-10-19)
------------------
* Added URDF and ros2_control descriptions for A1 and A2 leaders
* Added A2 meshes, RViz configuration, and a visualization launch file
* Aligned F2 drive profile acceleration with other follower models
* Contributors: Yeonguk Kim

2.2.9 (2026-10-19)
------------------
* None

2.2.8 (2026-09-18)
------------------
* Added and installed BG2, SG2, and SH5 MuJoCo models and scenes.
* Tuned simulation actuators and SG2/SH5 swerve dynamics, including tire collision geometry and steering response.
* Aligned local HX5-D20 URDFs and SH5 hand descriptions with rev2 joint definitions and palm geometry.
* Added split palm collision meshes to preserve finger clearance.
* Contributors: Kiwoong Park

2.2.7 (2026-09-14)
------------------
* None

2.2.6 (2026-09-04)
------------------
* Updated BH5 and SH5 urdf xacro
* Contributors: Hyunwoo Nam

2.2.5 (2026-08-19)
------------------
* Corrected left and right joint7 position limits in URDF and ros2_control configurations for SG2, SH5, BG2, BH5, F1, and F2
* Contributors: Yeonguk Kim

2.2.4 (2026-08-12)
------------------
* None

2.2.3 (2026-08-12)
------------------
* Fixed SH5 ros2_control xacro file
* Contributors: Hyunwoo Nam

2.2.2 (2026-08-10)
------------------
* Updated head and wrist camera TF frame names
* Contributors: Yeonguk Kim

2.2.1 (2026-08-03)
------------------
* None

2.2.0 (2026-07-22)
------------------
* Updated SH5 ros2_control and urdf xacro
* Contributors: Hyunwoo Nam

2.1.0 (2026-07-14)
------------------
* Added support for F1 and F2
* Contributors: Yeonguk Kim

2.0.2 (2026-07-09)
------------------
* Added mobile base URDF xacro
* Added mobile base ros2_control xacro for steer joints and Dynamixel hardware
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
* None

1.3.1 (2026-05-14)
------------------
* None

1.3.0 (2026-05-04)
------------------
* Extended neck downward angle by 10 degrees
* Contributors: Sungho Woo

1.2.2 (2026-04-27)
------------------
* None

1.2.1 (2026-04-09)
------------------
* Fixed palm joint name for HX5
* Contributors: Hyunwoo Nam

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
* Added Lidar support (URDF & Gazebo config)
* Corrected inertial parameters for stability
* Optimized wheel collision geometry
* Contributors: Yongjun Kwon

1.1.15 (2025-12-09)
-------------------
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
* Updated URDF for ZED camera
* Applied Dynamic Brake for Dynamixel Y
* Contributors: Woojin Wie

1.1.10 (2025-07-22)
-------------------
* Added URDF for ZED camera
* Contributors: Woojin Wie

1.1.9 (2025-07-18)
------------------
* Fixed file path for rviz config file
* Added error code reading feature for Dynamixel
* Contributors: Woojin Wie

1.1.8 (2025-07-14)
------------------
* None

1.1.7 (2025-07-11)
------------------
* None

1.1.6 (2025-07-07)
------------------
* Updated ros2_control xacro file for ffw_bg2_rev4_follower
* Contributors: Woojin Wie

1.1.5 (2025-06-30)
------------------
* Updated ros2_control xacro file for ffw_bg2_rev2_follower
* Contributors: Woojin Wie

1.1.4 (2025-06-27)
------------------
* None

1.1.3 (2025-06-26)
------------------
* None

1.1.2 (2025-06-26)
------------------
* Added dependencies to the package.xml file
* Contributors: Woojin Wie

1.1.1 (2025-06-26)
------------------
* Added Current Limit parameter to the ros2_control xacro file for ffw_sg2_rev1
* Contributors: Woojin Wie

1.1.0 (2025-06-16)
------------------
* Support ffw_sg2_rev1 Model
* Contributors: Woojin Wie

1.0.9 (2025-06-09)
------------------
* Updated urdf files for ffw_bg2_rev4
* Contributors: Woojin Wie

1.0.8 (2025-06-02)
------------------
* Updated Model files for ffw_bg2_rev4
* Contributors: Woojin Wie

1.0.7 (2025-05-30)
------------------
* Updated Model files for ffw_bg2_rev4
* Contributors: Woojin Wie

1.0.6 (2025-05-28)
------------------
* Updated Camera URDF
* Adjusted joint names
* Contributors: Woojin Wie

1.0.5 (2025-05-09)
------------------
* Updated Camera URDF
* Contributors: Woojin Wie

1.0.4 (2025-05-08)
------------------
* Updated ros2 control xacro file to support async
* Contributors: Woojin Wie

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
