^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ffw_joint_trajectory_command_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.3 (2026-12-28)
------------------
* None

2.5.2 (2026-12-18)
------------------
* None

2.5.1 (2026-12-16)
------------------
* None

2.5.0 (2026-12-15)
------------------
* Request a stop before returning to external control in default mode
* Separate per-arm INIT trigger timing and queue consecutive control requests
* Check follower feedback freshness after reading the latest state
* Contributors: Yeonguk Kim

2.4.0 (2026-12-11)
------------------
* None

2.3.8 (2026-12-08)
------------------
* None

2.3.7 (2026-12-07)
------------------
* Restored the previous per-arm INIT, preset and teleoperation request handling
* Contributors: Taehyeong Kim

2.3.6 (2026-12-01)
------------------
* None

2.3.5 (2026-11-30)
------------------
* Added an optional initial_pose_trigger_duration for independent per-arm INIT timing
* Forwarded per-arm pause, resume, preset, and INIT requests during active pose transitions
* Published arm selection, preset IDs, and transition IDs together under the teleoperation lock
* Contributors: Taehyeong Kim

2.3.4 (2026-11-16)
------------------
* None

2.3.3 (2026-11-11)
------------------
* Return to external control when triggers stop default-style teleoperation
* Send heartbeats while the leader controller is running
* Publish gripper actions in both joint and EEF modes
* Allow initial poses to finish after a default-style start request is accepted
* Cancel pending starts if the source change is interrupted
* Contributors: Yeonguk Kim

2.3.2 (2026-11-02)
------------------
* None

2.3.1 (2026-10-26)
------------------
* Added default-style bilateral trigger control with bounded Cyclo source handoff
* Added a dedicated LG2 plugin inheriting the common leader broadcaster
* Preserved advanced-style per-arm initial-pose trigger controls
* Contributors: Yeonguk Kim

2.3.0 (2026-10-19)
------------------
* Added separate A1 and A2 plugins while preserving the legacy trajectory broadcaster
* Added Cyclo source switching, per-arm teleoperation, presets, and initial-pose requests
* Added leader-side absolute EEF reference generation from relative motion using configurable calculation models
* Improved follower-state snapshots, feedback recovery, and slow-start duration calculation
* Added direction-dependent joint scaling exclusively to the A1 plugin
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
* None

2.2.3 (2026-08-12)
------------------
* None

2.2.2 (2026-08-10)
------------------
* None

2.2.1 (2026-08-03)
------------------
* None

2.2.0 (2026-07-22)
------------------
* None

2.1.0 (2026-07-14)
------------------
* None

2.0.2 (2026-07-09)
------------------
* None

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
* None

1.2.2 (2026-04-27)
------------------
* None

1.2.1 (2026-04-09)
------------------
* None

1.2.0 (2026-04-01)
------------------
* None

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
* None

1.1.15 (2025-12-09)
-------------------
* Updated for new realtime_tools::RealtimePublisher API
* Contributors: Woojin Wie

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
* Added start/pause feature
* Support multiple joint_trajectory publishers in one node
* Contributors: Wonho Yun

1.1.9 (2025-07-18)
------------------
* None

1.1.8 (2025-07-14)
------------------
* None

1.1.7 (2025-07-11)
------------------
* Added slow start feature
* Contributors: Woojin Wie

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
* None

1.1.2 (2025-06-26)
------------------
* None

1.1.1 (2025-06-26)
------------------
* None

1.1.0 (2025-06-16)
------------------
* None

1.0.9 (2025-06-09)
------------------
* None

1.0.8 (2025-06-02)
------------------
* None

1.0.7 (2025-05-30)
------------------
* None

1.0.6 (2025-05-28)
------------------
* None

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
