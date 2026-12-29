^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ffw_robot_manager
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.3 (2026-12-28)
------------------
* None

2.5.2 (2026-12-18)
------------------
* Register W1 and BG2 rev4 as fixed-base robots with battery monitoring disabled
* Contributors: Hyungyu Kim

2.5.1 (2026-12-16)
------------------
* None

2.5.0 (2026-12-15)
------------------
* Confirm head LED updates, retry failed writes and request steady cyan on shutdown
* Contributors: Yeonguk Kim

2.4.0 (2026-12-11)
------------------
* Show startup, source changes, and external control on the head LEDs
* During teleoperation, use white for head control and yellow for base control. Keep the LED on each active arm’s side steady and pulse the other LEDs
* Blink both LEDs red for control errors, hardware errors, and DYNAMIXEL watchdog timeouts
* Contributors: DonggeonKim1012

2.3.8 (2026-12-08)
------------------
* None

2.3.7 (2026-12-07)
------------------
* None

2.3.6 (2026-12-01)
------------------
* None

2.3.5 (2026-11-30)
------------------
* None

2.3.4 (2026-11-16)
------------------
* Renamed the F2 robot type to W2 while preserving its battery configuration
* Contributors: Yeonguk Kim

2.3.3 (2026-11-11)
------------------
* None

2.3.2 (2026-11-02)
------------------
* None

2.3.1 (2026-10-26)
------------------
* None

2.3.0 (2026-10-19)
------------------
* None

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
* Added support for F1 and F2
* Contributors: Yeonguk Kim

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
* None

1.1.14 (2025-10-14)
-------------------
* Corrected the battery monitoring feature when exceeding the maximum voltage
* Contributors: Woojin Wie

1.1.13 (2025-10-14)
-------------------
* Added support for battery monitoring for ffw_sg2_rev1
* Contributors: Woojin Wie

1.1.12 (2025-09-17)
-------------------
* None

1.1.11 (2025-08-13)
-------------------
* None

1.1.10 (2025-07-22)
-------------------
* None

1.1.9 (2025-07-18)
------------------
* Added robot manager ros2 controller
* Contributors: Woojin Wie
