^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package novatel_gps_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.1.1 (2026-12-27)
------------------
* Remove Kilted from CI and the README (`#166 <https://github.com/swri-robotics/novatel_gps_driver/issues/166>`_)
* Contributors: David Anthony

5.1.0 (2026-10-30)
------------------
* Fixing INS decoding
* Add RAWIMUX/RAWIMUSX support and stop repeating IMU type and unknown-log messages (`#149 <https://github.com/swri-robotics/novatel_gps_driver/issues/149>`_)
* Decode INS extended solution status with the INS bit table in INSPVAX… (`#147 <https://github.com/swri-robotics/novatel_gps_driver/issues/147>`_)
  * Decode INS extended solution status with the INS bit table in INSPVAX, INSSTDEV, and INSUPDATESTATUS
  * Adding new messages so new behavior does not break old logs
* Add wheel sensor support via DMICONFIG, RAWDMI, and INSUPDATESTATUS (`#146 <https://github.com/swri-robotics/novatel_gps_driver/issues/146>`_)
* Unifying rolling and other development branches (`#137 <https://github.com/swri-robotics/novatel_gps_driver/issues/137>`_)
* Contributors: David Anthony

5.0.0 (2026-08-23)
------------------
* rolling compatibility updates (`#131 <https://github.com/swri-robotics/novatel_gps_driver/issues/131>`_)
  * rolling compatibility updates
  * Updating for API changes to ament_index_cpp
* Contributors: David Anthony

4.3.1 (2026-08-23)
------------------

4.3.0 (2026-06-03)
------------------

4.2.1 (2025-04-24)
------------------
* Added support for `CORRIMUS` and `INSPVAS`, also replaying PCAP in loop. (`#125 <https://github.com/swri-robotics/novatel_gps_driver/issues/125>`_)
  * corrimus and inspvas added
  * loop replay for pcap
  ---------
  Co-authored-by: Abhishek_khoyani <abhishek.khoyani@hexagon.com>
  Co-authored-by: David Anthony <djanthony@gmail.com>
* Contributors: Abhishek Khoyani

4.2.0 (2024-11-08)
------------------
* Add dual antenna diagnostics (`#124 <https://github.com/swri-robotics/novatel_gps_driver/issues/124>`_)
* Contributors: bgfxc4

4.1.3 (2024-10-11)
------------------

4.1.2 (2024-03-18)
------------------

4.1.1 (2022-10-21)
------------------

4.1.0 (2020-10-06)
------------------
* Refactor GPSFix generation (ROS2) (`#73 <https://github.com/swri-robotics/novatel_gps_driver/issues/73>`_)
* Contributors: P. J. Reed

4.0.3 (2020-03-06)
------------------

4.0.2 (2019-11-18)
------------------

4.0.1 (2019-11-15)
------------------

4.0.0 (2019-11-13)
------------------
* ROS2 Dashing support (`#61 <https://github.com/pjreed/novatel_gps_driver/issues/61>`_)
* Contributors: P. J. Reed

3.9.0 (2019-09-04)
------------------
* Use GPGGA quality to set GPSFix status (`#55 <https://github.com/swri-robotics/novatel_gps_driver/issues/55>`_)
* Add GPHDT message (`#51 <https://github.com/swri-robotics/novatel_gps_driver/issues/51>`_)
* Add DUALANTENNAHEADING msg (`#46 <https://github.com/swri-robotics/novatel_gps_driver/issues/46>`_)
* Add HEADER2 msg (`#43 <https://github.com/swri-robotics/novatel_gps_driver/issues/43>`_)
* Add BESTXYZ msg (`#42 <https://github.com/swri-robotics/novatel_gps_driver/issues/42>`_)
* Contributors: Marcel Zeilinger, Michael McConnell, P. J. Reed

3.8.0 (2019-06-04)
------------------
* Add clocksteering parsing (`#40 <https://github.com/swri-robotics/novatel_gps_driver/issues/40>`_)
* Contributors: Matthew

3.7.0 (2019-03-22)
------------------

3.6.0 (2018-10-09)
------------------
* Add NovatelUtmPosition message
* Add Inspvax message (#27)
* Contributors: Ellon Paiva Mendes, Sagnik Basu

3.5.0 (2018-07-17)
------------------
* Update documentation
* Contributors: P. J. Reed

3.4.0 (2017-10-06)
------------------
* Add service to novatel_gps_nodelet that issues a FRESET command on the indicated target, or STANDARD if none is provided
* Contributors: Matthew Bries, P. J. Reed

3.3.0 (2017-08-31)
------------------
* Publish sensor_msgs/Imu messages
* Code cleanup
* Contributors: Edward Venator, P. J. Reed

3.2.0 (2017-07-21)
------------------
* Publish IMU data from NovAtel SPAN devices
* Contributors: P. J. Reed

3.1.0 (2017-06-27)
------------------

3.0.1 (2017-05-08)
------------------

3.0.0 (2017-04-03)
------------------
* Rename novatel_msgs to novatel_gps_msgs
* Contributors: P. J. Reed

2.9.0 (2017-01-11)
------------------

2.8.0 (2017-01-05)
------------------

2.7.2 (2016-11-28)
------------------

2.7.0 (2015-09-24 15:37:00 -0500)
---------------------------------
