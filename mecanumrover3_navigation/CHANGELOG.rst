^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mecanumrover3_navigation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Provide Jazzy Nav2 presets for Mecanumrover Ver.3.0 and G120A, including sideways motion.
* Set the footprints from the product drawings and use them in the global costmap as well.
* Match the other Nav2 tuning values to the published Humble version.
* Subscribe to /scan in the costmaps, and check the whole footprint against obstacles in DWB.
* Show the odometry in the navigation and SLAM RViz configurations.
* Route navigation and behavior velocity commands through velocity_smoother to rover_twist.
* Use SLAM Toolbox for asynchronous and synchronous mapping. Remove the gmapping launch file.
* Contributors: Matsuyama

1.1.0 (2025-09-24)
------------------
* Initial commit
* Contributors: Yoshida, jie-2204, Matsuyama
