^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mecanumrover3_bringup
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Use matching firmware PoseStamped/TwistStamped samples for odometry and TF, including linear.y.
  The rover_odo topic is no longer used.
* Support Mecanumrover Ver.3.0 (mecanum3) and G120A (g120a) in the launch files.
* Add a launch argument to override the TG30 serial port.
* Set the minimum range of the TG30 to 0.05 m, as in the published Humble version.
* Convert mouse_teleop TwistStamped commands to the Twist messages used by the firmware.
* Stop sideways motion as well when gamepad input is lost.
* Use the forward speed for sideways motion with the gamepad instead of the rotation value.
* Limit the combined forward speed of both gamepad sticks, and ignore unsupported gamepads.
* Contributors: Matsuyama

1.0.0 (2023-07-03)
------------------
* Initial commit
* Contributors: jie-2204
