# swerve-template
Team 2635's swerve drive template includes field-oriented teleop, PathPlanner autos, and a MonsterVision AprilTag approach.

## Driving and autonomous

- Plug the left joystick into port 0 and the right joystick into port 1. Use the right joystick to translate and twist to turn. The right POV nudges the robot and the left POV trims heading. Right joystick button 9 resets heading and odometry.
- In teleop, hold right joystick button 7 to approach a visible AprilTag in range. Joystick driving resumes when you release the button, the approach ends, or the tag is lost.
- Open the repo in PathPlanner to edit the settings, paths, and autos in `src/main/deploy/pathplanner`. Select the routine from **Auto Chooser** in SmartDashboard before enabling autonomous.
- Both the teleop assist and the **AprilTag Approach** auto use MonsterVision's nearest fresh AprilTag and aim to stop 0.8 m away. The auto skips movement if no fresh tag is in range. The `/MonsterVision/ObjectTracker-shripFront` entry carries a JSON array with fields such as `{"objectLabel":"tag36h11: 7","x":0.0,"y":-8.0,"z":60.0}`. The coordinates are in inches, with X right, Y down, and Z along the camera's forward axis. The robot uses the 26.5° camera tilt to calculate horizontal distance.
- Add **Vision Approach** as a sequential named step in a PathPlanner auto to approach a tag after a planned path. The step needs control of the drivetrain between paths.

Update the motor IDs, encoder offsets, and camera settings in `Constants.java` for a new robot. Match the module geometry and drivetrain parameters in PathPlanner's robot settings. Verify the module order and camera coordinates on hardware before running an auto.
