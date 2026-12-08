# AprilTag 1 ball pickup

The Autonomous chooser defaults to Do nothing. Select AprilTag 1 ball pickup after calibration. The routine finds tag 1, parks with the front bumper four feet from the tag plane on the tag centerline, faces the tag, then opens the claw and moves the arm to 0.528. It advances one foot, closes the claw, and lifts to 0.313. After acquiring the tag it uses wheel odometry, including when the tag is out of view. The arm maintains the carry position while autonomous remains active.

## Robot calibration

Set Vision/Camera Name to the name in the PhotonVision UI. Calibrate the camera at its operating resolution and use an AprilTag pipeline with single-tag 3D pose enabled. Mount tag 1 on the pole facing the starting area.

Set the following robot Preferences under Pole Pickup/. Missing or invalid calibration prevents motion.

| Preference | Measurement |
| --- | --- |
| Left Meters Per Rotation, Right Meters Per Rotation | Signed wheel travel in meters per front motor encoder rotation. Roll the robot straight forward a measured distance and divide that distance by each side's signed change in encoder rotations. Forward travel must produce positive meters on both sides. |
| Track Width M | Distance between left and right wheel centerlines in meters. Check the measured heading change against a known turn and tune the effective width if needed. |
| Axle to Front Bumper M | Forward distance in meters from the robot's drive center to the front bumper. |
| Camera Forward M, Camera Left M, Camera Up M | Lens location relative to the drive center projected onto the floor. Forward, left, and up are positive. |
| Camera Roll Deg, Camera Pitch Deg, Camera Yaw Deg | Camera rotation about the forward, left, and up axes in degrees using the right-hand rule. |
| Turn Sign | +1 if positive arcade turn rotates the robot left, or -1 if it rotates right. |
| Arm Minimum, Arm Maximum | Verified safe raw absolute encoder limits, with room past both setpoints. |
| Arm Sign | +1 if positive arm control increases the raw absolute encoder reading, or -1 if it decreases it. |

Check the motor and encoder directions, tag alignment, measured travel, arm motion, and claw timing on the robot before running the full pickup. Start with room to turn and keep the path clear. Check Pole Pickup/Status for the current stage or the cause of an abort. A failed stage ends the sequence and stops drive and arm output.
