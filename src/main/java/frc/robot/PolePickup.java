package frc.robot;

import Subsystems.Arm;
import Subsystems.Claw;
import Subsystems.TankDrive;
import Subsystems.Vision;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

final class PolePickup extends Command {
  private static final String PREFIX = "Pole Pickup/";
  private static final int TAG_ID = 1;
  private static final double PARK_DISTANCE = Units.feetToMeters(4);
  private static final double PICKUP_TRAVEL = Units.feetToMeters(1);
  private static final double DRIVE_TOLERANCE = 0.05;
  private static final double HEADING_TOLERANCE = Units.degreesToRadians(4);
  private static final double ARM_TOLERANCE = 0.012;
  private static final double NO_VALUE = Double.NaN;

  private enum Stage { FIND, PARK, FACE, OPEN, LOWER, APPROACH, CLOSE, LIFT, HOLD, FAILED }

  private final TankDrive drive;
  private final Arm arm;
  private final Claw claw;
  private final Vision vision;
  private final Timer stageTime = new Timer();
  private final TimeInterpolatableBuffer<Pose2d> poseHistory =
      TimeInterpolatableBuffer.createBuffer(1.0);

  private Stage stage;
  private Pose2d pose;
  private Pose2d tagPose;
  private Transform3d robotToCamera;
  private double leftFactor;
  private double rightFactor;
  private double trackWidth;
  private double bumperOffset;
  private double turnSign;
  private double armMin;
  private double armMax;
  private double armSign;
  private double previousLeft;
  private double previousRight;
  private double settledSince;
  private Translation2d approachStart;
  private Rotation2d approachHeading;

  PolePickup(TankDrive drive, Arm arm, Claw claw, Vision vision) {
    this.drive = drive;
    this.arm = arm;
    this.claw = claw;
    this.vision = vision;
    addRequirements(drive, arm, claw);
    setName("AprilTag 1 ball pickup");

    for (String key : new String[] {
        "Left Meters Per Rotation", "Right Meters Per Rotation", "Track Width M",
        "Axle to Front Bumper M", "Turn Sign", "Arm Minimum", "Arm Maximum", "Arm Sign",
        "Camera Forward M", "Camera Left M", "Camera Up M",
        "Camera Roll Deg", "Camera Pitch Deg", "Camera Yaw Deg"
    }) {
      Preferences.initDouble(PREFIX + key, NO_VALUE);
    }
  }

  @Override
  public void initialize() {
    enter(Stage.FIND);
    pose = new Pose2d();
    poseHistory.clear();
    poseHistory.addSample(Timer.getFPGATimestamp(), pose);
    tagPose = null;
    leftFactor = setting("Left Meters Per Rotation");
    rightFactor = setting("Right Meters Per Rotation");
    trackWidth = setting("Track Width M");
    bumperOffset = setting("Axle to Front Bumper M");
    turnSign = setting("Turn Sign");
    armMin = setting("Arm Minimum");
    armMax = setting("Arm Maximum");
    armSign = setting("Arm Sign");

    double x = setting("Camera Forward M");
    double y = setting("Camera Left M");
    double z = setting("Camera Up M");
    double roll = setting("Camera Roll Deg");
    double pitch = setting("Camera Pitch Deg");
    double yaw = setting("Camera Yaw Deg");
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)
        || !Double.isFinite(roll) || !Double.isFinite(pitch) || !Double.isFinite(yaw)
        || !Double.isFinite(leftFactor) || leftFactor == 0
        || !Double.isFinite(rightFactor) || rightFactor == 0
        || !Double.isFinite(trackWidth) || trackWidth <= 0
        || !Double.isFinite(bumperOffset) || bumperOffset <= 0
        || Math.abs(turnSign) != 1 || Math.abs(armSign) != 1
        || !Double.isFinite(armMin) || !Double.isFinite(armMax)
        || armMin > Arm.CARRY_POSITION - ARM_TOLERANCE
        || armMax < Arm.PICKUP_POSITION + ARM_TOLERANCE) {
      fail("Missing or invalid pickup calibration");
      return;
    }
    robotToCamera = new Transform3d(new Translation3d(x, y, z),
        new Rotation3d(Units.degreesToRadians(roll), Units.degreesToRadians(pitch),
            Units.degreesToRadians(yaw)));
    previousLeft = drive.getLeftMotorRotations() * leftFactor;
    previousRight = drive.getRightMotorRotations() * rightFactor;
    if (!Double.isFinite(previousLeft) || !Double.isFinite(previousRight)
        || !armInRange(arm.getAbsolutePosition())) {
      fail("Check arm position and drive encoders");
    }
  }

  @Override
  public void execute() {
    if (stage == Stage.FAILED) {
      return;
    }
    if (!updateOdometry()) {
      fail("Lost drivetrain encoder feedback");
      return;
    }
    double armPosition = arm.getAbsolutePosition();
    if (!armInRange(armPosition)) {
      fail("Arm encoder invalid or outside travel limits");
      return;
    }

    switch (stage) {
      case FIND -> findTag();
      case PARK -> park();
      case FACE -> {
        double error = headingTo(tagPose.getTranslation());
        if (settled(Math.abs(error) <= HEADING_TOLERANCE)) {
          stopDrive();
          claw.open();
          enter(Stage.OPEN);
        } else {
          steer(0, Math.abs(error) <= HEADING_TOLERANCE ? 0 : error);
          checkTimeout(2.0);
        }
      }
      case OPEN -> {
        if (stageTime.hasElapsed(0.6)) {
          enter(Stage.LOWER);
        }
      }
      case LOWER -> {
        if (settled(moveArm(Arm.PICKUP_POSITION, armPosition))) {
          approachStart = pose.getTranslation();
          approachHeading = pose.getRotation();
          enter(Stage.APPROACH);
        } else {
          checkTimeout(3.0);
        }
      }
      case APPROACH -> approach(armPosition);
      case CLOSE -> {
        moveArm(Arm.PICKUP_POSITION, armPosition);
        if (stageTime.hasElapsed(0.6)) {
          enter(Stage.LIFT);
        }
      }
      case LIFT -> {
        if (settled(moveArm(Arm.CARRY_POSITION, armPosition))) {
          enter(Stage.HOLD);
        } else {
          checkTimeout(3.0);
        }
      }
      case HOLD -> moveArm(Arm.CARRY_POSITION, armPosition);
      case FAILED -> { }
    }
  }

  private void findTag() {
    if (!vision.isConnected()) {
      stopDrive();
      checkTimeout(3.0);
      return;
    }
    var observation = vision.getTagObservation(TAG_ID);
    if (observation != null) {
      var observedPose = poseHistory.getSample(observation.timestampSeconds()).orElse(pose);
      var relativeTag = robotToCamera.plus(observation.cameraToTag());
      var offset = relativeTag.getTranslation().toTranslation2d();
      var normal = new Translation3d(1, 0, 0)
          .rotateBy(relativeTag.getRotation()).toTranslation2d();
      if (Double.isFinite(offset.getNorm()) && Double.isFinite(normal.getNorm())
          && normal.getNorm() > 0.5) {
        tagPose = new Pose2d(observedPose.getTranslation().plus(offset.rotateBy(observedPose.getRotation())),
            observedPose.getRotation().plus(normal.getAngle()));
        stopDrive();
        enter(Stage.PARK);
        return;
      }
    }
    steer(0, 0.35);
    checkTimeout(3.0);
  }

  private void park() {
    var goal = tagPose.getTranslation().plus(
        new Translation2d(PARK_DISTANCE + bumperOffset, tagPose.getRotation()));
    double distance = pose.getTranslation().getDistance(goal);
    if (distance <= DRIVE_TOLERANCE) {
      stopDrive();
      if (settled(true)) {
        enter(Stage.FACE);
      }
    } else {
      settled(false);
      double error = headingTo(goal);
      double direction = 1;
      if (Math.abs(error) > Math.PI / 2) {
        direction = -1;
        error = MathUtil.angleModulus(error + Math.PI);
      }
      double forward = Math.abs(error) < 0.5 ? direction * MathUtil.clamp(1.2 * distance, 0.14, 0.40) : 0;
      steer(forward, error);
    }
    checkTimeout(5.0);
  }

  private void approach(double armPosition) {
    if (!moveArm(Arm.PICKUP_POSITION, armPosition)) {
      stopDrive();
      checkTimeout(3.0);
      return;
    }
    var traveled = pose.getTranslation().minus(approachStart).rotateBy(approachHeading.unaryMinus());
    if (Math.abs(traveled.getY()) > 0.12) {
      fail("Pickup approach drifted sideways");
      return;
    }
    double remaining = PICKUP_TRAVEL - traveled.getX();
    if (remaining <= Units.inchesToMeters(1)) {
      stopDrive();
      if (settled(true)) {
        claw.close();
        enter(Stage.CLOSE);
      }
    } else {
      settled(false);
      double headingError = approachHeading.minus(pose.getRotation()).getRadians();
      steer(MathUtil.clamp(remaining * 1.4, 0.14, 0.26), headingError);
    }
    if (stage == Stage.APPROACH) {
      checkTimeout(3.0);
    }
  }

  private boolean updateOdometry() {
    double left = drive.getLeftMotorRotations() * leftFactor;
    double right = drive.getRightMotorRotations() * rightFactor;
    if (!Double.isFinite(left) || !Double.isFinite(right)) {
      return false;
    }
    double deltaLeft = left - previousLeft;
    double deltaRight = right - previousRight;
    pose = pose.exp(new Twist2d((deltaLeft + deltaRight) / 2, 0,
        (deltaRight - deltaLeft) / trackWidth));
    poseHistory.addSample(Timer.getFPGATimestamp(), pose);
    previousLeft = left;
    previousRight = right;
    return true;
  }

  private double headingTo(Translation2d goal) {
    return goal.minus(pose.getTranslation()).getAngle().minus(pose.getRotation()).getRadians();
  }

  private void steer(double forward, double headingError) {
    double turn = MathUtil.clamp(1.6 * headingError, -0.45, 0.45);
    drive.arcadeDrive(forward, turnSign * turn, false);
  }

  private boolean armInRange(double position) {
    return Double.isFinite(position) && position >= armMin && position <= armMax;
  }

  private boolean moveArm(double target, double position) {
    double error = target - position;
    if (Math.abs(error) <= ARM_TOLERANCE) {
      arm.raise(0);
      return true;
    }
    arm.raise(armSign * MathUtil.clamp(7 * error, -0.8, 0.8), true);
    return false;
  }

  private void stopDrive() {
    drive.drive(0, 0);
  }

  private boolean settled(boolean inTolerance) {
    double now = stageTime.get();
    if (!inTolerance || Double.isNaN(settledSince)) {
      settledSince = inTolerance ? now : NO_VALUE;
    }
    return inTolerance && now - settledSince >= 0.12;
  }

  private void checkTimeout(double seconds) {
    if (stageTime.hasElapsed(seconds)) {
      fail("Timed out during " + stage.name().toLowerCase());
    }
  }

  private void enter(Stage next) {
    stage = next;
    stageTime.restart();
    settledSince = NO_VALUE;
    SmartDashboard.putString("Pole Pickup/Status", next.name());
  }

  private void fail(String reason) {
    enter(Stage.FAILED);
    stopDrive();
    arm.raise(0);
    SmartDashboard.putString("Pole Pickup/Status", reason);
  }

  @Override
  public boolean isFinished() {
    return stage == Stage.FAILED;
  }

  @Override
  public void end(boolean interrupted) {
    stopDrive();
    arm.raise(0);
  }

  private static double setting(String key) {
    return Preferences.getDouble(PREFIX + key, NO_VALUE);
  }
}
