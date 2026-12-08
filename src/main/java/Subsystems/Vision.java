package Subsystems;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision extends SubsystemBase {
  private static final String CAMERA_NAME_KEY = "Vision/Camera Name";
  private static final String POLE_TAG_KEY = "Vision/Pole Tag ID";
  private static final int DEFAULT_POLE_TAG_ID = 1;
  private static final double MAX_FRAME_AGE_SECONDS = 0.25;

  private PhotonCamera camera;
  private String cameraName = "";
  private PhotonPipelineResult latestFrame;

  public Vision() {
    Preferences.initString(CAMERA_NAME_KEY, "");
    Preferences.initInt(POLE_TAG_KEY, DEFAULT_POLE_TAG_ID);
  }

  @Override
  public void periodic() {
    String configuredName = Preferences.getString(CAMERA_NAME_KEY, "").trim();
    if (!configuredName.equals(cameraName)) {
      if (camera != null) {
        camera.close();
      }
      cameraName = configuredName;
      camera = cameraName.isEmpty() ? null : new PhotonCamera(cameraName);
      latestFrame = null;
    }

    boolean connected = camera != null && camera.isConnected();
    if (camera != null) {
      var frames = camera.getAllUnreadResults();
      if (!frames.isEmpty()) {
        latestFrame = frames.get(frames.size() - 1);
      }
    }

    int poleTag = Preferences.getInt(POLE_TAG_KEY, DEFAULT_POLE_TAG_ID);
    PhotonTrackedTarget target = findTag(poleTag);
    if (!connected) {
      latestFrame = null;
    }

    SmartDashboard.putBoolean("Vision/Camera Connected", connected);
    SmartDashboard.putBoolean("Vision/AprilTag Visible", target != null);
    SmartDashboard.putNumber("Vision/AprilTag ID", target == null ? -1 : target.getFiducialId());
    SmartDashboard.putNumber("Vision/Camera to Tag Distance (m)", target == null
        ? Double.NaN : target.getBestCameraToTarget().getTranslation().getNorm());
    SmartDashboard.putNumber("Vision/Tag Yaw (deg)", target == null ? Double.NaN : target.getYaw());
  }

  public record TagObservation(Transform3d cameraToTag, double timestampSeconds) {}

  public boolean isConnected() {
    return camera != null && camera.isConnected();
  }

  public TagObservation getTagObservation(int tagId) {
    PhotonTrackedTarget target = findTag(tagId);
    if (target == null || !(target.getPoseAmbiguity() >= 0 && target.getPoseAmbiguity() <= 0.2)) {
      return null;
    }
    return new TagObservation(target.getBestCameraToTarget(), latestFrame.getTimestampSeconds());
  }

  private PhotonTrackedTarget findTag(int tagId) {
    if (camera == null || !camera.isConnected() || latestFrame == null
        || Timer.getFPGATimestamp() - latestFrame.getTimestampSeconds() > MAX_FRAME_AGE_SECONDS) {
      return null;
    }
    for (var candidate : latestFrame.getTargets()) {
      if (candidate.getFiducialId() == tagId && candidate.getBestCameraToTarget().getX() > 0) {
        return candidate;
      }
    }
    return null;
  }
}
