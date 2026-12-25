package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.io.IOException;
import java.util.function.Supplier;
import swervelib.SwerveDrive;

/** Owns all four modules. YAGSL updates odometry and Field2d on its own thread. */
public final class SwerveSubsystem extends SubsystemBase {
  private final SwerveDrive drive;
  private final Supplier<String> feedbackFault;
  private final Alert fault = new Alert("Swerve fault", AlertType.kError);

  public SwerveSubsystem() throws IOException {
    this(SwerveConfig.createDrive());
  }

  private SwerveSubsystem(SwerveDrive drive) {
    this(drive, createFeedback(drive));
  }

  private static Supplier<String> createFeedback(SwerveDrive drive) {
    if (RobotBase.isSimulation()) {
      return () -> null;
    }
    try {
      return new SwerveFeedback(drive);
    } catch (RuntimeException ex) {
      drive.stopOdometryThread();
      drive.close();
      throw ex;
    }
  }

  SwerveSubsystem(SwerveDrive drive, Supplier<String> feedbackFault) {
    this.drive = drive;
    this.feedbackFault = feedbackFault;
  }

  @Override
  public void periodic() {
    if (fault.get()) {
      return;
    }
    String reason = feedbackFault.get();
    if (reason == null && !Double.isFinite(getPose().getRotation().getRadians())) {
      reason = "Invalid heading";
    }
    if (reason != null) {
      stop();
      String message = "Swerve stopped: " + reason + ". Inspect hardware and restart robot code.";
      fault.setText(message);
      fault.set(true);
      DriverStation.reportError(message, false);
    }
  }

  /** Normalized joystick inputs, positive forward, left and counterclockwise. */
  public void drive(double forward, double left, double turn, boolean robotRelative) {
    if (fault.get() || !DriverStation.isTeleopEnabled()
        || !Double.isFinite(forward) || !Double.isFinite(left) || !Double.isFinite(turn)) {
      stop();
      return;
    }
    double speed = drive.getMaximumChassisVelocity() / Math.max(1, Math.hypot(forward, left));
    var speeds = new ChassisSpeeds(forward * speed, left * speed,
        Math.max(-1, Math.min(1, turn)) * drive.getMaximumChassisAngularVelocity());
    if (robotRelative) {
      drive.drive(speeds);
    } else {
      drive.driveFieldOriented(speeds);
    }
  }

  public void lock() {
    if (!fault.get() && DriverStation.isTeleopEnabled()) {
      drive.lockPose();
    }
  }

  public void zeroHeading() {
    if (!fault.get() && DriverStation.isTeleopEnabled()) {
      drive.zeroGyro();
    }
  }

  public Pose2d getPose() {
    return drive.getPose();
  }

  /** Stop the wheels and clear steering demand, including on interruption. */
  public void stop() {
    if (RobotBase.isSimulation()) {
      drive.drive(new ChassisSpeeds());
      // Clear any steering voltage left from an interrupted turn, even on a single stop call.
      for (var module : drive.getModules()) {
        if (module.getSimModule().mapleSimModule instanceof SimSwerveModule controller) {
          controller.stop();
        }
      }
    } else {
      for (var module : drive.getModules()) {
        module.getDriveMotor().set(0);
        module.getAngleMotor().set(0);
      }
    }
  }
}
