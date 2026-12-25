package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.SwerveSubsystem;

/** Field-relative by default. Center the sticks after enabling or reconnecting. */
public final class TeleopDrive extends Command {
  private final SwerveSubsystem drive;
  private final XboxController driver;
  private boolean centered;
  private boolean resetHeld;

  public TeleopDrive(SwerveSubsystem drive, XboxController driver) {
    this.drive = drive;
    this.driver = driver;
    addRequirements(drive);
  }

  @Override
  public void execute() {
    if (!DriverStation.isTeleopEnabled() || !DriverStation.isDSAttached()
        || !driver.isConnected() || driver.getAxisCount() < 5 || driver.getButtonCount() < 8) {
      stop();
      return;
    }

    // Xbox axes increase down/right. WPILib uses +X forward, +Y left, +omega CCW.
    double forward = -driver.getLeftY();
    double left = -driver.getLeftX();
    double turn = -driver.getRightX();
    double magnitude = Math.hypot(forward, left);
    if (!Double.isFinite(magnitude) || !Double.isFinite(turn)) {
      stop();
      return;
    }

    double deadband = OperatorConstants.kStickDeadband;
    boolean neutral = magnitude <= deadband && Math.abs(turn) <= deadband;
    if (!centered) {
      centered = neutral;
      drive.stop();
      return;
    }

    boolean reset = driver.getStartButton() && driver.getBackButton();
    if (reset && !resetHeld && neutral) {
      drive.zeroHeading();
    }
    resetHeld = reset;
    if (driver.getXButton()) {
      drive.lock();
      return;
    }
    if (neutral) {
      // A zero-speed YAGSL request can restore a steering target from before disable.
      drive.stop();
      return;
    }

    // Apply one radial deadband and cap diagonal input at the selected top speed.
    double scale = magnitude > deadband
        ? MathUtil.applyDeadband(Math.min(1, magnitude), deadband) / magnitude : 0;
    drive.drive(forward * scale, left * scale,
        MathUtil.applyDeadband(MathUtil.clamp(turn, -1, 1), deadband), driver.getLeftBumperButton());
  }

  private void stop() {
    centered = false;
    resetHeld = false;
    drive.stop();
  }

  @Override
  public void end(boolean interrupted) {
    stop();
  }
}
