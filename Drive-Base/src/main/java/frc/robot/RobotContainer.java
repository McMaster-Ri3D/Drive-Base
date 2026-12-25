package frc.robot;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.TeleopDrive;
import frc.robot.subsystems.SwerveSubsystem;
import java.io.IOException;

public class RobotContainer {
  private final Alert driveUnavailable = new Alert("Swerve unavailable", AlertType.kError);

  public RobotContainer() {
    try {
      var drive = new SwerveSubsystem();
      var driver = new XboxController(OperatorConstants.kDriverControllerPort);
      drive.setDefaultCommand(new TeleopDrive(drive, driver));
    } catch (IOException | RuntimeException ex) {
      // Leave the rest of the robot available even if the drivetrain isn't commissioned.
      String reason = "Swerve disabled: " + ex.getMessage();
      driveUnavailable.setText(reason);
      driveUnavailable.set(true);
      DriverStation.reportError(reason, false);
    }
  }

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
