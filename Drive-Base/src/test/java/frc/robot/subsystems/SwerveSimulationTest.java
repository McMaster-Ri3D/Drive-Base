package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.TeleopDrive;
import java.io.IOException;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import swervelib.SwerveDrive;
import swervelib.simulation.ironmaple.simulation.SimulatedArena;
import swervelib.telemetry.SwerveDriveTelemetry;

class SwerveSimulationTest {
  private static SwerveDrive drive;
  private SwerveSubsystem subsystem;
  private XboxControllerSim pad;
  private String simulatedFault;

  @BeforeAll
  static void start() throws IOException {
    assertTrue(HAL.initialize(500, 0));
    assertTrue(RobotBase.isSimulation());
    drive = SwerveConfig.createDrive();
    // Step odometry and MapleSim together instead of racing the background notifier.
    drive.stopOdometryThread();
    SimHooks.pauseTiming();
  }

  @BeforeEach
  void enableTeleop() {
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    XboxController controller = new XboxController(OperatorConstants.kDriverControllerPort);
    pad = new XboxControllerSim(controller);
    subsystem = new SwerveSubsystem(drive, () -> simulatedFault);
    subsystem.setDefaultCommand(new TeleopDrive(subsystem, controller));
    tick(30);
    drive.zeroGyro();
    drive.resetOdometry(new Pose2d(2, 2, Rotation2d.kZero));
  }

  private void tick(int cycles) {
    for (int i = 0; i < cycles; i++) {
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
      drive.updateOdometry();
    }
  }

  private void assertStopped() {
    for (var state : SwerveDriveTelemetry.desiredStatesObj) {
      assertEquals(0, state.speedMetersPerSecond, 1e-8);
    }
  }

  private ChassisSpeeds simulatedVelocity() {
    return drive.getMapleSimDrive().orElseThrow().getDriveTrainSimulatedChassisSpeedsRobotRelative();
  }

  @Test
  void tracksSpeedAndBrakesAfterStickRelease() {
    pad.setLeftBumperButton(true);
    pad.setLeftY(-0.54); // Half of the usable stick range after the 8% deadband.
    tick(15);
    for (int i = 0; i < 15; i++) {
      assertEquals(1.5, simulatedVelocity().vxMetersPerSecond, 0.075);
      tick(1);
    }
    pad.setLeftY(0);
    tick(12);
    for (int i = 0; i < 10; i++) {
      assertEquals(0, simulatedVelocity().vxMetersPerSecond, 0.05);
      tick(1);
    }
  }

  @Test
  void steeringSettlesAfterRightAngleChange() {
    pad.setLeftBumperButton(true);
    pad.setLeftY(-0.54);
    tick(25);
    pad.setLeftY(0);
    tick(25);
    pad.setLeftX(-0.54);
    tick(7);
    for (int i = 0; i < 15; i++) {
      for (var state : drive.getStates()) {
        // Either +90 or -90 degrees is valid after wheel direction optimization.
        assertEquals(0, state.angle.getCos(), Math.sin(Math.toRadians(2)));
      }
      tick(1);
    }
    assertEquals(1.5, simulatedVelocity().vyMetersPerSecond, 0.075);
  }

  @Test
  void tracksSpinRateAndReverses() {
    double stick = OperatorConstants.kStickDeadband
        + (1 - OperatorConstants.kStickDeadband) * 2 / Math.PI;
    for (int sign : new int[] {1, -1}) {
      pad.setRightX(-sign * stick);
      tick(20);
      for (int i = 0; i < 10; i++) {
        assertEquals(sign * 2, simulatedVelocity().omegaRadiansPerSecond, 0.10);
        tick(1);
      }
    }
  }

  @Test
  void disablingMidTurnClearsMotorVoltages() {
    pad.setLeftY(-0.54);
    tick(25);
    pad.setLeftY(0);
    pad.setLeftX(-0.54);
    tick(1);
    var modules = drive.getMapleSimDrive().orElseThrow().getModules();
    assertTrue(Math.abs(modules[0].getSteerMotorAppliedVoltage().in(Volts)) > 1);
    DriverStationSim.setEnabled(false);
    tick(1);
    for (var module : modules) {
      assertEquals(0, module.getSteerMotorAppliedVoltage().in(Volts), 1e-8);
      assertEquals(0, module.getDriveMotorAppliedVoltage().in(Volts), 1e-8);
    }
  }

  @Test
  void moduleConversionsUseMotorRotationsAndInches() {
    assertEquals(4, drive.getModules().length);
    for (var module : drive.getModules()) {
      var factors = module.configuration.conversionFactors;
      assertEquals(Math.PI * 0.1016 / 6.75, factors.drive.factor, 1e-9);
      assertEquals(16.8, factors.angle.factor, 1e-9);
    }
  }

  @Test
  void forwardMotionAndOdometryAgreeWithPhysics() {
    pad.setLeftY(-0.5);
    tick(65);
    pad.setLeftY(0);
    tick(30);
    Pose2d truth = drive.getSimulationDriveTrainPose().orElseThrow();
    Pose2d estimate = subsystem.getPose();
    System.out.printf("Forward trial, simulated truth %s, odometry %s%n", truth, estimate);
    assertTrue(truth.getX() > 2.8, truth.toString());
    assertEquals(2, truth.getY(), 0.20);
    assertTrue(truth.getTranslation().getDistance(estimate.getTranslation()) < 0.25);
    assertTrue(Math.abs(drive.getRobotVelocity().vxMetersPerSecond) < 0.1);
  }

  @Test
  void leftBumperChangesReferenceFrameAndResetPreservesTranslation() {
    drive.resetOdometry(new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    pad.setLeftY(-1);
    tick(1);
    var field = SwerveDriveTelemetry.desiredChassisSpeedsObj;
    assertEquals(0, field.vxMetersPerSecond, 0.01);
    assertEquals(-3, field.vyMetersPerSecond, 0.01);
    pad.setLeftBumperButton(true);
    tick(1);
    var robot = SwerveDriveTelemetry.desiredChassisSpeedsObj;
    assertEquals(3, robot.vxMetersPerSecond, 0.01);
    assertEquals(0, robot.vyMetersPerSecond, 0.01);
    pad.setLeftY(0);
    tick(30);
    Pose2d beforeReset = subsystem.getPose();
    pad.setStartButton(true);
    pad.setBackButton(true);
    tick(2);
    assertEquals(0, subsystem.getPose().getRotation().getDegrees(), 1);
    assertTrue(beforeReset.getTranslation().getDistance(subsystem.getPose().getTranslation()) < 0.02);
  }

  @Test
  void rotationAndWheelLock() {
    pad.setRightX(0.6);
    tick(50);
    pad.setRightX(0);
    tick(25);
    assertTrue(subsystem.getPose().getRotation().getRadians() < -0.5);
    pad.setXButton(true);
    tick(50);
    assertStopped();
    for (var module : drive.getModules()) {
      var radial = module.configuration.moduleLocation.getAngle();
      // A wheel facing 180 degrees the other way is the same lock position.
      assertEquals(0, module.getState().angle.minus(radial).getSin(), 0.12);
    }
  }

  @Test
  void deadbandAndDiagonalLimit() {
    pad.setLeftX(0.04);
    pad.setLeftY(-0.04);
    pad.setRightX(0.04);
    tick(2);
    assertStopped();
    pad.setLeftX(-1);
    pad.setLeftY(-1);
    tick(1);
    var speeds = SwerveDriveTelemetry.desiredChassisSpeedsObj;
    assertTrue(speeds.vyMetersPerSecond > 0);
    assertEquals(3, Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), 1e-6);
  }

  @Test
  void disconnectDisableAndAutonomousInhibitDriverInput() {
    pad.setLeftY(-1);
    tick(3);
    assertTrue(SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond > 2);
    pad.setAxisCount(0);
    pad.setButtonCount(0);
    tick(2);
    assertStopped();
    pad.setAxisCount(6);
    pad.setButtonCount(10);
    pad.setLeftY(-1);
    tick(2);
    assertStopped();
    pad.setLeftY(0);
    tick(2);
    pad.setLeftY(-1);
    tick(2);
    assertTrue(SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond > 2);
    DriverStationSim.setEnabled(false);
    tick(2);
    assertStopped();
    DriverStationSim.setEnabled(true);
    tick(3);
    assertStopped();
    DriverStationSim.setAutonomous(true);
    pad.setLeftY(0);
    tick(3);
    pad.setLeftY(-1);
    tick(3);
    assertStopped();
  }

  @Test
  void interruptedDriveStopsAndRequiresNeutralBeforeRestarting() {
    pad.setLeftY(-1);
    tick(3);
    assertTrue(SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond > 2);
    var interrupt = subsystem.idle();
    CommandScheduler.getInstance().schedule(interrupt);
    tick(2);
    assertStopped();
    interrupt.cancel();
    tick(3);
    assertStopped();
  }

  @Test
  void invalidInputAndTestModeCannotCommandMotion() {
    pad.setLeftY(-1);
    tick(3);
    subsystem.drive(Double.NaN, 0, 0, false);
    assertStopped();
    DriverStationSim.setTest(true);
    tick(3);
    assertStopped();
  }

  @Test
  void feedbackFaultStopsAndStaysLatched() {
    pad.setLeftY(-1);
    tick(5);
    simulatedFault = "Injected stale CANcoder";
    tick(1);
    assertStopped();
    simulatedFault = null;
    tick(5);
    assertStopped();
  }

  @AfterEach
  void disable() {
    DriverStationSim.setEnabled(false);
    tick(2);
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterSubsystem(subsystem);
  }

  @AfterAll
  static void close() {
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
    if (drive != null) {
      // In YAGSL 2026.4.1 close() accesses the real-only IMU field in simulation.
      drive.getGyro().close();
      for (var module : drive.getModules()) {
        module.close();
      }
      drive.field.close();
    }
    SimulatedArena.getInstance().shutDown();
  }
}
