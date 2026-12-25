package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import swervelib.SwerveModule;
import swervelib.simulation.ironmaple.simulation.drivesims.SelfControlledSwerveDriveSimulation.SelfControlledModuleSimulation;
import swervelib.simulation.ironmaple.utils.mathutils.SwerveStateProjection;

/** Desktop MapleSim controller. All gains are expressed in volts. */
final class SimSwerveModule extends SelfControlledModuleSimulation {
  private static final double DRIVE_KS = 0.03; // V
  private static final double DRIVE_KV = 3.08; // V per m/s
  private static final double DRIVE_KP = 10.0; // V per m/s of error
  private static final double STEER_KP = 15.0; // V per radian
  private static final double STEER_KD = 0.06; // V per rad/s
  private final PIDController steering = new PIDController(STEER_KP, 0, STEER_KD);

  // The robot command writes at 20 ms. MapleSim reads at each 4 ms physics step.
  private volatile double targetMetersPerSecond;

  SimSwerveModule(SwerveModule module) {
    super(module.getSimModule().mapleSimModule.instance);
    var physical = module.configuration.physicalCharacteristics;
    withCurrentLimits(
        Amps.of(physical.driveMotorCurrentLimit), Amps.of(physical.angleMotorCurrentLimit));
    withSteerPID(steering);

    var motor = instance.config.driveMotorConfigs.motor;
    double radius = instance.config.WHEEL_RADIUS.in(Meters);
    double maxResistiveVolts = motor.rOhms * physical.driveMotorCurrentLimit;
    instance.useDriveMotorController((wheelPosition, wheelVelocity, rotorPosition, rotorVelocity) -> {
      if (DriverStation.isDisabled()) {
        return Volts.zero();
      }
      double target = targetMetersPerSecond;
      double measured = wheelVelocity.in(RadiansPerSecond) * radius;
      double request = DRIVE_KS * Math.signum(target) + DRIVE_KV * target
          + DRIVE_KP * (target - measured);

      // Limit current during acceleration and braking using V = back EMF + I * R.
      double emf = rotorVelocity.in(RadiansPerSecond) / motor.KvRadPerSecPerVolt;
      double limited = MathUtil.clamp(request, emf - maxResistiveVolts, emf + maxResistiveVolts);
      return Volts.of(MathUtil.clamp(limited, -12, 12));
    });
  }

  @Override
  public void runModuleState(SwerveModuleState setpoint) {
    targetMetersPerSecond =
        SwerveStateProjection.project(setpoint, instance.getSteerAbsoluteFacing());
    // Retain MapleSim's continuous steering PID. The drive motor uses the callback above.
    super.runModuleState(setpoint);
  }

  void stop() {
    targetMetersPerSecond = 0;
    steering.reset();
    // This MapleSim method directly writes zero volts to the steering motor.
    runSteerMotorCharacterization(0);
  }
}
