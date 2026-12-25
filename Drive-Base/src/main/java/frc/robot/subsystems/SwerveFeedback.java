package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.Arrays;
import java.util.function.Supplier;
import swervelib.SwerveDrive;
import swervelib.SwerveModule;

/** Checks the real sensors. A non-null result tells the subsystem to stop and latch a fault. */
final class SwerveFeedback implements Supplier<String> {
  private final Pigeon2 pigeon;
  private final BaseStatusSignal[] orientation;
  private final Corner[] corners;
  private boolean wasEnabled;

  SwerveFeedback(SwerveDrive drive) {
    // YAGSL reads these signals on its odometry thread. Keep separate copies for health checks.
    pigeon = (Pigeon2) drive.getGyro().getIMU();
    orientation =
        new BaseStatusSignal[] {
          pigeon.getQuatW(false).clone(), pigeon.getQuatX(false).clone(),
          pigeon.getQuatY(false).clone(), pigeon.getQuatZ(false).clone()
        };
    pigeon.hasResetOccurred(); // Establish the baseline before watching for resets.
    corners = Arrays.stream(drive.getModules()).map(Corner::new).toArray(Corner[]::new);
    for (var corner : corners) {
      corner.synchronizeSteering();
    }
    String fault = get();
    if (fault != null) {
      throw new IllegalStateException(fault);
    }
  }

  @Override
  public String get() {
    if (pigeon.hasResetOccurred()) {
      return "Pigeon 2 reset";
    }
    BaseStatusSignal.refreshAll(false, orientation);
    for (var signal : orientation) {
      if (!fresh(signal, 0.1)) {
        return "Pigeon 2 orientation unavailable";
      }
    }
    boolean enabled = DriverStation.isEnabled();
    for (var corner : corners) {
      String fault = corner.fault(enabled && !wasEnabled);
      if (fault != null) {
        return corner.module.configuration.name + " " + fault;
      }
    }
    wasEnabled = enabled;
    return null;
  }

  private static boolean fresh(BaseStatusSignal signal, double maxAgeSeconds) {
    return signal.getStatus().isOK()
        && signal.getTimestamp().isValid()
        && signal.getTimestamp().getLatency() <= maxAgeSeconds
        && Double.isFinite(signal.getValueAsDouble());
  }

  private static final class Corner {
    final SwerveModule module;
    final SparkMax drive;
    final SparkMax steer;
    final CANcoder encoder;
    final StatusSignal<Angle> position;
    final StatusSignal<MagnetHealthValue> magnet;

    Corner(SwerveModule module) {
      this.module = module;
      drive = (SparkMax) module.getDriveMotor().getMotor();
      steer = (SparkMax) module.getAngleMotor().getMotor();
      var config = module.configuration;
      verifyMotor(drive, config.driveMotorInverted, config.physicalCharacteristics.driveMotorCurrentLimit,
          config.conversionFactors.drive.factor);
      verifyMotor(steer, config.angleMotorInverted, config.physicalCharacteristics.angleMotorCurrentLimit,
          config.conversionFactors.angle.factor);
      drive.setPeriodicFrameTimeout(100);
      steer.setPeriodicFrameTimeout(100);
      encoder = (CANcoder) module.getAbsoluteEncoder().getAbsoluteEncoder();
      encoder.hasResetOccurred();
      position = encoder.getAbsolutePosition(false).clone();
      magnet = encoder.getMagnetHealth(false).clone();
    }

    // YAGSL logs failed SPARK writes. Check critical settings once before trusting the encoders.
    private static void verifyMotor(SparkMax motor, boolean inverted, int amps, double factor) {
      var settings = motor.configAccessor;
      if (settings.getInverted() != inverted || motor.getLastError() != REVLibError.kOk
          || settings.getSmartCurrentLimit() != amps || motor.getLastError() != REVLibError.kOk
          || !MathUtil.isNear(factor, settings.encoder.getPositionConversionFactor(), 1e-5)
          || motor.getLastError() != REVLibError.kOk
          || !MathUtil.isNear(factor / 60, settings.encoder.getVelocityConversionFactor(), 1e-6)
          || motor.getLastError() != REVLibError.kOk) {
        throw new IllegalStateException("Check configuration of SPARK MAX " + motor.getDeviceId());
      }
    }

    double steeringDegrees() {
      double rawDegrees = position.getValueAsDouble() * 360;
      return MathUtil.inputModulus(rawDegrees - module.configuration.angleOffset, 0, 360);
    }

    void synchronizeSteering() {
      // YAGSL 2026.4.1 initially seeds steering before applying the SPARK's conversion factor.
      // Re-seed once in degrees after configuration, with a new CANcoder sample at startup.
      if (!fresh(position.waitForUpdate(0.1, false), 0.1)) {
        throw new IllegalStateException(module.configuration.name + " CANcoder startup timeout");
      }
      String fault = fault(false);
      if (fault != null) {
        throw new IllegalStateException(module.configuration.name + " " + fault);
      }
      if (steer.getEncoder().setPosition(steeringDegrees()) != REVLibError.kOk) {
        throw new IllegalStateException(module.configuration.name + " steering sync failed");
      }
    }

    String fault(boolean enabling) {
      if (encoder.hasResetOccurred() || !fresh(position.refresh(false), 0.1)) {
        return "CANcoder reset or stale";
      }
      // On the roboRIO bus the magnet reports at 4 Hz, while position reports at 100 Hz.
      if (!fresh(magnet.refresh(false), 0.75)
          || magnet.getValue() == MagnetHealthValue.Magnet_Red
          || magnet.getValue() == MagnetHealthValue.Magnet_Invalid) {
        return "CANcoder magnet unavailable or misaligned";
      }
      if (!healthy(drive)) {
        return "drive SPARK MAX fault, reset or stale feedback";
      }
      if (!healthy(steer)) {
        return "steer SPARK MAX fault, reset or stale feedback";
      }
      // Check alignment before motion, when different CAN frame times have negligible effect.
      if (enabling) {
        double error =
            MathUtil.inputModulus(module.getRelativePosition() - steeringDegrees(), -180, 180);
        if (steer.getLastError() != REVLibError.kOk || !Double.isFinite(error)) {
          return "invalid steering encoder reading";
        }
        if (Math.abs(error) > 5) {
          return "steering and CANcoder disagree by over 5 degrees";
        }
      }
      return null;
    }

    private static boolean healthy(SparkMax motor) {
      var frame = motor.getPeriodicStatus2();
      return frame != null
          && motor.getLastError() == REVLibError.kOk
          && Double.isFinite(frame.primaryEncoderPosition)
          && Double.isFinite(frame.primaryEncoderVelocity)
          && !motor.hasActiveFault()
          && !motor.getStickyWarnings().hasReset
          && motor.getLastError() == REVLibError.kOk;
    }
  }
}
