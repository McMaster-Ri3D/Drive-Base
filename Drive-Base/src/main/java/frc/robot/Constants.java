// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

public final class Constants {
  private Constants() {}

  public static final class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kStickDeadband = 0.08;
  }

  public static final class DriveConstants {
    // Keep false until the CAN map and calibration checklist in README.md are verified.
    public static final boolean kHardwareVerified = false;
    public static final double kMaxSpeedMetersPerSecond = 0.0;
    public static final double kMaxTurnRadiansPerSecond = 0.0;

    // Desktop controls only. The simulator uses its own geometry and motor settings.
    public static final double kSimMaxSpeedMetersPerSecond = 4.6;
    public static final double kSimMaxTurnRadiansPerSecond = 2.5 * Math.PI;
  }
}
