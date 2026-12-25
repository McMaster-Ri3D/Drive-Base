# Drive-Base

Open the [Drive-Base](Drive-Base) subfolder in WPILib VS Code. This command-based Java project uses WPILib 2026.2.1, Java 17 and [YAGSL 2026.4.1](https://github.com/Yet-Another-Software-Suite/YAGSL/tree/2026.4.1). Keep the 2026 vendor files with this project. The [current YAGSL tutorial](https://yagsl.yassrobotics.com/get-started/tutorial) targets the 2027 API.

**Desktop simulation is ready. Real drive is locked.** Team 9999 and every CAN ID are placeholders. The real configuration has `null` entries where measurements or verified settings are missing. With the lock in place, startup reports a Driver Station error and skips swerve device creation.

## Try it in simulation

Choose **WPILib: Simulate Robot Code** with the simulation GUI, assign an Xbox controller to USB 0 and enable simulated teleop with the sticks centered. Alternatively, from the inner `Drive-Base` directory in a WPILib terminal, run `.\gradlew.bat simulateJava`.

If PowerShell defaults to a newer JDK, select WPILib's Java 17 for this terminal before using the Gradle wrapper.

```powershell
$env:JAVA_HOME = "$env:PUBLIC\wpilib\2026\jdk"
.\gradlew.bat build
```

| Xbox control | Action |
| --- | --- |
| Left stick | Move relative to the field. Up points along the heading set at startup or reset. |
| Right stick X | Turn. Pushing right turns clockwise. |
| Hold LB | Move relative to the robot instead. |
| Hold X | Stop translation and point the wheels into an X. |
| Start + Back with sticks centered | Make the current heading forward while keeping the estimated position. |

Center the sticks after enabling, reconnecting or interrupting the drive command. Driver input is ignored outside teleop. Autonomous is idle. There is no automatic alliance flip.

The [simulation profile](Drive-Base/src/main/sim/swerve) assumes 24 inches between pivots in each direction, 4-inch wheels, a 110 lb robot, 3 m/s translation and π rad/s rotation. The sample current limits, ramp times and gains are for desktop use only. YAGSL uses MapleSim for simulated motion and odometry. This does not validate real SPARK tuning or sensor polarity.

Use `/SmartDashboard/Field` for the robot pose and `/SmartDashboard/swerve/advantagescope/currentStates` and `desiredStates` for measured and requested module states. Run `.\gradlew.bat build` for the headless simulator and configuration tests. The [local test report](Drive-Base/build/reports/tests/test/index.html) is generated on each build.

Phoenix can print stale CAN frame messages as the desktop simulation starts. The fault test deliberately reports `Injected stale CANcoder`. Investigate any CAN warnings on physical hardware.

### Simulation tuning

[SimSwerveModule.java](Drive-Base/src/main/java/frc/robot/subsystems/SimSwerveModule.java) tunes the [controller used by MapleSim](https://github.com/Yet-Another-Software-Suite/YAGSL/blob/2026.4.1/yagsl/java/swervelib/simulation/ironmaple/simulation/drivesims/SelfControlledSwerveDriveSimulation.java#L463-L530). The simulated wheel speed loop runs every 4 ms with voltage feedforward and proportional feedback. The steering loop runs every 20 ms with proportional and derivative feedback. Keep these voltage gains separate from the real SPARK MAX configuration.

| Simulated response | Original | Tuned |
| --- | ---: | ---: |
| Forward speed at a 1.50 m/s request | 1.21 m/s | 1.48 m/s |
| Rotation at a 2.00 rad/s request | 1.77 rad/s | 2.02 rad/s |
| All four modules within 2° after a 90° direction change | 280 ms | 100 ms |
| Speed below 0.05 m/s after releasing the 1.50 m/s request | 500 ms | 180 ms |

The comparison uses robot-relative commands on an empty simulated field, sampled every 20 ms. The [simulation tests](Drive-Base/src/test/java/frc/robot/subsystems/SwerveSimulationTest.java) check speed tracking, steering, braking, reversal and disabling mid-turn through the Xbox controls.

## CAN plan to verify

Each of the four SDS MK4i L2 modules uses two NEO motors with SPARK MAX controllers and one CANcoder. Left and right are from the perspective of the robot facing forward. The [hardware profile](Drive-Base/src/main/deploy/swerve) assumes the roboRIO CAN bus (`""`). Check the CTRE bus names if a CANivore is installed.

| Module | Drive | Steer | CANcoder | Front sign | Left sign |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Front left](Drive-Base/src/main/deploy/swerve/modules/frontleft.json) | 1 | 2 | 3 | + | + |
| [Front right](Drive-Base/src/main/deploy/swerve/modules/frontright.json) | 11 | 12 | 13 | + | − |
| [Back left](Drive-Base/src/main/deploy/swerve/modules/backleft.json) | 21 | 22 | 23 | − | + |
| [Back right](Drive-Base/src/main/deploy/swerve/modules/backright.json) | 31 | 32 | 33 | − | − |

The [Pigeon 2](Drive-Base/src/main/deploy/swerve/swervedrive.json) uses placeholder ID **9**. The JSON files describe the expected addresses. They do not assign CAN IDs to devices.

## Before real operation

1. Confirm the [team number](Drive-Base/.wpilib/wpilib_preferences.json), device IDs, firmware and bus names. Check SPARK MAX devices in REV Hardware Client and CTRE devices in Phoenix Tuner X. Back up device settings. Once the hardware lock is removed, [YAGSL initializes the controllers and encoders](https://github.com/Yet-Another-Software-Suite/YAGSL/blob/2026.4.1/yagsl/java/swervelib/SwerveModule.java#L187-L260), including SPARK flash writes and resetting CANcoder configuration.
2. Measure wheel diameter and pivot spacing in inches. Enter each pivot location relative to the chassis center. For a centered rectangle, use half the front-to-back spacing for `front` and half the side-to-side spacing for `left`, with the signs above. Check the standard [MK4i L2](https://andymark.com/products/sds-mk4i-swerve-modules-motor-pinion-type-neo-vortex-8mm-key-gear-ratio-l3-6-12-1-wheel-type-colson-wheel) reductions of 6.75 drive and 150/7 steering. A [16-tooth upgrade](https://www.swervedrivespecialties.com/products/kit-adapter-16t-drive-pinion-gear-mk4i) changes the drive reduction. Leave both `factor` entries at zero for automatic conversion.
3. Verify direction with drive outputs disabled. Forward wheel travel must increase drive position. Counterclockwise steering viewed from above must increase both angle readings, and counterclockwise chassis rotation must increase gyro heading. Fill in the three inversion settings per module and `invertedIMU`. Align each wheel forward using a consistent bevel gear orientation. Record each CANcoder's absolute reading **in degrees** with the intended direction and no device offset. Multiply turns by 360. Enter that reading as `absoluteEncoderOffset`. YAGSL subtracts it.
4. Fill in [physicalproperties.json](Drive-Base/src/main/deploy/swerve/modules/physicalproperties.json) with the diameter, approved drive and steering current limits in amps and ramp times in seconds. Enter initial gains for this hardware in [pidfproperties.json](Drive-Base/src/main/deploy/swerve/modules/pidfproperties.json). Drive velocity uses m/s and steering uses degrees. Heading hold is off.
5. In [Constants.java](Drive-Base/src/main/java/frc/robot/Constants.java), set conservative positive translation and turn caps in m/s and rad/s. Only after the checklist is complete, set `kHardwareVerified` to `true` and rebuild. The validator rejects incomplete calibration or conflicting CAN IDs before creating the drive.
6. For the first supervised check, support the chassis with wheels clear, keep the area clear and have an operator ready to disable. Verify each module's alignment, drive direction, steering response and gyro sign at low demand before floor testing or increasing limits. A latched sensor fault requires inspection and a robot code restart.
