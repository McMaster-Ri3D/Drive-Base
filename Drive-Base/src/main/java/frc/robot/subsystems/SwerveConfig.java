package frc.robot.subsystems;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants.DriveConstants;
import java.io.File;
import java.io.IOException;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

/** Validate the four-corner configuration before YAGSL can configure any CAN devices. */
final class SwerveConfig {
  private static final List<String> MODULES =
      List.of("frontleft.json", "frontright.json", "backleft.json", "backright.json");

  private SwerveConfig() {}

  static SwerveDrive createDrive() throws IOException {
    boolean sim = RobotBase.isSimulation();
    File directory = configurationDirectory(sim);
    double speed = sim
        ? DriveConstants.kSimMaxSpeedMetersPerSecond : DriveConstants.kMaxSpeedMetersPerSecond;
    double turn = sim
        ? DriveConstants.kSimMaxTurnRadiansPerSecond : DriveConstants.kMaxTurnRadiansPerSecond;

    check(Double.isFinite(speed) && speed > 0 && Double.isFinite(turn) && turn > 0,
        "Set positive drive and turn limits in DriveConstants");
    validate(directory);

    // MapleSim supplies the simulated module state, not the vendor CANcoder signals.
    SwerveDriveTelemetry.verbosity = sim ? TelemetryVerbosity.POSE : TelemetryVerbosity.HIGH;
    // Place the simulated chassis clear of the field boundary.
    Pose2d start = sim ? new Pose2d(2, 2, Rotation2d.kZero) : Pose2d.kZero;
    SwerveDrive drive = new SwerveParser(directory).createSwerveDrive(speed, start);
    if (sim) {
      // Pause the background physics updates while swapping the four motor controllers.
      drive.stopOdometryThread();
      for (var module : drive.getModules()) {
        module.getSimModule().mapleSimModule = new SimSwerveModule(module);
      }
      drive.setOdometryPeriod(0.004);
    }
    drive.setMaximumAllowableSpeeds(speed, Math.min(turn, drive.getMaximumChassisAngularVelocity()));
    drive.setCosineCompensator(!sim);
    drive.setHeadingCorrection(false);
    drive.setModuleEncoderAutoSynchronize(false, 1);
    return drive;
  }

  static File configurationDirectory(boolean simulation) {
    if (simulation) {
      return new File(Filesystem.getLaunchDirectory(), "src/main/sim/swerve");
    }
    if (!DriveConstants.kHardwareVerified) {
      throw new IllegalStateException("Unverified CAN IDs and calibration. See README.md.");
    }
    return new File(Filesystem.getDeployDirectory(), "swerve");
  }

  // YAGSL deserializes JSON null into primitive zero/false. Check the original JSON first.
  static void validate(File directory) throws IOException {
    ObjectMapper json = new ObjectMapper();
    JsonNode config = json.readTree(new File(directory, "swervedrive.json"));
    Set<String> ids = new HashSet<>();
    checkDevice(config.path("imu"), "pigeon2", ids);
    check(config.path("invertedIMU").isBoolean(), "Set invertedIMU in swervedrive.json");
    check(config.path("modules").equals(json.valueToTree(MODULES)), "Expected FL, FR, BL, BR");
    JsonNode controller = json.readTree(new File(directory, "controllerproperties.json"));
    for (String gain : List.of("p", "i", "d")) {
      number(controller, "/heading/" + gain);
    }
    File modules = new File(directory, "modules");
    for (String name : MODULES) {
      JsonNode module = json.readTree(new File(modules, name));
      checkDevice(module.path("drive"), "sparkmax_neo", ids);
      checkDevice(module.path("angle"), "sparkmax_neo", ids);
      checkDevice(module.path("encoder"), "cancoder", ids);
      check(module.at("/inverted/drive").isBoolean() && module.at("/inverted/angle").isBoolean()
          && module.path("absoluteEncoderInverted").isBoolean(), name + " needs inversion settings");
      check(Math.abs(number(module, "/absoluteEncoderOffset")) <= 360, name + " offset in degrees");
      double front = number(module, "/location/front");
      double left = number(module, "/location/left");
      check((name.startsWith("front") ? front > 0 : front < 0)
          && (name.contains("left") ? left > 0 : left < 0), name + " has an invalid location");
    }

    JsonNode physical = json.readTree(new File(modules, "physicalproperties.json"));
    JsonNode gains = json.readTree(new File(modules, "pidfproperties.json"));
    check(number(physical, "/conversionFactors/drive/diameter") > 0, "Wheel diameter in inches");
    for (String motor : List.of("drive", "angle")) {
      check(number(physical, "/conversionFactors/" + motor + "/gearRatio") > 0,
          "Invalid " + motor + " reduction");
      JsonNode amps = physical.at("/currentLimit/" + motor);
      check(amps.isInt() && amps.asInt() > 0, "Set " + motor + " current limit in amps");
      check(number(physical, "/rampRate/" + motor) >= 0, "Invalid " + motor + " ramp time");
      for (String gain : List.of("p", "i", "d")) {
        check(number(gains, "/" + motor + "/" + gain) >= 0, "Invalid " + motor + " gain");
      }
    }
    check(number(gains, "/angle/p") > 0, "Set steering P gain");
  }

  private static void checkDevice(JsonNode device, String type, Set<String> ids) {
    check(type.equals(device.path("type").asText()), "Expected " + type);
    JsonNode id = device.path("id");
    String bus = device.path("canbus").asText("");
    check(!type.equals("sparkmax_neo") || bus.isEmpty() || bus.equals("rio"),
        "SPARK MAX must be on the roboRIO CAN bus");
    String key = type + "/" + (bus.isEmpty() ? "rio" : bus) + "/" + id;
    check(id.isInt() && id.asInt() >= 0 && id.asInt() <= 62 && ids.add(key),
        "Invalid or duplicate " + type + " CAN ID " + id);
  }

  private static double number(JsonNode node, String path) {
    JsonNode value = node.at(path);
    check(value.isNumber() && Double.isFinite(value.asDouble()), "Set a number for " + path);
    return value.asDouble();
  }

  private static void check(boolean valid, String reason) {
    if (!valid) {
      throw new IllegalArgumentException(reason);
    }
  }
}
