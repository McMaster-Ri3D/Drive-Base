package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import frc.robot.Constants.DriveConstants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class SwerveConfigTest {
  @TempDir Path directory;
  private final ObjectMapper json = new ObjectMapper();

  @BeforeEach
  void copySimConfig() throws IOException {
    Path source = SwerveConfig.configurationDirectory(true).toPath();
    try (var paths = Files.walk(source)) {
      for (Path file : paths.filter(Files::isRegularFile).toList()) {
        Path copy = directory.resolve(source.relativize(file));
        Files.createDirectories(copy.getParent());
        Files.copy(file, copy);
      }
    }
  }

  @Test
  void hardwareCannotFallBackToSimulation() throws IOException {
    if (DriveConstants.kHardwareVerified) {
      SwerveConfig.validate(SwerveConfig.configurationDirectory(false));
    } else {
      assertThrows(IllegalStateException.class, () -> SwerveConfig.configurationDirectory(false));
    }
  }

  @Test
  void unknownAngleIsDifferentFromZero() throws IOException {
    SwerveConfig.validate(directory.toFile());
    var file = directory.resolve("modules/frontleft.json").toFile();
    ObjectNode module = (ObjectNode) json.readTree(file);
    module.putNull("absoluteEncoderOffset");
    json.writeValue(file, module);
    var error = assertThrows(IllegalArgumentException.class,
        () -> SwerveConfig.validate(directory.toFile()));
    assertTrue(error.getMessage().contains("absoluteEncoderOffset"));
  }

  @Test
  void rejectsDuplicateSparkIds() throws IOException {
    var file = directory.resolve("modules/backright.json").toFile();
    var module = json.readTree(file);
    ((ObjectNode) module.path("angle")).put("id", module.at("/drive/id").asInt());
    json.writeValue(file, module);
    var error = assertThrows(IllegalArgumentException.class,
        () -> SwerveConfig.validate(directory.toFile()));
    assertTrue(error.getMessage().contains("duplicate"));
  }

  @Test
  void rejectsMissingCurrentLimit() throws IOException {
    var file = directory.resolve("modules/physicalproperties.json").toFile();
    var physical = json.readTree(file);
    ((ObjectNode) physical.path("currentLimit")).remove("drive");
    json.writeValue(file, physical);
    var error = assertThrows(IllegalArgumentException.class,
        () -> SwerveConfig.validate(directory.toFile()));
    assertTrue(error.getMessage().contains("current limit"));
  }
}
