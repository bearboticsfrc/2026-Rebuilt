package frc.robot.epilogue;

import java.util.Map;
import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.telemetry.TelemetryTable;

// Keep @SuppressWarnings ABOVE @CustomLoggerFor: the 2027 alpha-8 Epilogue processor reads the
// "value" of every class annotation, so a later @SuppressWarnings overwrites the logger target
// and crashes the build with a ClassCastException.
@SuppressWarnings({"rawtypes", "unchecked"})
@CustomLoggerFor(Map.class)
public class MapLogger extends ClassSpecificLogger<Map> {
  public MapLogger() {
    super(Map.class);
  }

  @Override
  protected void update(TelemetryTable table, Map map) {
    for (Map.Entry<String, Pose2d> entry : ((Map<String, Pose2d>) map).entrySet()) {
      table.log(entry.getKey(), entry.getValue(), Pose2d.struct);
    }
  }
}
