package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.path.Path;
import java.io.File;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;

/** Verifies every BLine path file the autos use loads from the deploy directory and is valid. */
class BLinePathsTest {

  private static final File AUTOS_DIR = new File("src/main/deploy/autos");

  @ParameterizedTest
  @ValueSource(strings = {Auton.D_SWIPE, Auton.D_SWIPE_2, Auton.O_SWIPE, Auton.O_SWIPE_2})
  void pathLoadsAndIsValid(String name) {
    Path path = new Path(AUTOS_DIR, name);
    assertTrue(path.isValid(), name + " is not a valid BLine path");
    Pose2d start = path.getStartPose();
    assertTrue(start.getX() > 0 && start.getY() > 0, name + " start pose off field: " + start);
  }

  @ParameterizedTest
  @ValueSource(strings = {Auton.D_SWIPE, Auton.D_SWIPE_2, Auton.O_SWIPE, Auton.O_SWIPE_2})
  void onlyStartAndEndAreWaypoints(String name) {
    Path path = new Path(AUTOS_DIR, name);
    var elements = path.getPathElements();
    long waypoints = elements.stream().filter(e -> e instanceof Path.Waypoint).count();
    assertTrue(elements.getFirst() instanceof Path.Waypoint, name + " should start at a waypoint");
    assertTrue(elements.getLast() instanceof Path.Waypoint, name + " should end at a waypoint");
    assertEquals(2, waypoints, name + " intermediate points should be translation targets");
  }

  @ParameterizedTest
  @ValueSource(strings = {Auton.D_SWIPE, Auton.D_SWIPE_2, Auton.O_SWIPE, Auton.O_SWIPE_2})
  void pathHasIntakeEvent(String name) {
    Path path = new Path(AUTOS_DIR, name);
    long intakeEvents =
        path.getPathElements().stream()
            .filter(e -> e instanceof Path.EventTrigger t && t.libKey().equals(Auton.EVENT_INTAKE))
            .count();
    assertEquals(1, intakeEvents, name + " should trigger INTAKE once");
  }
}
