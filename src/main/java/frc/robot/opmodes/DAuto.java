package frc.robot.opmodes;

import bline.path.Path;
import frc.robot.Robot;
import frc.robot.auto.Auton;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.opmode.Autonomous;

/** "D" auto: two swipes on the D route, shooting after each. */
@Autonomous(name = "D", group = "BLine", description = "D swipe, shoot, D swipe 2, shoot")
public class DAuto extends BLineAutoOpMode {
  public DAuto(Robot robot) {
    super(robot, Auton.D_SWIPE, Auton.D_SWIPE_2);
  }

  @Override
  protected Command buildRoutine(List<Path> paths) {
    return auton.twoSwipeRoutine(paths.get(0), paths.get(1), 0.0).withName("D");
  }
}
