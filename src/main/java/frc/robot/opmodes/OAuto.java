package frc.robot.opmodes;

import bline.path.Path;
import frc.robot.Robot;
import frc.robot.auto.Auton;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.opmode.Autonomous;

/** "O" auto: two swipes on the O route, shooting after each. */
@Autonomous(name = "O", group = "BLine", description = "O swipe, shoot, O swipe 2, shoot")
public class OAuto extends BLineAutoOpMode {
  public OAuto(Robot robot) {
    super(robot, Auton.O_SWIPE, Auton.O_SWIPE_2);
  }

  @Override
  protected Command buildRoutine(List<Path> paths) {
    return auton.twoSwipeRoutine(paths.get(0), paths.get(1), 0.0).withName("O");
  }
}
