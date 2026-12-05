package frc.robot.opmodes;

import bline.path.Path;
import frc.robot.Robot;
import frc.robot.auto.Auton;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.opmode.Autonomous;

/** "O5" auto: the O routine after a 4 second delay. */
@Autonomous(name = "O5", group = "BLine", description = "Wait 4s, then the O routine")
public class O5Auto extends BLineAutoOpMode {
  public O5Auto(Robot robot) {
    super(robot, Auton.O_SWIPE, Auton.O_SWIPE_2);
  }

  @Override
  protected Command buildRoutine(List<Path> paths) {
    return auton.twoSwipeRoutine(paths.get(0), paths.get(1), 4.0).withName("O5");
  }
}
