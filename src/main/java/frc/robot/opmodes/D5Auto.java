package frc.robot.opmodes;

import bline.path.Path;
import frc.robot.Robot;
import frc.robot.auto.Auton;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.opmode.Autonomous;

/** "D5" auto: the D routine after a 4 second delay. */
@Autonomous(name = "D5", group = "BLine", description = "Wait 4s, then the D routine")
public class D5Auto extends BLineAutoOpMode {
  public D5Auto(Robot robot) {
    super(robot, Auton.D_SWIPE, Auton.D_SWIPE_2);
  }

  @Override
  protected Command buildRoutine(List<Path> paths) {
    return auton.twoSwipeRoutine(paths.get(0), paths.get(1), 4.0).withName("D5");
  }
}
