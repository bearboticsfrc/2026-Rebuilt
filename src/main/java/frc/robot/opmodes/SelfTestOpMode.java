package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

/**
 * Utility mode for the self test (formerly utilityInit/utilityExit). {@code SelfTest} binds its
 * triggers to {@code RobotState.isUtility()}; this just frees the mechanisms while it runs.
 */
@Utility(name = "Self Test", description = "Mechanism self test")
public class SelfTestOpMode extends PeriodicOpMode {

  private final Robot robot;

  public SelfTestOpMode(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    CommandScheduler.getInstance().cancelAll();
    robot.getTurret().removeDefaultCommand();
  }

  @Override
  public void end() {
    robot.configureDefaultCommands();
  }
}
