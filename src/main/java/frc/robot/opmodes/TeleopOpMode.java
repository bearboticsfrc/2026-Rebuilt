package frc.robot.opmodes;

import frc.robot.auto.Auton;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Driver-controlled teleop. Driving and the turret run as subsystem default commands configured in
 * {@code Robot}, so this only clears anything left over from autonomous (formerly teleopInit).
 */
@Teleop(name = "Teleop", description = "Driver control")
public class TeleopOpMode extends PeriodicOpMode {

  @Override
  public void start() {
    CommandScheduler.getInstance().cancelAll();
    Auton.clearPendingEvents();
  }
}
