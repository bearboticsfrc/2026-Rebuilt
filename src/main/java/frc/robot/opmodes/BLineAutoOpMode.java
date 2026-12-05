package frc.robot.opmodes;

import bline.field.BLineField;
import bline.field.FlippingUtil;
import bline.path.Path;
import frc.robot.Robot;
import frc.robot.auto.Auton;
import frc.robot.bearlib.util.AllianceFlipUtil;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Base class for BLine autonomous OpModes.
 *
 * <p>Lifecycle (WPILib OpModeRobot): the OpMode is constructed when it is selected on the driver
 * station, {@link #disabledPeriodic()} runs while disabled, {@link #start()} runs once on enable,
 * and {@link #end()} runs on disable or mode switch. A new instance is created for every selection,
 * so commands are built fresh in the constructor.
 *
 * <p>While disabled this seeds odometry with the alliance-flipped start of the first path (as the
 * old PathPlanner chooser logic did) and draws the routine's paths on the Field2d.
 */
public abstract class BLineAutoOpMode extends PeriodicOpMode {

  protected final Robot robot;
  protected final Auton auton;

  private final List<Path> paths;
  private final Command routine;
  private Command calibrateSlider;

  private Pose2d seededPose;

  /**
   * @param robot injected by OpModeRobot
   * @param pathNames path files (deploy/autos/paths) used by this routine, in driving order
   */
  protected BLineAutoOpMode(Robot robot, String... pathNames) {
    this.robot = robot;
    this.auton = robot.getAuton();
    this.paths = java.util.Arrays.stream(pathNames).map(Auton::loadPath).toList();
    this.routine = buildRoutine(paths);
  }

  /** Builds the routine from the loaded paths (same order as the constructor's path names). */
  protected abstract Command buildRoutine(List<Path> paths);

  @Override
  public void disabledPeriodic() {
    if (paths.isEmpty()) {
      return;
    }
    Pose2d start = flippedStartPose(paths.get(0));
    // Only reset when the selection or alliance changes, so vision can refine the pose afterwards.
    if (!start.equals(seededPose)) {
      seededPose = start;
      robot.getSwerve().resetPose(start);
      robot.setAutoStartPose(start);
      for (int i = 0; i < paths.size(); i++) {
        BLineField.drawPath(robot.getField2d(), "AutoPath" + i, flipped(paths.get(i)));
      }
    }
  }

  @Override
  public void start() {
    calibrateSlider = robot.getSlider().calibrateZero().andThen(robot.getSlider().retract());
    CommandScheduler.getInstance().schedule(calibrateSlider);
    CommandScheduler.getInstance().schedule(routine);
  }

  @Override
  public void end() {
    routine.cancel();
    if (calibrateSlider != null) {
      calibrateSlider.cancel();
    }
    Auton.clearPendingEvents();
  }

  private static Path flipped(Path path) {
    return path.copy().setFlipped(AllianceFlipUtil.shouldFlip());
  }

  /** Start pose of the path as BLine will see it after its red-alliance flip. */
  private static Pose2d flippedStartPose(Path path) {
    Pose2d authored = path.getStartPose();
    return AllianceFlipUtil.shouldFlip() ? FlippingUtil.flipFieldPose(authored) : authored;
  }
}
