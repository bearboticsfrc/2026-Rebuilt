package frc.robot.auto;

import bline.commands.FollowPathV2;
import bline.field.FlippingUtil;
import bline.field.FlippingUtil.FieldSymmetry;
import bline.following.DriveType;
import bline.path.Path;
import frc.robot.bearlib.util.TunableNumber;
import frc.robot.rebuilt.Field;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.intake.IntakeState;
import frc.robot.subsystems.shooter.FlywheelState;
import frc.robot.subsystems.shooter.HoodState;
import frc.robot.subsystems.spindexer.SpindexerState;
import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.PIDController;
import org.wpilib.telemetry.Telemetry;

/**
 * BLine autonomous setup: path follower wiring, event triggers, and the command factories used by
 * the autonomous OpModes in {@code frc.robot.opmodes}.
 *
 * <p>Paths live in {@code src/main/deploy/autos/paths/*.json} with shared defaults in {@code
 * src/main/deploy/autos/config.json}. Edit them with the BLine 2027 beta editor.
 */
public class Auton {

  /** Path file names (without .json) in deploy/autos/paths. */
  public static final String D_SWIPE = "d-swipe";

  public static final String D_SWIPE_2 = "d-swipe-2";
  public static final String O_SWIPE = "o-swipe";
  public static final String O_SWIPE_2 = "o-swipe-2";

  /** Event keys used by {@code event_trigger} elements ("lib_key") in the path files. */
  public static final String EVENT_INTAKE = "INTAKE";

  public static final String EVENT_SHOOT = "SHOOT";
  public static final String EVENT_STOP_SHOOT = "STOPSHOOT";

  // Starting gains from the BLine tuning guide. Tune on the robot (tuning mode publishes these).
  private final TunableNumber translationP;
  private final TunableNumber rotationP;
  private final TunableNumber crossTrackP;

  private final PIDController translationPid;
  private final PIDController rotationPid;
  private final PIDController crossTrackPid;

  private final FollowPathV2.Builder pathBuilder;

  private final FlywheelState flywheelState;
  private final SpindexerState spindexerState;
  private final IntakeState intakeState;
  private final HoodState hoodState;

  public Auton(
      CommandSwerveDrivetrain drivetrain,
      FlywheelState flywheelState,
      SpindexerState spindexerState,
      IntakeState intakeState,
      HoodState hoodState,
      BooleanSupplier tuningMode) {

    this.flywheelState = flywheelState;
    this.spindexerState = spindexerState;
    this.intakeState = intakeState;
    this.hoodState = hoodState;

    // REBUILT is rotationally symmetric; match the field dimensions the rest of the code uses.
    FlippingUtil.symmetryType = FieldSymmetry.kRotational;
    FlippingUtil.fieldSizeX = Field.LENGTH;
    FlippingUtil.fieldSizeY = Field.WIDTH;

    translationP = new TunableNumber("BLine/TranslationP", 2.0, tuningMode);
    rotationP = new TunableNumber("BLine/RotationP", 1.0, tuningMode);
    crossTrackP = new TunableNumber("BLine/CrossTrackP", 0.2, tuningMode);

    translationPid = new PIDController(translationP.get(), 0, 0);
    rotationPid = new PIDController(rotationP.get(), 0, 0);
    crossTrackPid = new PIDController(crossTrackP.get(), 0, 0);

    pathBuilder =
        new FollowPathV2.Builder(
                DriveType.SWERVE,
                drivetrain,
                drivetrain::getPose,
                drivetrain::resetPose,
                drivetrain::getRobotRelativeVelocity,
                drivetrain::driveRobotRelative,
                translationPid,
                rotationPid,
                crossTrackPid)
            .withDefaultShouldFlip()
            .withTelemetry(Telemetry.getTable("BLine"));

    // Event triggers: path files reference these keys. Commands are scheduled by BLine on the
    // CommandScheduler and are not cancelled when the path ends.
    FollowPathV2.registerEventTrigger(EVENT_INTAKE, intakeCommand());
    FollowPathV2.registerEventTrigger(EVENT_SHOOT, shootCommand());
    FollowPathV2.registerEventTrigger(EVENT_STOP_SHOOT, stopShootCommand());
  }

  /** Applies tunable PID gains. Call periodically. */
  public void updateTunables() {
    TunableNumber.ifChanged(
        values -> {
          translationPid.setP(values[0]);
          rotationPid.setP(values[1]);
          crossTrackPid.setP(values[2]);
        },
        translationP,
        rotationP,
        crossTrackP);
  }

  /** Loads a path from deploy/autos/paths. Paths are loaded from disk on every call. */
  public static Path loadPath(String name) {
    return new Path(name);
  }

  /** Builds a follower command for the path, flipped for the red alliance. */
  public Command follow(Path path) {
    return pathBuilder.build(path);
  }

  /** Builds a follower command that first resets odometry to the (alliance-flipped) path start. */
  public Command followWithPoseReset(Path path) {
    return pathBuilder.build(path).withPoseReset();
  }

  /** Cancels BLine event commands that were reached but not yet dispatched. */
  public static void clearPendingEvents() {
    FollowPathV2.clearPendingEventTriggers();
  }

  //
  // ROUTINES (formerly PathPlanner .auto files)
  //

  /**
   * The two-swipe routine shared by the D and O autos: swipe, shoot for 7s, swipe again, shoot.
   *
   * @param delaySeconds wait before the first path (the "5" variants used 4 seconds)
   */
  public Command twoSwipeRoutine(Path first, Path second, double delaySeconds) {
    return Commands.sequence(
        Commands.waitSeconds(delaySeconds),
        followWithPoseReset(first),
        Commands.waitSeconds(0.1),
        shootCommand(),
        oscCommand(),
        Commands.waitSeconds(7.0),
        stopShootCommand(),
        follow(second),
        Commands.waitSeconds(0.1),
        shootCommand(),
        oscCommand());
  }

  //
  // MECHANISM COMMANDS (formerly PathPlanner named commands)
  //

  /** Sets flywheel state to shoot. Sets spindexer state to run. */
  public Command shootCommand() {
    return flywheelState
        .setState("Shoot")
        .andThen(Commands.waitSeconds(.65))
        .until(() -> flywheelState.shooterReady())
        .andThen(spindexerState.setState("Run"));
  }

  /** Sets intake state to intake. */
  public Command intakeCommand() {
    return intakeState.setState("Intake").alongWith(hoodState.setState("Ground"));
  }

  /** Sets the flywheel state to idle. Sets the spindexer state to idle. */
  public Command stopShootCommand() {
    return flywheelState.setState("Idle").alongWith(spindexerState.setState("Idle"));
  }

  /** Sets the intake state to rollers idle. Will leave slider extended. */
  public Command stopRollersCommand() {
    return intakeState.setState("Retract");
  }

  /** Oscillates the intake. */
  public Command oscCommand() {
    return intakeState.setState("Oscillate");
  }

  /** Sets the flywheel to idle (spin-up ramp). */
  public Command rampCommand() {
    return flywheelState.setState("Idle");
  }
}
