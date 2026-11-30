package frc.robot.rebuilt;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Notifier;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Time;

public class HubTracker {

  private static Optional<Alliance> autoWinner = getAutoWinner();

  private static final double HUBTRACKER_LOOP_PERIOD = 0.1;

  private Notifier notifier = new Notifier(this::publishTelemetry);

  public HubTracker() {
    notifier.startPeriodic(HUBTRACKER_LOOP_PERIOD);
  }

  public boolean hubStatus() {
    return isActive();
  }

  public double shiftTimeRemaining() {
    if (!isActive()) return -1;
    return timeRemainingInCurrentShift().orElse(Seconds.of(-1)).in(Seconds);
  }

  public double inactiveShiftTimeRemaining() {
    if (isActive()) return -1;
    return timeRemainingInCurrentShift().orElse(Seconds.of(-1)).in(Seconds);
  }

  public double timeUntilShiftInactive() {
    if (!isActive()) {
      return -1;
    }
    if (isActiveNext()) {
      return timeRemainingInNextShift().orElse(Seconds.of(-1)).in(Seconds);
    } else {
      return shiftTimeRemaining();
    }
  }

  public String shiftName() {
    return getCurrentShift().isEmpty() ? "Not Set" : getCurrentShift().get().toString();
  }

  public double getMatchTimeDouble() {
    return getMatchTime();
  }

  public String getAutoWinnerString() {
    return getAutoWinner().isPresent() ? getAutoWinner().get().toString() : "Not Set";
  }

  private final TunableBoolean blueWonAuto = Tunables.addBoolean("Testing/Blue Won Auto", false);
  private final TunableBoolean redWonAuto = Tunables.addBoolean("Testing/Red Won Auto", false);
  private final TunableBoolean overrideAutoWinner =
      Tunables.addBoolean("Testing/Override Auto Winner", false);

  public boolean inEndGame() {
    return getCurrentShift() == Optional.of(Shift.ENDGAME);
  }

  /**
   * Returns an {@link Optional} containing the current {@link Shift}. Will return {@link
   * Optional#empty()} if disabled or in between auto and teleop.
   */
  public static Optional<Shift> getCurrentShift() {
    double matchTime = getMatchTime();
    if (matchTime < 0) return Optional.empty();

    for (Shift shift : Shift.values()) {
      if (matchTime < shift.endTime) {
        return Optional.of(shift);
      }
    }
    return Optional.empty();
  }

  /**
   * Returns an {@link Optional} containing the current {@link Time} remaining in the current shift.
   * Will return {@link Optional#empty()} if disabled or in between auto and teleop.
   */
  public static Optional<Time> timeRemainingInCurrentShift() {
    return getCurrentShift().map(shift -> Seconds.of(shift.endTime - getMatchTime()));
  }

  public static Optional<Time> timeRemainingInNextShift() {
    return getNextShift().map(shift -> Seconds.of(shift.endTime - getMatchTime()));
  }

  /**
   * Returns an {@link Optional} containing the next {@link Shift}. Will return {@link
   * Optional#empty()} if disabled or in between auto and teleop.
   */
  public static Optional<Shift> getNextShift() {
    double matchTime = getMatchTime();

    for (Shift shift : Shift.values()) {
      if (matchTime < shift.startTime) {
        return Optional.of(shift);
      }
    }
    return Optional.empty();
  }

  /**
   * Returns whether the hub is active during the specified {@link Shift} for the specified {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActive(Alliance alliance, Shift shift) {
    switch (shift.activeType) {
      case BOTH:
        return true;
      case AUTO_WINNER:
        return autoWinner.isPresent() && autoWinner.get() == alliance;
      case AUTO_LOSER:
        return autoWinner.isPresent() && autoWinner.get() != alliance;
      default:
        return false;
    }
  }

  /**
   * Returns whether the hub is active during the current {@link Shift} for the specified {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActive(Alliance alliance) {
    Optional<Shift> currentShift = getCurrentShift();
    return currentShift.isPresent() && isActive(alliance, currentShift.get());
  }

  /**
   * Returns whether the hub is active during the specified {@link Shift} for the robot's {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActive(Shift shift) {
    Optional<Alliance> alliance = MatchState.getAlliance();
    return alliance.isPresent() && isActive(alliance.get(), shift);
  }

  /**
   * Returns whether the hub is active during the current {@link Shift} for the robot's {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActive() {
    Optional<Shift> currentShift = getCurrentShift();
    Optional<Alliance> alliance = MatchState.getAlliance();
    return currentShift.isPresent()
        && alliance.isPresent()
        && isActive(alliance.get(), currentShift.get());
  }

  /**
   * Returns whether the hub is active for the next {@link Shift} for the specified {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActiveNext(Alliance alliance) {
    Optional<Shift> nextShift = getNextShift();
    return nextShift.isPresent() && isActive(alliance, nextShift.get());
  }

  /**
   * Returns whether the hub is active during the specified {@link Shift} for the specified {@link
   * Alliance}. Will return {@code false} if disabled or in between auto and teleop.
   */
  public static boolean isActiveNext() {
    Optional<Shift> nextShift = getNextShift();
    Optional<Alliance> alliance = MatchState.getAlliance();
    return nextShift.isPresent()
        && alliance.isPresent()
        && isActive(alliance.get(), nextShift.get());
  }

  /**
   * Returns the {@link Alliance} that won auto as specified by the FMS/Driver Station's game
   * specific message data. Will return {@link Optional#empty()} if no game message or alliance is
   * available.
   */
  public static Optional<Alliance> getAutoWinner() {
    if (MatchState.getGameData().isEmpty() || MatchState.getGameData().get().length() < 1) {
      return Optional.empty();
    }
    String msg = MatchState.getGameData().get();
    char msgChar = msg.length() > 0 ? msg.charAt(0) : ' ';
    switch (msgChar) {
      case 'B':
        return Optional.of(Alliance.BLUE);
      case 'R':
        return Optional.of(Alliance.RED);
      default:
        return Optional.empty();
    }
  }

  /**
   * Counts up from 0 to 160 seconds as match progresses. Returns -1 if not match isn't running or
   * if in between auto and teleop
   */
  public static double getMatchTime() {
    if (RobotState.isAutonomous()) {
      if (MatchState.getMatchTime() < 0) return MatchState.getMatchTime();
      return 20 - MatchState.getMatchTime();
    } else if (RobotState.isTeleop()) {
      if (MatchState.getMatchTime() < 0) return MatchState.getMatchTime();
      return 160 - MatchState.getMatchTime();
    }
    return -1;
  }

  /**
   * Represents an alliance shift.<br>
   *
   * <h4>Values:</h4>
   *
   * <ul>
   *   <li>{@link Shift#AUTO} (0-20 sec)
   *   <li>{@link Shift#TRANSITION} (20-30 sec)
   *   <li>{@link Shift#SHIFT_1} (30-55 sec)
   *   <li>{@link Shift#SHIFT_2} (55-80 sec)
   *   <li>{@link Shift#SHIFT_3} (80-105 sec)
   *   <li>{@link Shift#SHIFT_4} (105-130 sec)
   *   <li>{@link Shift#ENDGAME} (130-160 sec)
   * </ul>
   */
  public enum Shift {
    AUTO(0, 20, ActiveType.BOTH),
    TRANSITION(20, 30, ActiveType.BOTH),
    SHIFT_1(30, 55, ActiveType.AUTO_LOSER),
    SHIFT_2(55, 80, ActiveType.AUTO_WINNER),
    SHIFT_3(80, 105, ActiveType.AUTO_LOSER),
    SHIFT_4(105, 130, ActiveType.AUTO_WINNER),
    ENDGAME(130, 160, ActiveType.BOTH),
    ENDGAME_NULL_PROTECT(160, 160, ActiveType.BOTH);

    final int startTime;
    final int endTime;
    final ActiveType activeType;

    private Shift(int startTime, int endTime, ActiveType activeType) {
      this.startTime = startTime;
      this.endTime = endTime;
      this.activeType = activeType;
    }
  }

  private enum ActiveType {
    BOTH,
    AUTO_WINNER,
    AUTO_LOSER
  }

  public void publishTelemetry() {
    var t = Telemetry.getTable("Robot/tracker");
    t.log("hubStatus", hubStatus());
    t.log("In Endgame", inEndGame());
    t.log("Time Left in Active Shift", shiftTimeRemaining());
    t.log("Time Left in Inactive Shift", inactiveShiftTimeRemaining());
    t.log("Seconds until inactive", timeUntilShiftInactive());
    t.log("Shift", shiftName());
    t.log("Match Time", getMatchTimeDouble());
    t.log("Auto Winner", getAutoWinnerString());
  }
}
