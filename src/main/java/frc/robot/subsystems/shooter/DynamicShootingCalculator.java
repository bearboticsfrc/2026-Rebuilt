package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.robot.RobotState;
import frc.robot.rebuilt.Field;
import lombok.Getter;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;

public class DynamicShootingCalculator {
  private static DynamicShootingCalculator instance;

  public static final Transform2d turretToRobot =
      new Transform2d(Inches.of(-6.25), Inches.of(-6.25), new Rotation2d());

  private Translation2d lastTarget = Field.getMyHub();

  @Logged public Rotation2d turretAngle = new Rotation2d();

  @Logged @Getter public Pose2d lookaheadPose = new Pose2d();

  private AngularVelocity turretVelocity = RadiansPerSecond.of(0);

  private ChassisVelocities filteredVel = new ChassisVelocities();

  private static final double VELOCITY_FILTER_ALPHA = 0.1; // tune: lower = smoother

  public static DynamicShootingCalculator getInstance() {
    if (instance == null) instance = new DynamicShootingCalculator();
    return instance;
  }

  public record LaunchingParameters(
      boolean isValid,
      Rotation2d turretAngle,
      AngularVelocity turretVelocity,
      double hoodAngle,
      double flywheelVelocity) {}

  // Cache parameters
  private LaunchingParameters latestParameters = null;

  private static final double minDistance;

  private static final double maxDistance;

  private static final InterpolatingDoubleTreeMap flywheelSpeedMap =
      new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap hoodAngleMap = new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap timeOfFlightMap =
      new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap passFlywheelSpeedMap =
      new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap passHoodAngleMap =
      new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap passTimeOfFlightMap =
      new InterpolatingDoubleTreeMap();

  static {
    maxDistance = 20;
    minDistance = 2.0;

    /* Values for shooting */

    flywheelSpeedMap.put(0.915, 1500.0);

    flywheelSpeedMap.put(1.5, 1900.0);
    flywheelSpeedMap.put(2.0, 2200.0);

    hoodAngleMap.put(4.2, 0.0);

    timeOfFlightMap.put(2.0, 0.88);
    timeOfFlightMap.put(2.498, .93);
    timeOfFlightMap.put(3.01, 1.15);
    timeOfFlightMap.put(3.65, 1.25);
    timeOfFlightMap.put(4.0, 1.35);
    timeOfFlightMap.put(4.2, 1.55);

    /* Values for passing */

    passFlywheelSpeedMap.put(1.0, 900.0);
    passFlywheelSpeedMap.put(2.0, 900.0);
    passFlywheelSpeedMap.put(3.0, 900.0);
    passFlywheelSpeedMap.put(7.2, 1500.0);
    passFlywheelSpeedMap.put(8.7, 2000.0);
    passFlywheelSpeedMap.put(11.8, 2500.0);
    passFlywheelSpeedMap.put(14.5, 3000.0);

    passHoodAngleMap.put(4.7, 0.0);
    passHoodAngleMap.put(7.2, 0.0);
    passHoodAngleMap.put(8.7, 0.0);
    passHoodAngleMap.put(11.8, 0.0);
    passHoodAngleMap.put(14.5, 0.0);

    passTimeOfFlightMap.put(4.7, 1.0);
    passTimeOfFlightMap.put(14.5, 1.0);
  }

  public void clearLaunchingParameters() {
    latestParameters = null;
  }

  public LaunchingParameters getParameters() {
    if (latestParameters != null) {
      return latestParameters;
    }

    // --- Pose estimation with latency compensation ---
    Pose2d currentPose = RobotState.getInstance().robotPose;
    ChassisVelocities robotRelVel = RobotState.getInstance().robotVelocity;
    ChassisVelocities rawVel = RobotState.getInstance().getFieldVelocity();

    if (RobotState.getInstance().isShooting()) {
      filteredVel =
          new ChassisVelocities(
              filteredVel.vx + VELOCITY_FILTER_ALPHA * (rawVel.vx - filteredVel.vx),
              filteredVel.vy + VELOCITY_FILTER_ALPHA * (rawVel.vy - filteredVel.vy),
              rawVel.omega);
    } else {
      filteredVel = new ChassisVelocities(0, 0, rawVel.omega);
    }
    ChassisVelocities fieldVel = filteredVel;

    final double PHASE_DELAY_S = 0.03;
    Pose2d estimatedPose =
        currentPose.plus(
            new Twist2d(
                    robotRelVel.vx * PHASE_DELAY_S,
                    robotRelVel.vy * PHASE_DELAY_S,
                    robotRelVel.omega * PHASE_DELAY_S)
                .exp());

    // --- Turret pose in field frame ---
    Pose2d turretPose = estimatedPose.transformBy(turretToRobot);

    // --- Field-frame turret velocity (robot translation + rotation contribution) ---
    double robotAngle = estimatedPose.getRotation().getRadians();

    // --- Target selection ---
    Translation2d target = selectTarget();

    // --- Iterative lookahead: converge on self-consistent (distance, timeOfFlight) ---
    double lookaheadDistance = target.getDistance(turretPose.getTranslation());
    lookaheadPose = turretPose;

    final int MAX_ITERATIONS = 10;
    final double CONVERGENCE_THRESHOLD_M = 0.001;

    for (int i = 0; i < MAX_ITERATIONS; i++) {
      double timeOfFlight = getTOFMap().get(lookaheadDistance);

      // Propagate turret position and robot heading over timeOfFlight
      double propagatedAngle = robotAngle + fieldVel.omega * timeOfFlight / 2.0;

      double rx_avg =
          turretToRobot.getX() * Math.cos(propagatedAngle)
              - turretToRobot.getY() * Math.sin(propagatedAngle);
      double ry_avg =
          turretToRobot.getX() * Math.sin(propagatedAngle)
              + turretToRobot.getY() * Math.cos(propagatedAngle);
      double velX = fieldVel.vx - fieldVel.omega * ry_avg;
      double velY = fieldVel.vy + fieldVel.omega * rx_avg;

      double finalAngle =
          robotAngle + turretToRobot.getRotation().getRadians(); // + fieldVel.omega * timeOfFlight;

      lookaheadPose =
          new Pose2d(
              turretPose
                  .getTranslation()
                  .plus(new Translation2d(velX * timeOfFlight, velY * timeOfFlight)),
              new Rotation2d(finalAngle));

      double newDistance = target.getDistance(lookaheadPose.getTranslation());

      if (Math.abs(newDistance - lookaheadDistance) < CONVERGENCE_THRESHOLD_M) {
        lookaheadDistance = newDistance;

        break;
      }
      lookaheadDistance = newDistance;
    }
    // --- Turret angular velocity via finite difference, guarded against zone transitions ---
    boolean targetChanged = !target.equals(lastTarget);

    Translation2d turretToTargetVec = target.minus(lookaheadPose.getTranslation());
    double distanceToTarget = turretToTargetVec.getNorm();

    if (distanceToTarget > 0.1 && !targetChanged) {

      double ux = turretToTargetVec.getX() / distanceToTarget;
      double uy = turretToTargetVec.getY() / distanceToTarget;

      double finalPropagatedAngle =
          robotAngle + fieldVel.omega * getTOFMap().get(lookaheadDistance) / 2.0;

      double rx =
          turretToRobot.getX() * Math.cos(finalPropagatedAngle)
              - turretToRobot.getY() * Math.sin(finalPropagatedAngle);
      double ry =
          turretToRobot.getX() * Math.sin(finalPropagatedAngle)
              + turretToRobot.getY() * Math.cos(finalPropagatedAngle);
      double velX = fieldVel.vx - fieldVel.omega * ry;
      double velY = fieldVel.vy + fieldVel.omega * rx;
      double angleVelocity = (uy * velX - ux * velY) / distanceToTarget - fieldVel.omega;

      turretVelocity = RadiansPerSecond.of(angleVelocity);
    } else {
      turretVelocity = RadiansPerSecond.zero();
    }

    // --- Turret angle in robot frame at predicted pose ---

    turretAngle =
        target
            .minus(lookaheadPose.getTranslation())
            .getAngle()
            .get()
            .minus(lookaheadPose.getRotation());

    lastTarget = target;

    // --- Lookup shot parameters ---
    double hoodAngle = getHoodMap().get(lookaheadDistance);
    double flywheelVelocity = getFlywheelMap().get(lookaheadDistance);
    boolean inRange = lookaheadDistance >= minDistance && lookaheadDistance <= maxDistance;

    latestParameters =
        new LaunchingParameters(inRange, turretAngle, turretVelocity, hoodAngle, flywheelVelocity);
    return latestParameters;
  }

  private Translation2d selectTarget() {
    // RobotState state = RobotState.getInstance();
    // if (state.isInAllianceZone()) return Field.getMyHub();
    // if (state.isLeftNeutralZone()) return Field.getMyLeft();
    // if (state.isRightNeutralZone()) return Field.getMyRight();
    return Field.getMyHub();
  }

  private InterpolatingDoubleTreeMap getFlywheelMap() {
    // RobotState state = RobotState.getInstance();
    // return (!state.isInAllianceZone()) ? passFlywheelSpeedMap : flywheelSpeedMap;

    return flywheelSpeedMap;
  }

  private InterpolatingDoubleTreeMap getHoodMap() {
    // RobotState state = RobotState.getInstance();
    // return (!state.isInAllianceZone()) ? passHoodAngleMap : hoodAngleMap;

    return hoodAngleMap;
  }

  private InterpolatingDoubleTreeMap getTOFMap() {
    RobotState state = RobotState.getInstance();
    return (!state.isInAllianceZone()) ? passTimeOfFlightMap : timeOfFlightMap;
  }
}
