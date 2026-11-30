package frc.robot.subsystems.turret;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.bearlib.Mechanism;
import frc.robot.bearlib.util.AllianceFlipUtil;
import frc.robot.rebuilt.CAN;
import frc.robot.subsystems.shooter.DynamicShootingCalculator;
import frc.robot.test.SelfTestable;
import java.util.function.Supplier;
import lombok.Getter;
import lombok.Setter;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.TunableTable;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public class Turret extends Mechanism implements ComplexTunable, SelfTestable {

  private MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0);
  private PositionVoltage positionVoltage = new PositionVoltage(0);
  private PositionVoltage positionHold = new PositionVoltage(0).withSlot(1);

  @Getter private double currentLimit = 44;
  @Getter private double torqueCurrentLimit = 400;

  @Getter private double gearRatio = 10.44;

  @Getter public Angle minRotations = Rotations.of(-.69);
  @Getter public Angle maxRotations = Rotations.of(.5);

  @Getter public boolean attached = true;

  @Logged @Getter @Setter boolean springZone = false;

  @Logged private boolean selfTestPassed = false;

  private static final double SELF_TEST_VARIANCE_THRESHOLD = 0.01;

  private DCMotorSim motorSimModel;

  private Voltage kV = Volts.of(10);

  private static final double LARGE_JUMP_THRESHOLD = 0.2;

  public Turret() {
    super("Turret", CAN.TURRET, new CANBus(CAN.NAME));

    // 🎯 PID & Feedforward Slots
    // • kP = 70 (Notes: 72 = 5° error, 180 = 2° error, 360 = 1° error. If you increase P, also
    // increase D)
    // • kD = 3 (Notes: Start with D = P / 100, increase until oscillation stops)
    // • kS = 0.6 (Notes: Start with 0.4. Tune up if mechanism stalls at the end of its move)
    // • kV = 1.25 (Notes: Formula is 0.124 x 4.34 = 0.54 V/mechanism-RPS. Note that this is not
    // used in PositionVoltage control)
    // • Global Volts Variable: kV = Volts.of(10.0) (Notes: Consider zeroing this OR zeroing
    // Slot0.kV and using only this)
    // Slot 1 (Alternative/Secondary Control)
    // notes the big gemini made for me.

    neutralMode(NeutralModeValue.Brake);
    inverted(InvertedValue.Clockwise_Positive);
    kP(70);
    kD(3);
    kA(0.05);
    kS(.6);
    kV(1.25);
    kP1(150);
    kD1(12);
    kA1(0);
    kS1(0);
    kV1(0);
    rotorToSensorRatio(1.0);
    sensorToMechanismRatio(gearRatio);
    supplyCurrentLimit(80);
    statorCurrentLimit(80);
    peakForwardTorqueCurrent(120);
    peakReverseTorqueCurrent(-120);
    forwardSoftLimit(.45);
    reverseSoftLimit(-.65);
    addConfig();
    motionMagicCruiseVelocity(3.0);
    motionMagicAcceleration(20);
    motionMagicJerk(0);
    motor.setPosition(0);

    addConfig();

    optimizeCAN();

    if (Robot.isSimulation()) {
      motorSimModel =
          simulationInitKrakenX44(motor, gearRatio, 0.025, ChassisReference.Clockwise_Positive);
    }

    Tunables.publish(getName(), this);

    System.out.println(getName() + " Subsystem Initialized");
  }

  /** Simulation periodic. */
  @Override
  public void simulationPeriodic() {
    super.simulationPeriodic(motor, gearRatio, motorSimModel);
  }

  /**
   * Converts degree setpoint to valid one within soft limits.
   *
   * @param targetAngle The setpoint angle.
   */
  private Angle wrapDegreesToSoftLimits(Angle targetAngle) {
    Angle currentAngle = getAngle();

    int nMin = (int) Math.ceil(minRotations.minus(targetAngle).in(Degrees) / 360.0);
    int nMax = (int) Math.floor(maxRotations.minus(targetAngle).in(Degrees) / 360.0);

    if (nMin <= nMax) {
      int nClosest = (int) Math.round((currentAngle.minus(targetAngle).in(Degrees)) / 360.0);
      int n =
          Math.max(nMin, Math.min(nClosest, nMax)); // clamp the closest candidate to allowed range
      return Degrees.of(targetAngle.in(Degrees) + n * 360.0);
    } else {
      double toMin = Math.abs(currentAngle.minus(minRotations).in(Degrees));
      double toMax = Math.abs(currentAngle.minus(maxRotations).in(Degrees));
      return (toMin < toMax) ? minRotations : maxRotations;
    }
  }

  /** Publishes the turret's tunable values under the "Turret" table. */
  @Override
  public void publishTunable(TunableTable table) {
    table.publishDouble(
        "VelocityFeedforwardVolts", () -> kV.in(Volts), value -> kV = Volts.of(value));
  }

  protected String getCurrentCommandName() {
    Command currentCommand = this.getCurrentCommand();
    if (currentCommand != null) {
      return currentCommand.getName();
    }

    return "none";
  }

  /** The motor position in degrees */
  @Logged
  public double getPositionDegrees() {
    return motorPosition.getValue().in(Degrees);
  }

  /** The setpoint measure in rotations. */
  @Logged(name = "setpointRotations")
  public double getSetpointRotations() {
    return setpoint.getValueAsDouble();
  }

  /** The motion magic setpoint measure in rotations. */
  @Logged(name = "motionMagicSetpointRotations")
  public double getMotionMagicSetpointRotations() {
    return motionMagicVoltage.Position;
  }

  /** The position voltage measure in rotations. */
  @Logged(name = "positionVoltageSetpointRotations")
  public double getPositionVoltageSetpointRotations() {
    return positionVoltage.Position;
  }

  /** The position hold setpoint measure in rotations. */
  @Logged(name = "positionHoldSetpointRotations")
  public double getPositionHoldSetpointRotations() {
    return positionHold.Position;
  }

  /** Stops the turret. */
  public Command stop() {
    return runOnce(() -> motor.stopMotor()).withName(this.getName() + ".Stop");
  }

  /**
   * Sets the turret to an angle using voltage control.
   *
   * @param angle The setpoint angle.
   */
  private void controlMotor(Angle angle) {
    motor.setControl(motionMagicVoltage.withPosition(wrapDegreesToSoftLimits(angle)));
  }

  /**
   * Sets the turret to an angle usinng voltge control with velocity feedforward.
   *
   * @param angle The setpoint angle.
   * @param velocity The velocity feedforward.
   */
  private void controlMotor(Angle angle, AngularVelocity velocity) {
    Angle target = wrapDegreesToSoftLimits(angle);
    double errorRotations = Math.abs(motorPosition.getValue().minus(target).in(Rotations));
    Voltage velocityFeedForward = kV.times(velocity.in(RotationsPerSecond));

    if (errorRotations > LARGE_JUMP_THRESHOLD) {
      motor.setControl(motionMagicVoltage.withPosition(target));
    }

    if (getPositionDegrees() < 36 & getPositionDegrees() > 0 || getPositionDegrees() < -225) {
      // add 3.04 lbs force consideration to feedforward. range 0.065 - 0.139.
      setSpringZone(true);
      motor.setControl(
          positionVoltage
              .withPosition(target)
              .withFeedForward(velocityFeedForward.plus(Volts.of(0.09))));
    } else {
      setSpringZone(false);
      motor.setControl(positionVoltage.withPosition(target).withFeedForward(velocityFeedForward));
    }
  }

  /**
   * Sets the turret angle.
   *
   * @param angle The setpoint angle.
   */
  public Command setAngle(Angle angle) {
    return run(() -> controlMotor(angle)).withName(this.getName() + ".SetAngle");
  }

  /**
   * Sets the turret angle.
   *
   * @param angle The setpoint angle.
   */
  public Command setAngle(Supplier<Angle> angle) {
    return run(() -> controlMotor(angle.get())).withName(this.getName() + ".SetAngleSupplier");
  }

  /**
   * Sets the turret angle
   *
   * @param angle The turret angle.
   * @param velocity velocity feedforward.
   */
  public Command setAngle(Supplier<Angle> angle, Supplier<AngularVelocity> velocity) {
    return run(() -> controlMotor(angle.get(), velocity.get()))
        .withName(this.getName() + ".SetAngleSupplierWithVelocity");
  }

  /**
   * The angle from the turret to another location.
   *
   * @param position The other location coordinates.
   */
  public Angle getAngleTo(Translation2d position) {
    return (AllianceFlipUtil.apply(
            position
                .minus(RobotState.getInstance().getRobotPose().getTranslation())
                .getAngle()
                .get())
        .getMeasure()
        .minus(
            AllianceFlipUtil.apply(RobotState.getInstance().getRobotPose().getRotation())
                .getMeasure()));
  }

  /** The targeted position of the turret. */
  @Logged
  public Translation2d getTargetedHubPosition() {
    Transform2d targetTransform =
        new Transform2d(
            new Translation2d(RobotState.getInstance().getLookaheadDistanceToHub(), 0.0),
            Rotation2d.ZERO);

    Pose2d turretPose =
        DynamicShootingCalculator.getInstance()
            .getLookaheadPose()
            .transformBy(new Transform2d(0, 0, new Rotation2d(getAngle())));

    Translation2d targetPos = turretPose.transformBy(targetTransform).getTranslation();
    return targetPos;
  }

  /**
   * Signals whether the turret is at a certain setpoint.
   *
   * @param target The setpoint angle.
   */
  public boolean isNearTarget(Angle target) {
    return getAngle().isNear(target, SELF_TEST_VARIANCE_THRESHOLD);
  }

  /**
   * Self tests the turret.
   *
   * @param target The setpoint target.
   * @param ntKey The NT key.
   */
  private Command selfTestAt(Angle target, String ntKey) {
    return Commands.runOnce(
            () -> {
              var nt = NetworkTableInstance.getDefault();
              nt.getEntry(ntKey + "/message").setString("Running...");
              nt.getEntry(ntKey + "/passed").unpublish();
            })
        .andThen(setAngle(() -> target, () -> RadiansPerSecond.of(0.1)))
        .withTimeout(2.0)
        .andThen(
            runOnce(() -> {
              selfTestPassed = isNearTarget(target);
              String result =
                  (selfTestPassed ? "PASS" : "FAIL")
                      + ": "
                      + String.format("%.2f", getAngle().in(Degrees))
                      + " Deg (target "
                      + String.format("%.2f", target.in(Degrees))
                      + " Deg)";
              var nt = NetworkTableInstance.getDefault();
              nt.getEntry(ntKey + "/passed").setBoolean(selfTestPassed);
              nt.getEntry(ntKey + "/message").setString(result);
            }))
        .andThen(setAngle(() -> Rotations.of(0)).withTimeout(1.0))
        .finallyDo(() -> motor.stopMotor());
  }

  /** Self tests slowly. */
  @Override
  public Command selfTestSlow() {
    return selfTestAt(Rotations.of(0.1), "Robot/Tests/turret/slow")
        .withName(getName() + ".SelfTestSlow");
  }

  /** Self tests at normal speed. */
  @Override
  public Command selfTestFast() {
    return selfTestAt(Rotations.of(.25), "Robot/Tests/turret/fast")
        .withName(getName() + ".SelfTestFast");
  }
}
