// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.auto.Auton;
import frc.robot.bearlib.fms.AllianceColor;
import frc.robot.bearlib.util.AllianceFlipUtil;
import frc.robot.bearlib.util.TunableNumber;
import frc.robot.rebuilt.HubTracker;
import frc.robot.rebuilt.Pilot;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.drive.DriveTelemetry;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.intake.IntakeState;
import frc.robot.subsystems.intake.Rollers;
import frc.robot.subsystems.intake.Slider;
import frc.robot.subsystems.shooter.DynamicShootingCalculator;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.FlywheelState;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.HoodState;
import frc.robot.subsystems.spindexer.Kicker;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerState;
import frc.robot.subsystems.turret.Turret;
import frc.robot.test.SelfTest;
import frc.robot.vision.VisionConstants;
import frc.robot.vision.VisionSystem;
import java.util.Arrays;
import java.util.function.Supplier;
import lombok.Getter;
import lombok.Setter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Importance;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.Telemetry;

/**
 * Robot container. Uses WPILib's OpModeRobot: autonomous, teleop and utility behavior live in the
 * annotated OpModes in {@code frc.robot.opmodes}, which the driver station lists for selection.
 */
public class Robot extends OpModeRobot {

  private static Robot instance = null;

  public static Robot get() {
    if (instance == null)
      throw new RuntimeException("Trying to access Robot static get before initialized.");
    return instance;
  }

  private final Importance MINIMUM_IMPORTANCE = Importance.DEBUG;

  private final HubTracker tracker;

  @Logged private final Rollers rollers;

  @Logged @Getter private final Slider slider;

  @Logged private final Spindexer spindexer;

  @Logged private final Kicker kicker;

  @Logged @Getter private final Turret turret;

  @Logged @Getter public final VisionSystem vision;

  @Logged private final CommandSwerveDrivetrain drivetrain;

  @Logged private final Flywheel flywheel;

  @Logged private final Hood hood;

  @Logged private DynamicShootingCalculator calculator;

  @Logged private RobotState robotState = RobotState.getInstance();

  @Getter public Field2d field2d = new Field2d();

  @Logged private final IntakeState intakeState;

  @Logged private final FlywheelState flywheelState;

  @Logged private final SpindexerState spindexerState;

  @Logged private final HoodState hoodState;

  @Logged private final TunableNumber rpm = new TunableNumber("RPM", 900, () -> getTuningMode());

  @Logged
  private final TunableNumber rotations = new TunableNumber("ROTS", 0.0, () -> getTuningMode());

  @Getter private final Auton auton;

  @Logged(name = "Auto Start Pose", importance = Importance.CRITICAL)
  @Setter
  private Pose2d autoStartPose;

  private double MaxSpeed =
      TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed

  private double MaxAngularRate =
      RotationsPerSecond.of(0.75)
          .in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric()
          .withDeadband(MaxSpeed * 0.1)
          .withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
          .withDriveRequestType(
              DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

  private final DriveTelemetry driveTelemetry = new DriveTelemetry();

  private final SelfTest selfTest;

  public Robot() {
    instance = this;

    tracker = new HubTracker();
    rollers = new Rollers();
    slider = new Slider();
    spindexer = new Spindexer();
    kicker = new Kicker();
    turret = new Turret();
    drivetrain = TunerConstants.createDrivetrain();
    flywheel = new Flywheel();
    hood = new Hood();

    calculator = DynamicShootingCalculator.getInstance();

    vision =
        new VisionSystem(
            Arrays.asList(
                VisionConstants.REAR_CAMERA,
                VisionConstants.LEFT_CAMERA,
                VisionConstants.RIGHT_CAMERA),
            false,
            drivetrain,
            () -> turret.getPositionDegrees(),
            () -> drivetrain.getState().Velocity.omega);

    System.out.println("All subsystems Initialized");

    selfTest = new SelfTest(rollers, flywheel, hood, spindexer, kicker, turret, slider, drivetrain);

    flywheelState = new FlywheelState(flywheel, rpm);

    spindexerState = new SpindexerState(kicker, spindexer, flywheelState);

    intakeState = new IntakeState(slider, rollers);

    hoodState = new HoodState(hood, rotations);

    auton =
        new Auton(
            drivetrain, flywheelState, spindexerState, intakeState, hoodState, this::getTuningMode);

    configureLogging();
    selfTest.bindTriggers();
    configureDefaultCommands();
  }

  //
  // INITIALIZATION AND CONFIG.
  //

  public void setupSmartDashboardData() {
    Telemetry.log("Field2d", field2d);
  }

  public void configureLogging() {
    DataLogManager.start("", "", 0.1);
    DriverStation.startDataLog(DataLogManager.getLog());

    Epilogue.configure(config -> config.minimumImportance = this.MINIMUM_IMPORTANCE);

    // Epilogue.bind() only accepts TimedRobot; on OpModeRobot run the generated logger ourselves.
    var epilogueConfig = Epilogue.getConfig();
    double loggingPeriod =
        epilogueConfig.loggingPeriod != null
            ? epilogueConfig.loggingPeriod.in(Seconds)
            : getPeriod();
    addPeriodic(() -> Epilogue.update(this), loggingPeriod);
  }

  public void configureDefaultCommands() {

    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(
            () ->
                drive
                    .withVelocityX(
                        Pilot.getLeftY()
                            * getMaxLinearVelocity()
                                .get()) // Drive forward with negative Y (forward)
                    .withVelocityY(
                        Pilot.getLeftX()
                            * getMaxLinearVelocity().get()) // Drive left with negative X (left)
                    .withRotationalRate(
                        Pilot.getRightX()
                            * getMaxAngularVelocity()
                                .get()) // Drive counterclockwise with negative X (left)
            ));

    drivetrain.registerTelemetry(driveTelemetry::telemeterize);

    turret.setDefaultCommand(getTurretCommand());
  }

  //
  // PERIODIC
  //

  @Override
  public void robotPeriodic() {
    MatchState.getAlliance().ifPresent(AllianceColor::setAllianceColor);
    drivetrain.updatePoses();
    CommandScheduler.getInstance().run();
    DynamicShootingCalculator.getInstance().clearLaunchingParameters();
    field2d.setRobotPose(drivetrain.getPose());
    auton.updateTunables();
    setupSmartDashboardData();
  }

  //
  // DRIVE
  //

  public CommandSwerveDrivetrain getSwerve() {
    return drivetrain;
  }

  /** Limit linear velocity in reference to distance from the hub. */
  public Supplier<Double> getMaxLinearVelocity() {
    return () -> (robotState.isShooting()) ? 0.5 : MaxSpeed - 0.5;
  }

  /** Limit Angular velocity. */
  public Supplier<Double> getMaxAngularVelocity() {
    return () ->
        (robotState.isShooting())
            ? RotationsPerSecond.of(0.25).in(RadiansPerSecond)
            : MaxAngularRate;
  }

  public Pose2d getPoseToResetTo() {

    Pose2d resetPose = AllianceFlipUtil.apply(new Pose2d(3.5, 4, new Rotation2d()));
    if (!RobotState.getInstance().isInAllianceZone()) {
      resetPose = AllianceFlipUtil.apply(new Pose2d(8.3, 4, new Rotation2d()));
    }
    return AllianceFlipUtil.apply(resetPose);
  }

  //
  // DRIVER STATION.
  //

  public HubTracker getTracker() {
    return tracker;
  }

  @Logged
  public double getMatchTime() {
    return MatchState.getMatchTime();
  }

  public boolean getTuningMode() {
    return true;
  }

  private Command getTurretCommand() {
    return turret
        .setAngle(
            () -> Radians.of(calculator.getParameters().turretAngle().getMeasure().in(Radians)),
            () -> calculator.getParameters().turretVelocity())
        .withName("TurretCommand");
  }
}
