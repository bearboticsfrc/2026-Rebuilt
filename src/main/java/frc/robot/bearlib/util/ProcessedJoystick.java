package frc.robot.bearlib.util;

import java.util.function.Supplier;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.driverstation.Gamepad;

/**
 * Provides an interface for accessing input from a gamepad, with utility methods to retrieve
 * processed joystick axis data. The class works with any {@link CommandGamepad} (Xbox, PS4, PS5,
 * etc.), since 2027 gamepads share a unified axis layout, and applies a {@link ThrottleProfile} to
 * adjust the input values according to the current 'throttle' setting.
 */
public class ProcessedJoystick {

  /** The gamepad providing the joystick input. */
  private final Gamepad gamepad;

  /** Supplier function providing the current throttle profile. */
  private Supplier<ThrottleProfile> throttleProfileSupplier;

  /** The maximum velocity for scaling the throttle profile. */
  private final double maxVelocity;

  /**
   * Constructs a new {@code ProcessedJoystick} object.
   *
   * @param joystick The {@link CommandGamepad} from which joystick inputs are read.
   * @param throttleProfile A {@link Supplier} that provides the current {@link ThrottleProfile},
   *     determining how the input is scaled.
   * @param maxVelocity The maximum velocity used to scale the joystick input.
   */
  public ProcessedJoystick(
      CommandGamepad joystick, Supplier<ThrottleProfile> throttleProfile, double maxVelocity) {
    this.gamepad = joystick.getGamepad();
    this.throttleProfileSupplier = throttleProfile;
    this.maxVelocity = maxVelocity;
  }

  /**
   * Retrieves and processes the joystick input from the specified axis.
   *
   * <p>The input is scaled based on the throttle profile's maximum velocity. The raw joystick input
   * is multiplied by the throttle profile's max velocity and negated to align with expected
   * directional behavior.
   *
   * @param axis The {@link JoystickAxis} to read from the controller.
   * @return The processed input value, adjusted based on the current {@link ThrottleProfile}.
   */
  public double get(JoystickAxis axis) {
    return -(gamepad.getAxis(axis.getGamepadAxis())
        * throttleProfileSupplier.get().getMaxVelocity(maxVelocity));
  }

  /** Enum representing the joystick axes on a gamepad. */
  public enum JoystickAxis {
    /** Left Y-axis (up-down movement of the left joystick). */
    Ly(Gamepad.Axis.LEFT_Y),

    /** Left X-axis (left-right movement of the left joystick). */
    Lx(Gamepad.Axis.LEFT_X),

    /** Right Y-axis (up-down movement of the right joystick). */
    Ry(Gamepad.Axis.RIGHT_Y),

    /** Right X-axis (left-right movement of the right joystick). */
    Rx(Gamepad.Axis.RIGHT_X);

    private final Gamepad.Axis gamepadAxis;

    private JoystickAxis(Gamepad.Axis gamepadAxis) {
      this.gamepadAxis = gamepadAxis;
    }

    /**
     * Gets the corresponding WPILib gamepad axis.
     *
     * @return The gamepad axis.
     */
    public Gamepad.Axis getGamepadAxis() {
      return gamepadAxis;
    }
  }

  /** Enum for different throttle modes, representing the scaling factor for joystick input. */
  public enum ThrottleProfile {
    /** High-speed throttle mode, scaling input by 2. */
    TURBO(2),

    /** Normal throttle mode, scaling input by 1. */
    NORMAL(1),

    /** Low-speed throttle mode, scaling input by 0.25. */
    TURTLE(0.25);

    private final double maxVelocityMultiplier;

    private ThrottleProfile(double maxVelocityMultiplier) {
      this.maxVelocityMultiplier = maxVelocityMultiplier;
    }

    /**
     * Gets the maximum velocity multiplier for the velocity mode.
     *
     * @return The maximum velocity multiplier.
     */
    public double getMaxVelocityMultiplier() {
      return maxVelocityMultiplier;
    }

    /**
     * Gets the maximum velocity for the velocity mode.
     *
     * @param maxVelocity The maximum velocity to scale from.
     * @return The maximum velocity.
     */
    public double getMaxVelocity(double maxVelocity) {
      return maxVelocity * getMaxVelocityMultiplier();
    }
  }
}
