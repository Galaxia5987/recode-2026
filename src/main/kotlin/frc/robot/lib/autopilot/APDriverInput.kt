package frc.robot.lib.autopilot

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sign
import kotlin.math.sin
import org.wpilib.math.geometry.Translation2d

/**
 * How driver input is mixed into an Autopilot action.
 *
 * @property maxSpeed The driver speed, in m/s, that counts as full stick.
 * @property authority 0..1, how much the driver can take over at full stick. 1
 *   means full stick drives the robot purely by hand; 0.5 means full stick is
 *   an even mix of driver and Autopilot.
 */
data class APDriverConfig(val maxSpeed: Double, val authority: Double = 1.0) {
    init {
        require(maxSpeed > 0.0) { "maxSpeed must be positive" }
        require(authority in 0.0..1.0) { "authority must be in 0..1" }
    }
}

/**
 * Mixes a driver velocity into Autopilot's velocity.
 *
 * The mix weight grows with how hard the driver pushes the stick: no stick
 * leaves Autopilot alone, a light touch bends the path, full stick hands over
 * up to [APDriverConfig.authority] of the control.
 *
 * @param autopilot Autopilot's velocity, field relative, in m/s.
 * @param driver The driver's velocity, field relative (blue origin), in m/s.
 * @param config How much authority the driver has.
 * @return The mixed velocity, field relative, in m/s.
 */
fun blendDriverInput(
    autopilot: Translation2d,
    driver: Translation2d,
    config: APDriverConfig,
): Translation2d {
    val alpha = driverWeight(driver, config)
    return autopilot * (1.0 - alpha) + driver * alpha
}

/** The 0..1 weight that [blendDriverInput] gives the driver. */
fun driverWeight(driver: Translation2d, config: APDriverConfig): Double =
    (driver.norm / config.maxSpeed).coerceIn(0.0, 1.0) * config.authority

/**
 * Converts a driver's left stick into a field relative velocity in the blue
 * origin frame that Autopilot uses, with the same feel as
 * `DriveCommands.joystickDrive` (radial deadband, squared magnitude).
 *
 * @param forward Stick forward, -1..1 (away from the driver station).
 * @param left Stick left, -1..1.
 * @param maxSpeed Speed at full stick, in m/s.
 * @param isRed Whether we are on the red alliance (driver faces -X).
 * @param deadband Radial deadband, 0..1.
 * @return Field relative velocity, in m/s.
 */
fun joystickToFieldVelocity(
    forward: Double,
    left: Double,
    maxSpeed: Double,
    isRed: Boolean,
    deadband: Double = 0.1,
): Translation2d {
    val magnitude =
        applyDeadband(hypot(forward, left).coerceAtMost(1.0), deadband)
    if (magnitude == 0.0) return Translation2d.ZERO
    val angle = atan2(left, forward)
    val speed = magnitude * magnitude * maxSpeed
    val velocity = Translation2d(cos(angle) * speed, sin(angle) * speed)
    return if (isRed) -velocity else velocity
}

/**
 * Converts the driver's rotation stick into an angular velocity, with a
 * deadband and squared response.
 *
 * @return Angular velocity in rad/s, or 0 inside the deadband.
 */
fun joystickToOmega(
    stick: Double,
    maxOmega: Double,
    deadband: Double = 0.1,
): Double {
    val value = applyDeadband(stick.coerceIn(-1.0, 1.0), deadband)
    return sign(value) * value * value * maxOmega
}

/** Rescales [value] so [deadband]..1 maps to 0..1, keeping its sign. */
fun applyDeadband(value: Double, deadband: Double): Double =
    if (abs(value) <= deadband) 0.0
    else sign(value) * (abs(value) - deadband) / (1.0 - deadband)
