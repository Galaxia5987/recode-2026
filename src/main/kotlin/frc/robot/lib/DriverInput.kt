package frc.robot.lib

import frc.robot.drive
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.wpilib.driverstation.RobotState
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.math.util.MathUtil

/**
 * The driver's requested velocities, shaped once and shared by every command
 * that drives from the sticks (teleop drive, assisted alignment, ...).
 *
 * Bind the raw axes with [bind] from RobotContainer, then read
 * [fieldVelocities].
 */
object DriverInput {
    private const val DEADBAND = 0.1

    private var x: () -> Double = { 0.0 }
    private var y: () -> Double = { 0.0 }
    private var omega: () -> Double = { 0.0 }

    /**
     * Raw axes in the driver's perspective, -1..1: +x away from the driver, +y
     * to the driver's left, +omega counterclockwise.
     */
    fun bind(x: () -> Double, y: () -> Double, omega: () -> Double) {
        this.x = x
        this.y = y
        this.omega = omega
    }

    /**
     * Field relative (+x toward blue), m/s and rad/s. Zero outside teleop, so
     * commands that read it by default behave the same in auto.
     */
    fun fieldVelocities(): ChassisVelocities {
        if (!RobotState.isTeleopEnabled()) return ChassisVelocities()

        val rawX = x()
        val rawY = y()
        // Square the magnitude for finer control at low speed.
        val magnitude =
            MathUtil.applyDeadband(hypot(rawX, rawY), DEADBAND).let { it * it }
        val direction = atan2(rawY, rawX)
        val rotation =
            MathUtil.applyDeadband(omega(), DEADBAND).let { it * abs(it) }

        // +X points at the blue wall: away from a red driver, towards a blue
        // one.
        val flip = if (IS_RED) 1.0 else -1.0
        val maxSpeed = drive.maxLinearSpeedMetersPerSec
        return ChassisVelocities(
            flip * magnitude * cos(direction) * maxSpeed,
            flip * magnitude * sin(direction) * maxSpeed,
            rotation * drive.maxAngularSpeedRadPerSec,
        )
    }
}
