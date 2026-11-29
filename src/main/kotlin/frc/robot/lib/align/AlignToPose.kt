package frc.robot.lib.align

import frc.robot.drive
import frc.robot.field.FIELD_OBSTACLES
import frc.robot.lib.TuneablePIDController
import frc.robot.lib.autopilot.APConstraints
import frc.robot.lib.autopilot.APDriverConfig
import frc.robot.lib.autopilot.APPotentialField
import frc.robot.lib.autopilot.APProfile
import frc.robot.lib.autopilot.APTarget
import frc.robot.lib.autopilot.Autopilot
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps
import frc.robot.lib.extensions.rad
import frc.robot.lib.extensions.rad_ps
import frc.robot.lib.extensions.radians
import frc.robot.subsystems.drive.TunerConstants
import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import org.littletonrobotics.junction.Logger
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.LinearVelocity

private val kMaxSpeed = TunerConstants.kSpeedAt12Volts[mps]

private val kConstraints =
    APConstraints(velocity = kMaxSpeed, acceleration = 5.5, jerk = 300.0)

/** Robot center to furthest bumper corner. TODO: measure on the robot. */
private val kRobotRadius = 0.45.m

private val kField =
    APPotentialField(
        obstacles = FIELD_OBSTACLES,
        robotRadius = kRobotRadius[m],
        influenceDistance = 0.4,
    )

private val kDriver = APDriverConfig(maxSpeed = kMaxSpeed, authority = 1.0)

class AngleUnwrapper {
    private var last: Double? = null
    private var accumulated = 0.0

    fun reset() {
        last = null
    }

    fun update(wrappedRad: Double): Double {
        val prev = last
        accumulated =
            if (prev == null) wrappedRad
            else accumulated + wrap(wrappedRad - prev)
        last = wrappedRad
        return accumulated
    }

    private fun wrap(a: Double) = atan2(sin(a), cos(a))
}

private val setpointUnwrapper = AngleUnwrapper()

private val kProfile =
    APProfile(
        kConstraints,
        errorXY = 1.cm,
        errorTheta = 1.deg,
        beelineRadius = 8.cm,
    )

private val autopilot = Autopilot(kProfile, kField, kDriver)

private val anglePIDController =
    TuneablePIDController("alignAnglePIDController", 8.0, 0.0, 0.5)

private fun Autopilot.APResult.toChassisVelocities(
    omegaResult: AngularVelocity
) =
    ChassisVelocities(
        vx,
        vy,
        omegaResult,
    )

/**
 * Drives to a pose with Autopilot, avoiding [FIELD_OBSTACLES].
 *
 * @param targetSupplier The pose to drive to, re-read every loop.
 * @param entryAngle Direction to approach the target from, if any.
 * @param endVelocity Speed to arrive at the target with.
 * @param rotationRadius Distance from the target inside which the heading goal
 *   is used.
 * @param driverVelocity The driver's nudge, field relative in the blue origin
 *   frame, in m/s. See [frc.robot.lib.autopilot.joystickToFieldVelocity].
 * @param driverOmega The driver's rotation, in rad/s. Any non-zero value
 *   replaces the heading controller.
 */
fun runToPose(
    targetSupplier: () -> Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverVelocity: () -> Translation2d = { Translation2d.ZERO },
    driverOmega: () -> Double = { 0.0 },
): UnnamedCommand = drive {
    val apTarget = {
        APTarget(
            reference = targetSupplier(),
            entryAngle = entryAngle,
            velocity = endVelocity?.get(mps) ?: 0.0,
            rotationRadius = rotationRadius,
        )
    }
    anglePIDController
        .update() // Update gains from network at the start of execution
    anglePIDController.enableContinuousInput(-PI, PI)
    setpointUnwrapper.reset()

    while (true) {
        val target = apTarget()
        val nudge = driverVelocity()
        val manualOmega = driverOmega()
        val result =
            autopilot.calculate(drive.pose, drive.chassisSpeeds, target, nudge)
        val omegaResult =
            if (manualOmega != 0.0) manualOmega
            else
                anglePIDController.calculate(
                    drive.pose.rotation.radians,
                    result.targetAngle.radians,
                )
        val velocities =
            result
                .toChassisVelocities(omegaResult.rad_ps)
                .toRobotRelative(drive.pose.rotation)
        val error = (result.targetAngle - drive.pose.rotation)
        val setpoint =
            setpointUnwrapper.update(result.targetAngle.radians).radians
        val measured = (setpoint[rad] - error.radians).rad
        Logger.recordOutput("Alignment/CommandedVelocities", velocities)
        Logger.recordOutput("Alignment/targetAngle", setpoint)
        Logger.recordOutput("Alignment/measuredAngle", measured)
        result.debug?.let {
            Logger.recordOutput("Alignment/APF/Attractive", it.attractive)
            Logger.recordOutput("Alignment/APF/WithDriver", it.withDriver)
            Logger.recordOutput("Alignment/APF/Repulsive", it.repulsive)
            Logger.recordOutput("Alignment/APF/Desired", it.desired)
        }
        Logger.recordOutput(
            "Alignment/APF/MinClearance",
            kField.minClearance(drive.pose.translation),
        )
        drive.runVelocity(velocities)
        val driverIdle = nudge == Translation2d.ZERO && manualOmega == 0.0
        if (driverIdle && autopilot.atTarget(drive.pose, target)) break
        yield()
    }
    drive.stop()
}

fun runToPose(
    target: Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverVelocity: () -> Translation2d = { Translation2d.ZERO },
    driverOmega: () -> Double = { 0.0 },
): UnnamedCommand =
    runToPose(
        { target },
        entryAngle,
        endVelocity,
        rotationRadius,
        driverVelocity,
        driverOmega,
    )
