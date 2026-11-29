package frc.robot.lib.align

import choreo.trajectory.SwerveSample
import frc.robot.drive
import frc.robot.field.FIELD_OBSTACLES
import frc.robot.lib.TuneablePIDController
import frc.robot.lib.autopilot.APConstraints
import frc.robot.lib.autopilot.APPotentialField
import frc.robot.lib.autopilot.APProfile
import frc.robot.lib.autopilot.APTarget
import frc.robot.lib.autopilot.Autopilot
import frc.robot.lib.autopilot.nextSample
import frc.robot.lib.autopilot.swerveSample
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps
import frc.robot.lib.extensions.rad
import frc.robot.lib.extensions.rad_ps
import frc.robot.lib.extensions.radians
import frc.robot.lib.math.AngleUnwrapper
import frc.robot.subsystems.drive.TunerConstants
import kotlin.math.PI
import kotlin.math.abs
import org.littletonrobotics.junction.Logger
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.math.util.MathUtil
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.LinearVelocity

private val kConstraints =
    APConstraints(
        velocity = TunerConstants.kSpeedAt12Volts[mps],
        acceleration = 5.5,
        jerk = 300.0,
    )

// Entering from further out overshoots: Autopilot snaps its direction towards
// the target, which the trajectory reference follows but the robot can't.
private val kFinalStretchRadius = 15.cm

// TODO: Measure robotRadius (center to bumper corner).
private val kField = APPotentialField(FIELD_OBSTACLES, robotRadius = 45.cm)

private val setpointUnwrapper = AngleUnwrapper()

private val kProfile =
    APProfile(
        kConstraints,
        errorXY = 1.cm,
        errorTheta = 1.deg,
        beelineRadius = 8.cm,
    )

private val autopilot = Autopilot(kProfile, kField)

private val anglePIDController =
    TuneablePIDController("alignAnglePIDController", 8.0, 0.0, 0.5)

fun runToPose(
    targetSupplier: () -> Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverInput: () -> ChassisVelocities = { ChassisVelocities() },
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
    var finalStretch: SwerveSample? = null

    while (true) {
        val target = apTarget()
        val driver = driverInput()
        val result =
            autopilot.calculate(
                drive.pose,
                drive.chassisSpeeds,
                target,
                Vector2d(driver.vx, driver.vy),
            )
        val headingOmega =
            anglePIDController.calculate(
                drive.pose.rotation.radians,
                result.targetAngle.radians,
            )
        // Same blend as translation: full stick is full manual rotation.
        val omegaResult =
            MathUtil.lerp(
                headingOmega,
                driver.omega,
                (abs(driver.omega) / drive.maxAngularSpeedRadPerSec)
                    .coerceAtMost(1.0),
            )
        val velocities =
            ChassisVelocities(result.vx, result.vy, omegaResult.rad_ps)
                .toRobotRelative(drive.pose.rotation)
        val error = (result.targetAngle - drive.pose.rotation)
        val setpoint =
            setpointUnwrapper.update(result.targetAngle.radians).radians
        val measured = (setpoint[rad] - error.radians).rad
        Logger.recordOutput("Alignment/CommandedVelocities", velocities)
        Logger.recordOutput("Alignment/targetAngle", setpoint)
        Logger.recordOutput("Alignment/measuredAngle", measured)
        Logger.recordOutput("Alignment/repulsive", result.repulsive)
        // Final stretch: follow Autopilot as a trajectory for on-point
        // alignment.
        val distance =
            drive.pose.translation.getDistance(target.reference.translation)
        if (finalStretch == null && distance < kFinalStretchRadius[m]) {
            val speeds = drive.fieldOrientedSpeeds
            finalStretch =
                swerveSample(drive.pose, Vector2d(speeds.vx, speeds.vy))
        }
        finalStretch = finalStretch?.let { autopilot.nextSample(it, target) }
        finalStretch?.let(drive::followTrajectory)
            ?: drive.runVelocity(velocities)
        if (autopilot.atTarget(drive.pose, target)) break
        yield()
    }
    drive.stop()
}

fun runToPose(
    target: Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverInput: () -> ChassisVelocities = { ChassisVelocities() },
): UnnamedCommand =
    runToPose(
        { target },
        entryAngle,
        endVelocity,
        rotationRadius,
        driverInput,
    )
