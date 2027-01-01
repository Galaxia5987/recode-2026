package frc.robot.lib.align

import frc.robot.drive
import frc.robot.field.FIELD_OBSTACLES
import frc.robot.lib.DriverInput
import frc.robot.lib.TuneablePIDController
import frc.robot.lib.autopilot.APConstraints
import frc.robot.lib.autopilot.APPotentialField
import frc.robot.lib.autopilot.APProfile
import frc.robot.lib.autopilot.APTarget
import frc.robot.lib.autopilot.Autopilot
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.mps
import frc.robot.lib.extensions.rad
import frc.robot.lib.extensions.rad_ps
import frc.robot.lib.extensions.radians
import frc.robot.lib.math.AngleUnwrapper
import frc.robot.subsystems.drive.TunerConstants
import kotlin.math.PI
import kotlin.math.abs
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Command
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.math.util.MathUtil
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.LinearVelocity

private val kConstraints =
    APConstraints(
        velocity = TunerConstants.kSpeedAt12Volts[mps],
        acceleration = 10.0,
        jerk = 500.0,
    )

// TODO: Measure robotRadius (center to bumper corner).
private val kField = null // APPotentialField(FIELD_OBSTACLES, robotRadius = 45.cm)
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
    TuneablePIDController("alignAnglePIDController", 5.0, 0.0, 0.0)

private fun Autopilot.APResult.toChassisVelocities(
    omegaResult: AngularVelocity
) =
    ChassisVelocities(
        vx,
        vy,
        omegaResult,
    )

fun runToPose(
    targetSupplier: () -> Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverInput: () -> ChassisVelocities = DriverInput::fieldVelocities,
): UnnamedCommand =
    drive {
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
                // Same blend as translation: full stick is full manual
                // rotation.
                val omegaResult =
                    MathUtil.lerp(
                        headingOmega,
                        driver.omega,
                        (abs(driver.omega) / drive.maxAngularSpeedRadPerSec)
                            .coerceAtMost(1.0),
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
                Logger.recordOutput("Alignment/repulsive", result.repulsive)
                drive.runVelocity(velocities)
                if (autopilot.atTarget(drive.pose, target)) break
                yield()
            }
            drive.stop()
        }
        .withPriority(Command.HIGHEST_PRIORITY)

fun runToPose(
    target: Pose2d,
    entryAngle: Rotation2d? = null,
    endVelocity: LinearVelocity? = null,
    rotationRadius: Distance? = null,
    driverInput: () -> ChassisVelocities = DriverInput::fieldVelocities,
): UnnamedCommand =
    runToPose(
        { target },
        entryAngle,
        endVelocity,
        rotationRadius,
        driverInput,
    )
