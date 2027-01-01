package frc.robot.subsystems.objectDetection

import frc.robot.drive
import frc.robot.lib.commands.command
import frc.robot.lib.commands.fork
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.unaryPlus
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.rad_ps
import frc.robot.lib.extensions.sec
import frc.robot.subsystems.elevator.Elevator
import frc.robot.subsystems.gripper.Gripper
import kotlin.math.PI
import kotlin.math.cos
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Command
import org.wpilib.math.kinematics.ChassisVelocities
import org.wpilib.system.Timer

// Placeholders: tune on the robot. Together they turn it about 7 degrees to
// each side.
private val JIGGLE_SPEED = 2.rad_ps
private val JIGGLE_PERIOD = 0.4.sec

/**
 * Drives to the closest object with the gripper intaking, jiggles until the
 * gripper has it, and then raises the elevator to the top.
 *
 * The gripper keeps intaking until the elevator is up, so the cube isn't
 * dropped on the way.
 */
fun pickupObject(): Command =
    command {
            Logger.recordOutput("AutoDrive", true)
            Gripper.intake().fork()
            +driveToObject()
            +jiggleUntilHasCube()
            +Elevator.top()
            Logger.recordOutput("AutoDrive", false)
        }
        .whenCanceled { Logger.recordOutput("AutoDrive", false) }
        .named("${ObjectDetection.logPath}/PickupObject")

/** Turns the robot quickly from side to side, to work the cube in. */
private fun jiggleUntilHasCube(): Command =
    command {
            awaitAny(
                drive {
                        val startTime = Timer.getTimestamp()
                        while (true) {
                            val phase =
                                2 * PI * (Timer.getTimestamp() - startTime) /
                                    JIGGLE_PERIOD[sec]
                            drive.runVelocity(
                                ChassisVelocities(
                                    0.0,
                                    0.0,
                                    JIGGLE_SPEED[rad_ps] * cos(phase),
                                )
                            )
                            // Lets the timeout and everything else run.
                            yield()
                        }
                    }
                    .whenCanceled { drive.stop() }
                    .named("${ObjectDetection.logPath}/PickupObject/Jiggle"),
                command { wait(0.5.sec) }.named("Timeout"),
            )
        }
        .named("jiggleUntilHasCube")
