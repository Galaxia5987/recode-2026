package frc.robot

import frc.robot.field.swapBlueCornerAndCenter
import frc.robot.lib.BetterPoseEstimator
import frc.robot.lib.Mode
import frc.robot.subsystems.drive.Drive
import frc.robot.subsystems.drive.ModuleIOs.ModuleIO
import frc.robot.subsystems.drive.ModuleIOs.ModuleIOSim
import frc.robot.subsystems.drive.ModuleIOs.ModuleIOTalonFX
import frc.robot.subsystems.drive.TunerConstants
import frc.robot.subsystems.drive.gyroIOs.GyroIO
import frc.robot.subsystems.drive.gyroIOs.GyroIOPigeon2
import frc.robot.subsystems.drive.gyroIOs.GyroIOSim
import frc.robot.subsystems.vision.*
import org.ironmaple.simulation.SimulatedArena
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d

// On the blue side, facing the red alliance.
val MAPLE_SIM_STARTING_POSE = Pose2d(5.27, 1.03, Rotation2d.PI)

fun resetSimulationField() {
    if (CURRENT_MODE != Mode.SIM) return
    drive.resetOdometry(MAPLE_SIM_STARTING_POSE)
    SimulatedArena.getInstance().resetFieldForAuto()
}

// maple-sim places the arena in the blue corner frame.
fun getMapleSimPose(): Pose2d? =
    driveSimulation?.simulatedDriveTrainPose?.swapBlueCornerAndCenter()

val driveSimulation: SwerveDriveSimulation? =
    if (CURRENT_MODE == Mode.SIM)
        SwerveDriveSimulation(
            Drive.mapleSimConfig,
            MAPLE_SIM_STARTING_POSE.swapBlueCornerAndCenter(),
        )
    else null

private val driveModuleIOs =
    arrayOf(
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight,
        )
        .mapIndexed { index, module ->
            when (CURRENT_MODE) {
                Mode.REAL -> ModuleIOTalonFX(module)
                Mode.SIM -> ModuleIOSim(driveSimulation!!.modules[index])
                Mode.REPLAY -> object : ModuleIO {}
            }
        }
        .toTypedArray()

private val gyroIO =
    when (CURRENT_MODE) {
        Mode.REAL -> GyroIOPigeon2()
        Mode.SIM ->
            GyroIOSim(
                driveSimulation?.gyroSimulation
                    ?: throw Exception("Gyro simulation is null")
            )
        else -> object : GyroIO {}
    }

val drive =
    Drive(
        gyroIO,
        driveModuleIOs,
        { pose ->
            driveSimulation?.setSimulationWorldPose(
                pose.swapBlueCornerAndCenter()
            )
        },
    )

private val visionIOs =
    when (CURRENT_MODE) {
        Mode.REAL ->
            OV_NAME_TO_CONFIG.map {
                val config = it.value
                VisionIOPhotonVision(
                    it.key,
                    config.robotToCamera,
                    config.botRotation,
                    config.tagIdsToFilter,
                )
            }
        Mode.SIM ->
            OV_NAME_TO_CONFIG.map {
                val config = it.value
                VisionIOPhotonVisionSim(
                    it.key,
                    config.robotToCamera,
                    config.botRotation,
                    config.tagIdsToFilter,
                ) {
                    drive.pose
                }
            }
        Mode.REPLAY -> emptyList()
    }.toTypedArray()

val vision =
    Vision(
        BetterPoseEstimator.getInstance()::addVisionObservation,
        drive::resetOdometry,
        *visionIOs,
    )
