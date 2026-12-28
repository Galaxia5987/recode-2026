// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.vision

import frc.robot.lib.BetterPoseEstimator
import frc.robot.lib.commands.addPeriodic
import frc.robot.subsystems.vision.VisionIO.PoseObservation
import kotlin.math.absoluteValue
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Mechanism
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Pose3d
import org.wpilib.util.Alert

open class Vision(
    private val consumer: (BetterPoseEstimator.VisionObservation) -> Unit,
    private val resetOdometryCallback: (Pose2d) -> Unit,
    private vararg val ios: VisionIO,
) : Mechanism {
    private val inputs = Array(ios.size) { VisionIOInputsAutoLogged() }
    private val disconnectedAlerts =
        Array(ios.size) { index ->
            Alert(
                "cameraDisconnected$index",
                "Vision camera $index is disconnected.",
                Alert.Level.MEDIUM,
            )
        }

    init {
        addPeriodic(::periodic)
    }

    private val invalidPosesBuffer = arrayOfNulls<Pose3d>(ios.size)
    private val emptyPoseArray = emptyArray<Pose3d>()

    private var lastOdometryResetTimeStamp = -1.0

    // Timestamp of the last observation passed to the estimator, per camera.
    // The inputs keep the last observation (and log it) on loops with no new
    // frame; it must not be fused again.
    private val lastFusedTimestamps = DoubleArray(ios.size) { Double.NaN }

    private fun PoseObservation.isInvalid(): Boolean =
        tagCount == 0 || // Must have at least one tag
            (tagCount == 1 &&
                ambiguity > MAX_AMBIGUITY) || // Cannot be high ambiguity
            pose.z.absoluteValue >
                MAX_Z_ERROR || // Must have realistic Z coordinate
            // Must be within the field boundaries
            // (negated so that NaN is rejected too)
            !(pose.x.absoluteValue <= APRILTAG_LAYOUT.fieldLength / 2 &&
                pose.y.absoluteValue <= APRILTAG_LAYOUT.fieldWidth / 2) ||
            averageTagDistance > MAX_DISTANCE_METERS

    fun periodic() {
        var invalidPosesCount = 0

        // Standard indexed loop prevents Iterator and List/Pair allocations
        for (i in ios.indices) {
            val visionIO = ios[i]
            val cameraInputs = inputs[i]

            // Update IO
            visionIO.updateInputs(cameraInputs)

            // Update logging
            Logger.processInputs(
                "Subsystems/Vision/${inputs[i].name}",
                cameraInputs,
            )

            // Update disconnected alert
            disconnectedAlerts[i].set(!cameraInputs.connected)

            if (!cameraInputs.connected || cameraInputs.estimatedPose == null) {
                continue
            }

            val estimatedPose = cameraInputs.estimatedPose
            if (estimatedPose.isInvalid()) {
                invalidPosesBuffer[invalidPosesCount++] = estimatedPose.pose
                continue
            }

            if (estimatedPose.timestamp == lastFusedTimestamps[i]) continue
            lastFusedTimestamps[i] = estimatedPose.timestamp

            val tagCountDouble = estimatedPose.tagCount.toDouble()
            val avgDist = estimatedPose.averageTagDistance
            val stdFactor = (avgDist * avgDist) / tagCountDouble

            val linearStdDev =
                (LINEAR_STD_DEV_BASELINE * stdFactor) / tagCountDouble
            val angularStdDev =
                (ANGULAR_STD_DEV_BASELINE * stdFactor) / tagCountDouble

            // Pass raw primitives, avoiding VecBuilder.fill() matrix
            // allocations
            val observation =
                BetterPoseEstimator.VisionObservation(
                    estimatedPose.pose,
                    estimatedPose.timestamp,
                    linearStdDev,
                    linearStdDev,
                    angularStdDev,
                )

            if (
                estimatedPose.tagCount > 2 &&
                    estimatedPose.timestamp - lastOdometryResetTimeStamp > 2.5
            ) {
                lastOdometryResetTimeStamp = estimatedPose.timestamp
                resetOdometryCallback.invoke(estimatedPose.pose.toPose2d())
            }
            consumer.invoke(observation)
        }

        if (invalidPosesCount == 0) {
            Logger.recordOutput("InvalidVisionMeasurements", *emptyPoseArray)
        } else {
            val outputArray =
                Array(invalidPosesCount) { invalidPosesBuffer[it]!! }
            Logger.recordOutput("InvalidVisionMeasurements", *outputArray)
        }
    }
}
