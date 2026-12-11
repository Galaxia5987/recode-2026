package frc.robot.lib

import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.BeforeEach
import org.junit.jupiter.api.Test
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Pose3d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.kinematics.SwerveModulePosition

class EKFPoseEstimatorTest {
    private val estimator = EKFPoseEstimator.getInstance()

    companion object {
        // The estimator is a singleton, so wheel distance and time carry over
        // between tests
        private var wheelDistance = 0.0
        private var time = 0.0
        private const val DT = 0.004
    }

    /**
     * Drives forward (+x robot-relative) by [distance] over one odometry step.
     */
    private fun step(distance: Double) {
        wheelDistance += distance
        time += DT
        val positions =
            Array(4) { SwerveModulePosition(wheelDistance, Rotation2d.ZERO) }
        estimator.addOdometryObservation(
            EKFPoseEstimator.OdometryObservation(
                time,
                positions,
                Rotation2d.ZERO,
                Rotation2d.ZERO,
                Rotation2d.ZERO,
            )
        )
    }

    private fun vision(pose: Pose2d, timestamp: Double, std: Double = 0.1) =
        estimator.addVisionObservation(
            EKFPoseEstimator.VisionObservation(
                Pose3d(pose),
                timestamp,
                std,
                std,
                std,
            )
        )

    @BeforeEach
    fun reset() {
        step(0.0)
        estimator.resetPose(Pose2d.ZERO)
    }

    @Test
    fun odometryTracksMotion() {
        repeat(250) { step(0.004) }
        assertEquals(1.0, estimator.estimatedPose.x, 1e-6)
        assertEquals(0.0, estimator.estimatedPose.y, 1e-6)
    }

    @Test
    fun convergesToVisionWhileStationary() {
        val target = Pose2d(0.5, 0.5, Rotation2d.fromDegrees(10.0))
        repeat(200) {
            step(0.0)
            vision(target, time)
        }
        assertEquals(0.5, estimator.estimatedPose.x, 0.02)
        assertEquals(0.5, estimator.estimatedPose.y, 0.02)
        assertEquals(10.0, estimator.estimatedPose.rotation.degrees, 0.5)
    }

    @Test
    fun delayedVisionKeepsMotionSinceCapture() {
        repeat(50) { step(0.004) } // at 0.2 m
        val captureTime = time
        repeat(50) { step(0.004) } // at 0.4 m
        vision(Pose2d(0.2, 0.3, Rotation2d.ZERO), captureTime, 0.01)
        assertEquals(0.4, estimator.estimatedPose.x, 0.01)
        assertTrue(estimator.estimatedPose.y > 0.25)
    }

    @Test
    fun noBiasWhileDrivingWithDelayedVision() {
        // 1 m/s, odometry agrees with the truth, two cameras at 50 Hz with 100
        // ms latency
        val speed = 1.0
        val truthAt = { t: Double -> Pose2d(speed * t, 0.0, Rotation2d.ZERO) }
        val start = time
        repeat(500) { i ->
            step(speed * DT)
            if (i % 5 == 0 && time - start > 0.1) {
                vision(truthAt(time - start - 0.1), time - 0.1)
                vision(truthAt(time - start - 0.1), time - 0.1)
            }
        }
        assertEquals(speed * (time - start), estimator.estimatedPose.x, 1e-3)
    }
}
