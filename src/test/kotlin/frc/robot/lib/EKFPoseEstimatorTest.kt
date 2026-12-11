package frc.robot.lib

import kotlin.math.abs
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Pose3d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.kinematics.SwerveModulePosition

class EKFPoseEstimatorTest {
    private val estimator = EKFPoseEstimator.getInstance()
    private var wheelDistance = 0.0
    private var time = 0.0

    /**
     * Drives forward (+x robot-relative) by [distance] over one 4 ms odometry
     * step.
     */
    private fun step(distance: Double) {
        wheelDistance += distance
        time += 0.004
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

    @Test
    fun ekfBehaviour() {
        // Settle wheel positions, then reset
        step(0.0)
        estimator.resetPose(Pose2d.ZERO)

        // Odometry alone tracks motion: 1 m in 250 steps
        repeat(250) { step(0.004) }
        assertEquals(1.0, estimator.estimatedPose.x, 1e-6)
        assertEquals(0.0, estimator.estimatedPose.y, 1e-6)

        // Repeated vision while stationary converges to the vision pose
        val target = Pose2d(1.5, 0.5, Rotation2d.fromDegrees(10.0))
        repeat(200) {
            step(0.0)
            vision(target, time)
        }
        assertEquals(1.5, estimator.estimatedPose.x, 0.02)
        assertEquals(0.5, estimator.estimatedPose.y, 0.02)
        assertEquals(10.0, estimator.estimatedPose.rotation.degrees, 0.5)

        // Latency compensation: a measurement from 0.2 s ago is applied in the
        // past, and the motion since then is kept
        estimator.resetPose(Pose2d.ZERO)
        repeat(50) { step(0.004) } // at 0.2 m
        val pastTime = time
        repeat(50) { step(0.004) } // at 0.4 m
        repeat(100) {
            vision(Pose2d(0.2, 0.3, Rotation2d.ZERO), pastTime, 0.01)
        }
        assertEquals(0.4, estimator.estimatedPose.x, 0.01)
        assertEquals(0.3, estimator.estimatedPose.y, 0.01)

        // Out-of-order measurements are both kept through replays
        estimator.resetPose(Pose2d.ZERO)
        repeat(100) { step(0.0) }
        val t1 = time - 0.3
        val t2 = time - 0.1
        vision(Pose2d(0.0, 1.0, Rotation2d.ZERO), t2)
        val afterFirst = estimator.estimatedPose.y
        vision(Pose2d(0.0, 1.0, Rotation2d.ZERO), t1)
        assertTrue(estimator.estimatedPose.y > afterFirst + 1e-6)

        // Covariance stays positive and finite
        estimator.estimatedStdDevs.forEach {
            assertTrue(it.isFinite() && it > 0.0)
        }
        assertTrue(abs(estimator.estimatedPose.rotation.radians) < 1e-6)
    }
}
