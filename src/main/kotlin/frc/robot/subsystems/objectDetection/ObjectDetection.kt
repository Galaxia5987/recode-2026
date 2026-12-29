package frc.robot.subsystems.objectDetection

import frc.robot.lib.BetterPoseEstimator
import frc.robot.lib.extensions.mm
import frc.robot.lib.extensions.toPose3d
import frc.robot.lib.extensions.toTransform
import frc.robot.lib.logged_output.LoggedMechanism
import kotlin.jvm.optionals.getOrNull
import org.wpilib.math.geometry.Pose3d
import org.wpilib.math.geometry.Rotation3d
import org.wpilib.math.geometry.Transform3d
import org.wpilib.math.geometry.Translation3d
import org.wpilib.networktables.NetworkTableInstance
import org.wpilib.system.Timer
import org.wpilib.util.Alert

enum class ObjectClass(val id: Long) {
    FUEL(0),
    ROBOT(1);

    companion object {
        fun fromId(id: Long) = entries.find { it.id == id }
    }
}

data class DetectedObject(
    val objectClass: ObjectClass,
    val fieldPosition: Translation3d,
    val timestamp: Double,
    private val robotRelative: Translation3d,
) {
    val distance: Double
        get() = robotRelative.norm

    fun distanceTo(other: DetectedObject) =
        fieldPosition.getDistance(other.fieldPosition)

    /**
     * Whether [other] is close enough to be another sighting of this object.
     */
    fun isSameObject(other: DetectedObject) =
        distanceTo(other) < MATCH_RADIUS_METERS
}

private const val MATCH_RADIUS_METERS = 0.3

object ObjectDetection : LoggedMechanism() {
    private const val MAX_RESULT_AGE_SECONDS = 0.25
    private const val LOST_TIMEOUT_SECONDS = 0.5

    // Keep the coprocessor's `localization.extrinsics` at zero, or this is
    // applied twice.
    private val ROBOT_TO_CAMERA =
        Transform3d(
            343.1.mm,
            27.611.mm,
            125.105.mm,
            Rotation3d.ZERO,
        )

    private val results =
        NetworkTableInstance.getDefault()
            .getTable("AetherVision")
            .getSubTable("results")
    private val timestampUs =
        results.getIntegerTopic("timestamp_us").subscribe(0)
    private val cameraRelativePoses =
        results
            .getStructArrayTopic("poses", Pose3d.struct)
            .subscribe(emptyArray())
    private val classIds =
        results.getIntegerArrayTopic("pose_class_ids").subscribe(LongArray(0))

    private val disconnectedAlert =
        Alert(
            "objectDetectionDisconnected",
            "Object detection coprocessor is disconnected.",
            Alert.Level.MEDIUM,
        )

    var objects: List<DetectedObject> = emptyList()
        private set

    /** The object being tracked. Never a robot, since commands drive to it. */
    var target: DetectedObject? = null
        private set

    fun clearTarget() {
        target = null
    }

    override fun periodic() {
        val connected = cameraRelativePoses.topic.exists()
        disconnectedAlert.set(!connected)
        objects = if (connected) readObjects() else emptyList()
        target = nextTarget(target)

        recordOutput(
            "Objects",
            *objects.map { it.fieldPosition.toPose3d() }.toTypedArray(),
        )
        recordOutput(
            "Target",
            *listOfNotNull(target?.fieldPosition?.toPose3d()).toTypedArray(),
        )
    }

    private fun readObjects(): List<DetectedObject> {
        // Read in reverse publish order, so a read that lands mid-update
        // pairs at worst one-frame-old poses with a newer timestamp.
        val classIds = classIds.get()
        val poses = cameraRelativePoses.get()
        val timestamp = timestampUs.get() / 1e6

        val age = Timer.getTimestamp() - timestamp
        if (poses.size != classIds.size || age !in 0.0..MAX_RESULT_AGE_SECONDS)
            return emptyList()

        val robotPose =
            BetterPoseEstimator.getInstance()
                .getEstimatedPoseAtTimestamp(timestamp)
                .getOrNull()
                ?.let(::Pose3d) ?: return emptyList()

        return poses.zip(classIds.asList()).mapNotNull { (pose, classId) ->
            val objectClass =
                ObjectClass.fromId(classId) ?: return@mapNotNull null
            val robotToObject = ROBOT_TO_CAMERA + pose.toTransform()
            DetectedObject(
                objectClass,
                (robotPose + robotToObject).translation,
                timestamp,
                robotToObject.translation,
            )
        }
    }

    private fun nextTarget(current: DetectedObject?): DetectedObject? {
        val candidates = objects.filter { it.objectClass != ObjectClass.ROBOT }
        if (current == null || isLost(current))
            return candidates.minByOrNull { it.distance }

        return candidates
            .filter(current::isSameObject)
            .minByOrNull(current::distanceTo) ?: current
    }

    private fun isLost(target: DetectedObject) =
        Timer.getTimestamp() - target.timestamp > LOST_TIMEOUT_SECONDS
}
