package frc.robot.lib.logged_output

import java.util.function.BooleanSupplier
import java.util.function.DoubleSupplier
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d
import org.wpilib.units.Measure
import org.wpilib.util.Color
import org.wpilib.util.WPISerializable
import org.wpilib.util.struct.StructSerializable

/**
 * Typed one-off logging under [logPath]. Only types AdvantageKit can log are
 * accepted, so a wrong type is a compile error instead of a `toString()` in the
 * log.
 *
 * Implemented by [LoggedMechanism]; any other class (vision, autonomous, state
 * machines) can implement it by providing [logPath]:
 * ```kotlin
 * object ShotCalculator : OutputRecorder {
 *     override val logPath = "ShotCalculator"
 *
 *     fun calculate() {
 *         recordOutput("distance", distance) // Logged at ShotCalculator/distance
 *     }
 * }
 * ```
 */
interface OutputRecorder {
    /** The path every key is logged under. */
    val logPath: String

    private fun path(key: String) = "$logPath/$key"

    fun recordOutput(key: String, value: Boolean) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Int) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Long) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Double) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: String) =
        Logger.recordOutput(path(key), value)

    fun <E : Enum<E>> recordOutput(key: String, value: E) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Measure<*>) =
        Logger.recordOutputMeasure(path(key), value)

    /** Poses, translations, chassis speeds and other WPILib types. */
    fun <T : WPISerializable> recordOutput(key: String, value: T) =
        Logger.recordOutput(path(key), value)

    /** Arrays of poses, translations and other struct types. */
    fun <T : StructSerializable> recordOutput(key: String, vararg values: T) =
        Logger.recordOutput(path(key), *values)

    fun recordOutput(key: String, value: BooleanArray) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: IntArray) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: LongArray) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: DoubleArray) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Array<String>) =
        Logger.recordOutput(path(key), value)

    /** Also accepts a [org.wpilib.command3.Trigger]. */
    fun recordOutput(key: String, value: BooleanSupplier) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: DoubleSupplier) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: LoggedMechanism2d) =
        Logger.recordOutput(path(key), value)

    fun recordOutput(key: String, value: Color) =
        Logger.recordOutput(path(key), value)
}
