package frc.robot.lib.automation

import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.LoggedNetworkString
import org.wpilib.command3.Trigger

/**
 * The robot's current [AutomationLevel], and the one place code asks whether a
 * feature may run.
 *
 * ```kotlin
 * // A trigger that follows the level:
 * Automation.enabled(Shooting.AutoFire).and(shooter.ready).onTrue(shoot())
 *
 * // A value that depends on it:
 * val angle = Automation.choose(Shooting.HoodAdjust,
 *     automatic = { table.hoodAngle(distance) },
 *     manual = { HOOD_PRESET })
 *
 * // Turn features off while something is wrong, whatever the level:
 * Automation.blockWhile(vision.disconnected, "No vision",
 *     featuresOf<Shooting>() + Drive.AutoAlign)
 * ```
 *
 * The level is picked on the dashboard at `Automation/Level` (any registered
 * level's name) or set in code with [level]. Call [periodic] once a loop.
 */
object Automation {
    private const val TABLE = "Automation"

    private val registered = linkedMapOf<String, AutomationLevel>()
    private val blocks = mutableMapOf<String, Block>()

    private class Block(
        val features: Set<AutomationFeature>,
        val active: () -> Boolean,
    )

    var default: AutomationLevel = AutomationLevel.Assisted
        private set

    init {
        AutomationLevel.builtIn.forEach(::register)
    }

    private val selection = LoggedNetworkString("$TABLE/Level", default.name)

    /** The level in effect. Setting it also updates the dashboard. */
    var level: AutomationLevel = default
        set(value) {
            register(value)
            field = value
            selection.set(value.name)
        }

    /** The registered levels, in registration order. */
    val levels: Collection<AutomationLevel>
        get() = registered.values

    /** Makes [level] selectable on the dashboard by its name. */
    fun register(level: AutomationLevel): AutomationLevel {
        registered[level.name] = level
        return level
    }

    /** Sets the level used at startup and when an unknown name is selected. */
    fun setDefault(level: AutomationLevel) {
        register(level)
        default = level
        this.level = level
    }

    /** Whether [feature] may run now: in the level and not blocked. */
    fun isEnabled(feature: AutomationFeature): Boolean =
        feature in level &&
            blocks.values.none { b -> feature in b.features && b.active() }

    /** Whether every feature of group [G] may run now. */
    inline fun <reified G : AutomationFeature> isGroupEnabled(): Boolean =
        featuresOf<G>().all(::isEnabled)

    /** A trigger that is true while [feature] may run. */
    fun enabled(feature: AutomationFeature): Trigger = Trigger {
        isEnabled(feature)
    }

    /** A trigger that is true while [feature] may not run. */
    fun disabled(feature: AutomationFeature): Trigger = Trigger {
        !isEnabled(feature)
    }

    /** [automatic] if [feature] may run, [manual] otherwise. */
    inline fun <T> choose(
        feature: AutomationFeature,
        automatic: () -> T,
        manual: () -> T,
    ): T = if (isEnabled(feature)) automatic() else manual()

    /**
     * Turns [features] off while [condition] holds, whatever the level, e.g.
     * while a camera is disconnected. A later block with the same [reason]
     * replaces this one.
     */
    fun blockWhile(
        condition: () -> Boolean,
        reason: String,
        features: Iterable<AutomationFeature>,
    ) {
        blocks[reason] = Block(features.toSet(), condition)
    }

    fun blockWhile(
        condition: () -> Boolean,
        reason: String,
        vararg features: AutomationFeature,
    ) = blockWhile(condition, reason, features.asIterable())

    /** Turns [features] off until [unblock] is called with [reason]. */
    fun block(reason: String, vararg features: AutomationFeature) =
        blockWhile({ true }, reason, features.asIterable())

    fun unblock(reason: String) {
        blocks.remove(reason)
    }

    /** Reads the dashboard selection and logs the state. */
    fun periodic() {
        val selected = registered[selection.get()]
        if (selected == null) {
            selection.set(level.name)
        } else if (selected != level) {
            level = selected
        }

        Logger.recordOutput("$TABLE/Current", level.name)
        Logger.recordOutput(
            "$TABLE/Options",
            registered.keys.toTypedArray<String>(),
        )
        val active = blocks.filterValues { it.active() }
        Logger.recordOutput(
            "$TABLE/ActiveBlocks",
            active.keys.toTypedArray<String>(),
        )
        Logger.recordOutput(
            "$TABLE/EnabledFeatures",
            AutomationFeature.all
                .filter(::isEnabled)
                .map { it.label }
                .toTypedArray<String>(),
        )
    }
}
