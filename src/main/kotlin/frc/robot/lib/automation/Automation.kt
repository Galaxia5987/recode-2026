package frc.robot.lib.automation

import kotlin.reflect.KClass
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.LoggedNetworkString
import org.wpilib.command3.Trigger

/**
 * One part of the robot that can be automated to different degrees, with its
 * own sealed set of levels [L].
 *
 * ```kotlin
 * object ShootingAutomation : Automation<ShootingAutomation.Level>(
 *     "Shooting", Level::class,
 *     levels = listOf(Level.Manual, Level.AutoAim, Level.AutoFire),
 *     default = Level.AutoAim,
 * ) {
 *     sealed interface Level : AutomationLevel {
 *         data object Manual : Level
 *         data object AutoAim : Level
 *         data object AutoFire : Level
 *     }
 * }
 *
 * ShootingAutomation.atLeast(Level.AutoAim).whileTrue(turret.track())
 * val angle = when (ShootingAutomation.level) {
 *     Level.Manual -> HOOD_PRESET
 *     Level.AutoAim, Level.AutoFire -> table.hoodAngle(distance)
 * }
 * ShootingAutomation.limitWhile({ !vision.connected }, "No vision", Level.Manual)
 * ```
 *
 * The [requested] level comes from the dashboard
 * (`Automation/<name>/Requested`) or from code. The effective [level] is the
 * requested one, lowered by any active [limitWhile] and by
 * [Automations.limitAllWhile].
 *
 * @param type The sealed interface of the levels, used to check that [levels]
 *   lists every one of them.
 * @param levels Every level, least automated first.
 */
abstract class Automation<L : AutomationLevel>(
    val name: String,
    type: KClass<L>,
    val levels: List<L>,
    val default: L = levels.last(),
) {
    private class Limit<L>(val max: L, val active: () -> Boolean)

    private val limits = linkedMapOf<String, Limit<L>>()

    init {
        require(levels.isNotEmpty()) { "$name has no levels" }
        require(levels.toSet().size == levels.size) {
            "$name lists a level twice: $levels"
        }
        require(levels.map { it.label }.toSet().size == levels.size) {
            "$name has two levels with the same label: $levels"
        }
        val declared = objectsOf(type)
        require(declared == levels.toSet()) {
            "$name must list every level of ${type.simpleName} once. " +
                "Missing: ${declared - levels.toSet()}"
        }
        require(default in levels) { "$name's default $default isn't a level" }
        Automations.register(this)
    }

    /** The level asked for, before limits. Setting it updates the dashboard. */
    var requested: L = default

    /** The level in effect: [requested], lowered by every active limit. */
    val level: L
        get() {
            var index = indexOf(requested)
            for (limit in limits.values) {
                if (limit.active()) index = minOf(index, indexOf(limit.max))
            }
            if (Automations.isLimited()) index = 0
            return levels[index]
        }

    /** The position of [level], 0 for the least automated. */
    fun indexOf(level: L): Int = levels.indexOf(level)

    fun isAtLeast(level: L): Boolean = indexOf(this.level) >= indexOf(level)

    fun isAtMost(level: L): Boolean = indexOf(this.level) <= indexOf(level)

    fun isAt(level: L): Boolean = this.level == level

    /** True while the effective level is [level] or above. */
    fun atLeast(level: L): Trigger = Trigger { isAtLeast(level) }

    /** True while the effective level is [level] or below. */
    fun atMost(level: L): Trigger = Trigger { isAtMost(level) }

    /** True while the effective level is exactly [level]. */
    fun at(level: L): Trigger = Trigger { isAt(level) }

    /** True while [predicate] holds for the effective level. */
    fun whenever(predicate: (L) -> Boolean): Trigger = Trigger {
        predicate(level)
    }

    /**
     * Keeps the level at [max] or below while [condition] holds, e.g. while a
     * sensor is down. A later limit with the same [reason] replaces this one.
     */
    fun limitWhile(condition: () -> Boolean, reason: String, max: L) {
        require(max in levels) { "$max isn't a level of $name" }
        limits[reason] = Limit(max, condition)
    }

    /** Keeps the level at [max] or below until [removeLimit] with [reason]. */
    fun limit(reason: String, max: L) = limitWhile({ true }, reason, max)

    fun removeLimit(reason: String) {
        limits.remove(reason)
    }

    fun levelNamed(label: String): L? = levels.firstOrNull { it.label == label }

    private val selection by lazy {
        LoggedNetworkString("$TABLE/$name/Requested", requested.label)
    }
    private var lastSelected: String? = null

    /** Syncs with the dashboard and logs. Called by [Automations.periodic]. */
    fun periodic() {
        val selected = selection.get()
        if (selected != lastSelected)
            levelNamed(selected)?.let { requested = it }
        if (selected != requested.label) selection.set(requested.label)
        lastSelected = requested.label

        val prefix = "$TABLE/$name"
        Logger.recordOutput("$prefix/Level", level.label)
        Logger.recordOutput("$prefix/RequestedLevel", requested.label)
        Logger.recordOutput(
            "$prefix/Options",
            levels.map { it.label }.toTypedArray<String>(),
        )
        Logger.recordOutput(
            "$prefix/ActiveLimits",
            limits
                .filterValues { it.active() }
                .map { (reason, limit) -> "$reason (≤ ${limit.max.label})" }
                .toTypedArray<String>(),
        )
    }

    override fun toString() = "Automation($name: ${level.label})"

    companion object {
        internal const val TABLE = "Automation"

        /** The `object` levels under a sealed interface, depth first. */
        private fun objectsOf(type: KClass<*>): Set<Any> =
            type.sealedSubclasses.flatMapTo(linkedSetOf()) { sub ->
                sub.objectInstance?.let { setOf(it) } ?: objectsOf(sub)
            }
    }
}
