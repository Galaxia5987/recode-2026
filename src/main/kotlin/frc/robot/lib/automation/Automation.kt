package frc.robot.lib.automation

import kotlin.reflect.KClass
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.LoggedNetworkString
import org.wpilib.command3.Trigger

/**
 * One part of the robot that can be automated in different ways. Its levels are
 * the `object`s of the sealed interface [L] (see [AutomationLevel]); the
 * behaviour lives in the levels, so code asks the current level what to do:
 * ```kotlin
 * object ShootingAutomation :
 *     Automation<ShootingLevel>("Shooting", default = AutoAim, fallback = Manual)
 *
 * val angle = ShootingAutomation { hoodAngle(distance) }
 * ShootingAutomation.trigger { tracksTarget }.whileTrue(turret.track())
 * ShootingAutomation.whileIn<ShootingLevel.AutoFire>().and(ready).onTrue(shoot())
 * ShootingAutomation.overrideWhile({ !vision.connected }, "No vision", Manual)
 * ```
 *
 * The [requested] level comes from the dashboard
 * (`Automation/<name>/Requested`) or from code. The [level] in effect is the
 * requested one unless an override is active: the first active [overrideWhile],
 * else [fallback] while [Automations.fallbackAllWhile] holds.
 *
 * @param default The level at startup.
 * @param fallback The level that every automation drops to when
 *   [Automations.fallbackAllWhile] holds, usually the most manual one.
 * @param order Levels to list first on the dashboard, in this order. The others
 *   follow in the order reflection gives (alphabetical).
 * @param type The sealed interface [L]. Found on its own when the automation
 *   extends `Automation<L>` directly.
 */
abstract class Automation<L : AutomationLevel>(
    val name: String,
    val default: L,
    val fallback: L = default,
    order: List<L> = emptyList(),
    type: KClass<L>? = null,
) {
    private class Override<L>(val level: L, val active: () -> Boolean)

    private val overrides = linkedMapOf<String, Override<L>>()

    /** The sealed interface of the levels. */
    val type: KClass<L> = type ?: levelType()

    /** Every `object` level: [order] first, then the rest. */
    @Suppress("UNCHECKED_CAST")
    val levels: List<L> =
        (order + objectsOf(this.type).map { it as L }).distinct()

    init {
        require(this.type.isSealed) {
            "$name's level type ${this.type} isn't sealed"
        }
        require(levels.isNotEmpty()) { "$name has no object levels" }
        require(levels.map { it.label }.toSet().size == levels.size) {
            "$name has two levels with the same label: $levels"
        }
        Automations.register(this)
    }

    /** The level asked for, before overrides. */
    var requested: L = default

    /** The level in effect. */
    val level: L
        get() =
            overrides.values.firstOrNull { it.active() }?.level
                ?: if (Automations.isFallingBack()) fallback else requested

    /** Runs [block] on the level in effect: `Shooting { hoodAngle(d) }`. */
    inline operator fun <T> invoke(block: L.() -> T): T = level.block()

    /** Whether the level in effect is [level]. */
    fun isAt(level: L): Boolean = this.level == level

    /** Whether the level in effect is an [S], a level or a group of levels. */
    inline fun <reified S : L> isIn(): Boolean = level is S

    /** True while the level in effect is [level]. */
    fun at(level: L): Trigger = Trigger { isAt(level) }

    /** True while the level in effect is an [S]. */
    inline fun <reified S : L> whileIn(): Trigger = Trigger { isIn<S>() }

    /** True while [predicate] holds for the level in effect. */
    fun trigger(predicate: L.() -> Boolean): Trigger = Trigger {
        level.predicate()
    }

    /**
     * Uses [level] instead of the requested one while [condition] holds, e.g.
     * while a sensor is down. The first active override, in the order they were
     * added, wins. Adding one with the same [reason] replaces it.
     */
    fun overrideWhile(condition: () -> Boolean, reason: String, level: L) {
        overrides[reason] = Override(level, condition)
    }

    /** Uses [level] until [removeOverride] with [reason]. */
    fun override(reason: String, level: L) =
        overrideWhile({ true }, reason, level)

    fun removeOverride(reason: String) {
        overrides.remove(reason)
    }

    fun levelNamed(label: String): L? = levels.firstOrNull { it.label == label }

    private var applied: L? = null

    /**
     * Calls [AutomationLevel.onExit] and [AutomationLevel.onEnter] on a change.
     */
    fun updateLevel() {
        val current = level
        if (current != applied) {
            applied?.onExit()
            applied = current
            current.onEnter()
        }
    }

    private val selection by lazy {
        LoggedNetworkString("$TABLE/$name/Requested", requested.label)
    }
    private var lastSelected: String? = null

    /** Syncs with the dashboard, runs level changes and logs. */
    fun periodic() {
        val selected = selection.get()
        if (selected != lastSelected)
            levelNamed(selected)?.let { requested = it }
        if (selected != requested.label) selection.set(requested.label)
        lastSelected = requested.label

        updateLevel()

        val prefix = "$TABLE/$name"
        Logger.recordOutput("$prefix/Level", level.label)
        Logger.recordOutput("$prefix/RequestedLevel", requested.label)
        Logger.recordOutput(
            "$prefix/Options",
            levels.map { it.label }.toTypedArray<String>(),
        )
        Logger.recordOutput(
            "$prefix/ActiveOverrides",
            overrides
                .filterValues { it.active() }
                .map { (reason, o) -> "$reason (${o.level.label})" }
                .toTypedArray<String>(),
        )
    }

    override fun toString() = "Automation($name: ${level.label})"

    /** `L` from `object X : Automation<L>(...)`. */
    @Suppress("UNCHECKED_CAST")
    private fun levelType(): KClass<L> =
        this::class
            .supertypes
            .firstOrNull { it.classifier == Automation::class }
            ?.arguments
            ?.firstOrNull()
            ?.type
            ?.classifier as? KClass<L>
            ?: error("Can't tell $name's level type; pass it as `type`")

    companion object {
        internal const val TABLE = "Automation"

        /** The `object`s under a sealed type, depth first. */
        private fun objectsOf(type: KClass<*>): List<Any> =
            type.sealedSubclasses
                .flatMap { sub ->
                    sub.objectInstance?.let { listOf(it) }
                        ?: if (sub.isSealed) objectsOf(sub) else emptyList()
                }
                .distinct()
    }
}
