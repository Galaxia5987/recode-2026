package frc.robot.lib.automation

import frc.robot.lib.extensions.periodic
import frc.robot.lib.logged_output.LoggedOutputManager
import kotlin.reflect.KClass
import org.team5987.annotation.LogLevel

/**
 * Picks the level in use, [current], from its [levels]:
 * 1. The level the override returns, if it returns one.
 * 2. Otherwise, the most automated level that is available
 *    ([AutomationLevel.available]).
 * 3. Otherwise, the first level.
 *
 * The choice is made once per loop, so every reader in a loop sees the same
 * level. It is logged, with its [Reason], at `Automation/<name>/Level` and
 * `Automation/<name>/Reason` through [LoggedOutputManager].
 *
 * Create one with the `Automation(name, levels..., override)` function. See
 * README.md for examples.
 */
class Automation<L : AutomationLevel>
@PublishedApi
internal constructor(
    val name: String,
    type: KClass<L>,
    levels: List<L>,
    private val override: () -> L?,
) {
    /** Every level, least automated first. */
    val levels: List<L> = levels

    /** Why a level is the one in use. */
    sealed interface Reason {
        /** The override returned it. */
        data object Forced : Reason

        /** It is the most automated available level. */
        data object Available : Reason

        /** No level is available, so the first is used. */
        data object Fallback : Reason
    }

    /** The level in use and why. */
    data class Selection<L : AutomationLevel>(val level: L, val reason: Reason)

    init {
        require(levels.isNotEmpty()) { "Automation $name needs a level" }
        require(levels.distinct().size == levels.size) {
            "Automation $name lists a level twice: $levels"
        }
        require(type.isSealed) {
            "Automation $name: ${type.simpleName} isn't sealed. Name the " +
                "levels' sealed interface: Automation<MyLevel>(...)"
        }
        // Reading every object also creates it, so none is created mid-match.
        val missing = objectsOf(type, name) - levels.toSet()
        require(missing.isEmpty()) {
            "Automation $name doesn't list ${missing.map(::labelOf)}"
        }
    }

    /** The level in use this loop and why. */
    val selection: Selection<L> by periodic {
        override()?.let { Selection(it, Reason.Forced) }
            ?: levels
                .lastOrNull { it.available.asBoolean }
                ?.let {
                    Selection(it, Reason.Available)
                }
            ?: Selection(levels.first(), Reason.Fallback)
    }

    /** The level in use this loop. */
    val current: L
        get() = selection.level

    /** Whether the current level is [level] or more automated. */
    fun atLeast(level: L): Boolean =
        levels.indexOf(current) >= levels.indexOf(level)

    private val loggedLevel: String
        get() = labelOf(current)

    private val loggedReason: String
        get() = labelOf(selection.reason)

    init {
        LoggedOutputManager.registerField(
            "$TABLE/$name/Level",
            LogLevel.COMP,
            this::loggedLevel,
        )
        LoggedOutputManager.registerField(
            "$TABLE/$name/Reason",
            LogLevel.COMP,
            this::loggedReason,
        )
    }

    private companion object {
        const val TABLE = "Automation"

        fun labelOf(value: Any): String =
            value::class.simpleName ?: value.toString()

        /**
         * Every `object` under the sealed [type]. Fails on a subtype that is
         * neither an object nor sealed, since it couldn't be listed.
         */
        fun objectsOf(type: KClass<*>, name: String): Set<Any> =
            type.sealedSubclasses.flatMapTo(mutableSetOf()) { sub ->
                sub.objectInstance?.let { setOf(it) }
                    ?: if (sub.isSealed) objectsOf(sub, name)
                    else
                        throw IllegalArgumentException(
                            "Automation $name: level ${sub.simpleName} must " +
                                "be an object (or a sealed group of objects)"
                        )
            }
    }
}

/**
 * Creates an [Automation] over the sealed interface [L].
 *
 * @param name The name in the log.
 * @param levels Every object level of [L], least automated first.
 * @param override Returns the level to use whatever is available, or null to
 *   pick by availability.
 */
inline fun <reified L : AutomationLevel> Automation(
    name: String,
    vararg levels: L,
    noinline override: () -> L? = { null },
): Automation<L> = Automation(name, L::class, levels.toList(), override)
