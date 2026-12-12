package frc.robot.lib.automation

import kotlin.reflect.KClass
import kotlin.reflect.full.allSuperclasses
import kotlin.reflect.full.isSubclassOf
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Scheduler

/**
 * Picks the level in use, [current], from its [levels]:
 * 1. The level [override] returns, if it returns one.
 * 2. Otherwise, the most automated level that is available
 *    ([AutomationLevel.isAvailable]).
 * 3. Otherwise, the first level.
 *
 * ```kotlin
 * val shooting =
 *     Automation("Shooting", Manual, AutoAim, AutoFire) {
 *         if (driver.manualButton) Manual else null // null: no override
 *     }
 *
 * if (shooting.atLeast(AutoAim)) turret.track()
 * when (val level = shooting.current) {
 *     Manual -> ...
 *     AutoAim -> ...
 *     AutoFire -> fireAfter(level.readyDebounce)
 * }
 * ```
 *
 * Every loop, the level and the [Reason] it was picked are logged at
 * `Automation/<name>/Level` and `Automation/<name>/Reason`.
 *
 * Creating an automation creates every `object` level of its sealed interface,
 * including levels not passed to it, so none is first created in the middle of
 * a match.
 *
 * @param name The name in the log.
 * @param levels Every level, least automated first.
 * @param override Returns the level to use whatever is available, or null to
 *   pick by availability.
 */
class Automation<L : AutomationLevel>(
    val name: String,
    vararg levels: L,
    private val override: () -> L? = { null },
) {
    val levels: List<L> = levels.toList()

    /** Why a level is the one in use. */
    sealed interface Reason {
        /** [override] returned it. */
        data object Forced : Reason

        /** It is the most automated available level. */
        data object Available : Reason

        /** No level is available, so the first is used. */
        data object Fallback : Reason
    }

    /** The level in use and why. */
    data class Selection<L : AutomationLevel>(val level: L, val reason: Reason)

    init {
        require(this.levels.isNotEmpty()) { "An automation needs a level" }
        require(this.levels.distinct().size == this.levels.size) {
            "A level is listed twice: ${this.levels}"
        }
        initializeObjects(sealedType(this.levels))
        Scheduler.getDefault().addPeriodic(::log)
    }

    /** The level in use now and why. */
    val selection: Selection<L>
        get() {
            override()?.let {
                return Selection(it, Reason.Forced)
            }
            levels
                .lastOrNull { it.isAvailable() }
                ?.let {
                    return Selection(it, Reason.Available)
                }
            return Selection(levels.first(), Reason.Fallback)
        }

    /** The level in use now. */
    val current: L
        get() = selection.level

    /** Whether the current level is [level] or more automated. */
    fun atLeast(level: L): Boolean =
        levels.indexOf(current) >= levels.indexOf(level)

    private fun log() {
        val (level, reason) = selection
        Logger.recordOutput("$TABLE/$name/Level", level.toString())
        Logger.recordOutput("$TABLE/$name/Reason", reason.toString())
    }

    private companion object {
        const val TABLE = "Automation"

        /** The most general sealed type that every level implements. */
        fun sealedType(levels: List<AutomationLevel>): KClass<*>? {
            val candidates =
                levels.first()::class.allSuperclasses.filter { type ->
                    type.isSealed &&
                        type.isSubclassOf(AutomationLevel::class) &&
                        levels.all { type.isInstance(it) }
                }
            return candidates.firstOrNull { type ->
                candidates.none { it != type && type.isSubclassOf(it) }
            }
        }

        /** Creates every `object` under [type]: reading it runs its init. */
        fun initializeObjects(type: KClass<*>?) {
            type?.sealedSubclasses?.forEach { sub ->
                if (sub.objectInstance == null) initializeObjects(sub)
            }
        }
    }
}
