package frc.robot.lib.automation

import kotlin.reflect.KClass
import kotlin.reflect.full.allSuperclasses
import kotlin.reflect.full.isSubclassOf

/**
 * Picks the level in use from its [levels]:
 * 1. The least automated level that is forced ([AutomationLevel.isForced]).
 * 2. Otherwise, the most automated level that is available
 *    ([AutomationLevel.isAvailable]).
 * 3. Otherwise, the first level.
 *
 * ```kotlin
 * val shooting = Automation(Manual, AutoAim, AutoFire)
 *
 * if (shooting.atLeast(AutoAim)) turret.track()
 * when (val level = shooting.current) {
 *     Manual -> ...
 *     AutoAim -> ...
 *     AutoFire -> fireAfter(level.readyDebounce)
 * }
 * ```
 *
 * Creating an automation creates every `object` level of its sealed interface,
 * including levels not passed to it, so none is first created in the middle of
 * a match.
 *
 * @param levels Every level, least automated first.
 */
class Automation<L : AutomationLevel>(vararg levels: L) {
    val levels: List<L> = levels.toList()

    init {
        require(this.levels.isNotEmpty()) { "An automation needs a level" }
        require(this.levels.distinct().size == this.levels.size) {
            "A level is listed twice: ${this.levels}"
        }
        initializeObjects(sealedType(this.levels))
    }

    /** The level in use now. */
    val current: L
        get() =
            levels.firstOrNull { it.isForced() }
                ?: levels.lastOrNull { it.isAvailable() }
                ?: levels.first()

    /** Whether the current level is [level] or more automated. */
    fun atLeast(level: L): Boolean =
        levels.indexOf(current) >= levels.indexOf(level)

    private companion object {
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
