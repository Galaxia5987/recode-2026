package frc.robot.lib.automation

/**
 * Picks the most automated of its [levels] that is available.
 *
 * ```kotlin
 * val shooting = Automation(Manual, AutoAim, AutoFire)
 *
 * if (shooting.atLeast(AutoAim)) turret.track()
 * when (val level = shooting.level) {
 *     Manual -> ...
 *     AutoAim -> ...
 *     AutoFire -> fireAfter(level.readyDebounce)
 * }
 * ```
 *
 * @param levels Every level, least automated first. If none is available, the
 *   first is used.
 */
class Automation<L : AutomationLevel>(vararg levels: L) {
    val levels: List<L> = levels.toList()

    init {
        require(this.levels.isNotEmpty()) { "An automation needs a level" }
        require(this.levels.distinct().size == this.levels.size) {
            "A level is listed twice: ${this.levels}"
        }
    }

    /** The most automated level that is available now. */
    val level: L
        get() = levels.lastOrNull { it.isAvailable() } ?: levels.first()

    /** Whether the current level is [level] or more automated. */
    fun atLeast(level: L): Boolean =
        levels.indexOf(this.level) >= levels.indexOf(level)
}
