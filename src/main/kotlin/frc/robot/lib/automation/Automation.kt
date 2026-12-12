package frc.robot.lib.automation

/**
 * The levels of one automation, least automated first. Meant to be the
 * companion of the levels' sealed interface (see [AutomationLevel]), so the
 * interface itself answers `ShootingLevel.current`.
 *
 * If no level is available, the first is used.
 *
 * @param levels Every level, least automated first. A lambda, because the level
 *   objects aren't created yet when the companion is.
 */
abstract class Automation<L : AutomationLevel<L>>(levels: () -> List<L>) {
    val levels: List<L> by lazy {
        levels().also {
            require(it.isNotEmpty()) { "An automation needs a level" }
            require(it.distinct().size == it.size) {
                "A level is listed twice: $it"
            }
        }
    }

    /** The most automated level that is available now. */
    val current: L
        get() = levels.lastOrNull { it.isAvailable() } ?: levels.first()

    /** Whether the level in use is [level] or more automated. */
    fun atLeast(level: L): Boolean = current.atLeast(level)

    /** The position of [level], 0 for the least automated. */
    fun rankOf(level: AutomationLevel<L>): Int {
        val rank = levels.indexOfFirst { it === level }
        require(rank >= 0) { "$level isn't listed in its automation" }
        return rank
    }
}
