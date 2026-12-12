package frc.robot.lib.automation

/**
 * A level of automation. Declare the levels as a sealed interface implemented
 * by objects, with an [Automation] companion that lists them from least to most
 * automated. An object may add members of its own or only implement
 * [isAvailable]:
 * ```kotlin
 * sealed interface ShootingLevel : AutomationLevel<ShootingLevel> {
 *     override val automation get() = ShootingLevel
 *
 *     data object Manual : ShootingLevel {
 *         override fun isAvailable() = true
 *     }
 *
 *     data object AutoAim : ShootingLevel {
 *         override fun isAvailable() = vision.hasTarget
 *     }
 *
 *     data object AutoFire : ShootingLevel {
 *         override fun isAvailable() = AutoAim.isAvailable() && autoFireAllowed
 *         val readyDebounce = 0.1.sec
 *     }
 *
 *     companion object : Automation<ShootingLevel>({ listOf(Manual, AutoAim, AutoFire) })
 * }
 *
 * ShootingLevel.current               // the level in use
 * ShootingLevel.atLeast(AutoAim)      // is the level in use AutoAim or above?
 * val level: ShootingLevel = AutoAim  // a level on its own
 * level.atLeast(Manual); level >= Manual; AutoFire.isActive
 * ```
 */
interface AutomationLevel<L : AutomationLevel<L>> : Comparable<L> {
    /**
     * The automation this level belongs to: the sealed interface's companion.
     */
    val automation: Automation<L>

    /** Whether this level can be used right now. */
    fun isAvailable(): Boolean

    /** Whether this level is the one in use. */
    val isActive: Boolean
        get() = automation.current === this

    /** Whether this level is [other] or more automated. */
    fun atLeast(other: L): Boolean = this >= other

    override fun compareTo(other: L): Int =
        automation.rankOf(this).compareTo(automation.rankOf(other))
}
