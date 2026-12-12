package frc.robot.lib.automation

/**
 * A level of an [Automation]. Declare the levels as a sealed interface that
 * extends this one, implemented by objects. An object may add members of its
 * own, override [isAvailable], or neither. To use a level whatever is
 * available, give the [Automation] an override.
 *
 * ```kotlin
 * sealed interface ShootingLevel : AutomationLevel {
 *     data object Manual : ShootingLevel
 *
 *     data object AutoAim : ShootingLevel {
 *         override fun isAvailable() = vision.hasTarget
 *     }
 *
 *     data object AutoFire : ShootingLevel {
 *         override fun isAvailable() = AutoAim.isAvailable() && autoFireAllowed
 *         val readyDebounce = 0.1.sec
 *     }
 * }
 * ```
 */
interface AutomationLevel {
    /**
     * Whether this level can be used right now. The most automated available
     * level is used, unless the [Automation]'s override returns a level.
     * Available unless overridden.
     */
    fun isAvailable(): Boolean = true
}
