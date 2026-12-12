package frc.robot.lib.automation

/**
 * A level of an [Automation]. Declare the levels as a sealed interface that
 * extends this one, implemented by objects. An object may add members of its
 * own, override [isAvailable] or [isForced], or neither:
 * ```kotlin
 * sealed interface ShootingLevel : AutomationLevel {
 *     data object Manual : ShootingLevel {
 *         override fun isForced() = operator.manualOverride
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
 * }
 * ```
 */
interface AutomationLevel {
    /**
     * Whether this level can be used right now. The most automated available
     * level is used, unless a level is forced. Available unless overridden.
     */
    fun isAvailable(): Boolean = true

    /**
     * Whether this level must be used right now, whatever is available. Takes
     * priority over [isAvailable]; if several levels are forced, the least
     * automated wins. Not forced unless overridden.
     */
    fun isForced(): Boolean = false
}
