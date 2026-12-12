package frc.robot.lib.automation

/**
 * A level of an [Automation]. Declare the levels as a sealed interface that
 * extends this one, implemented by objects. An object may add members of its
 * own or only implement [isAvailable]:
 * ```kotlin
 * sealed interface ShootingLevel : AutomationLevel {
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
 * }
 * ```
 */
interface AutomationLevel {
    /** Whether this level can be used right now. */
    fun isAvailable(): Boolean
}
