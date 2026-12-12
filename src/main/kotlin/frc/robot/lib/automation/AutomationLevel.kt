package frc.robot.lib.automation

/**
 * A level of one [Automation]. Each automation declares its levels as a sealed
 * interface of `data object`s, used like an enum:
 * ```kotlin
 * sealed interface Level : AutomationLevel {
 *     data object Manual : Level
 *     data object AutoAim : Level
 *     data object AutoFire : Level
 * }
 * ```
 *
 * Unlike an enum, a level can carry its own data (a data object can override
 * properties, or a level can be a group: `sealed interface Aiming : Level`),
 * and `when` over the sealed interface is still checked for exhaustiveness. The
 * order of the levels, least automated first, is given to the [Automation].
 */
interface AutomationLevel {
    /** The name shown on the dashboard and in the log. */
    val label: String
        get() = this::class.simpleName ?: toString()
}
