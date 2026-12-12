package frc.robot.lib.automation

/**
 * A level of one [Automation].
 *
 * Each automation declares a sealed interface of its own that extends this one,
 * with whatever members its levels need, and implements it with `object`s. An
 * object can just implement the interface's members, or add members of its own:
 * ```kotlin
 * sealed interface ShootingLevel : AutomationLevel {
 *     val tracksTarget: Boolean
 *     fun hoodAngle(distance: Distance): Angle
 *
 *     data object Manual : ShootingLevel {
 *         override val tracksTarget = false
 *         override fun hoodAngle(distance: Distance) = HOOD_PRESET
 *     }
 *
 *     data object AutoFire : ShootingLevel {
 *         override val tracksTarget = true
 *         override fun hoodAngle(distance: Distance) = table.hoodAngle(distance)
 *         val readyDebounce = 0.1.sec // only this level has it
 *     }
 * }
 * ```
 *
 * Levels can be grouped by nesting sealed interfaces (`sealed interface
 * Automatic : ShootingLevel`), with members shared by the group. A `when` over
 * the interface is checked for exhaustiveness, like an enum.
 *
 * Every `object` under the sealed interface can be picked on the dashboard. A
 * level can also be a class with parameters; those are set from code only.
 */
interface AutomationLevel {
    /** The name shown on the dashboard and in the log. */
    val label: String
        get() = this::class.simpleName ?: toString()

    /** Called when this level comes into effect. */
    fun onEnter() {}

    /** Called when another level takes over from this one. */
    fun onExit() {}
}
