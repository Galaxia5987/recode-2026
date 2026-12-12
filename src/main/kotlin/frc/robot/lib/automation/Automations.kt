package frc.robot.lib.automation

import org.littletonrobotics.junction.Logger

/**
 * Every [Automation] on the robot. Each one registers itself when its object is
 * first used, so reference them once at startup.
 */
object Automations {
    private val registered = linkedMapOf<String, Automation<*>>()
    private val globalLimits = linkedMapOf<String, () -> Boolean>()

    val all: Collection<Automation<*>>
        get() = registered.values

    internal fun register(automation: Automation<*>) {
        require(registered.putIfAbsent(automation.name, automation) == null) {
            "Two automations are named ${automation.name}"
        }
    }

    /**
     * Drops every automation to its lowest level while [condition] holds, e.g.
     * a driver override button.
     */
    fun limitAllWhile(condition: () -> Boolean, reason: String) {
        globalLimits[reason] = condition
    }

    fun removeGlobalLimit(reason: String) {
        globalLimits.remove(reason)
    }

    fun isLimited(): Boolean = globalLimits.values.any { it() }

    /** Call once a loop, before the scheduler runs. */
    fun periodic() {
        all.forEach { it.periodic() }
        Logger.recordOutput(
            "${Automation.TABLE}/GlobalLimits",
            globalLimits.filterValues { it() }.keys.toTypedArray<String>(),
        )
    }
}
