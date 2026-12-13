package frc.robot.lib.automation

import org.wpilib.command3.Trigger

/**
 * A level of an [Automation]. Declare the levels as a sealed interface that
 * extends this one, implemented by objects. An object may add members of its
 * own, override [available], or neither. See README.md.
 */
interface AutomationLevel {
    /**
     * True while this level can be used. The most automated available level is
     * used, unless the [Automation]'s override returns a level. Always true
     * unless overridden.
     *
     * A [Trigger], so the scheduler reads it once per loop and it can be shaped
     * with the usual decorators, e.g. `Trigger { vision.hasTarget
     * }.debounce(0.2.sec)`. Assign it once (`override val available = ...`): a
     * trigger created in a getter is a new, never-polled trigger on every read,
     * and reads false.
     */
    val available: Trigger
        get() = ALWAYS

    private companion object {
        val ALWAYS = Trigger { true }
    }
}
