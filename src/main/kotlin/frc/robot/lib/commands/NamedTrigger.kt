package frc.robot.lib.commands

import java.util.function.BooleanSupplier
import org.wpilib.command3.Trigger
import org.wpilib.math.filter.Debouncer
import org.wpilib.units.measure.Time

/**
 * A [Trigger] that carries a human-readable [reason], used by the state machine
 * to log why a transition fired.
 *
 * Every [Trigger] method that returns a new trigger returns a [NamedTrigger]
 * with a name derived from this one (`a && b`, `!a`, `a (rising edge)`).
 */
open class NamedTrigger(val reason: String, condition: BooleanSupplier) :
    Trigger(condition) {

    override infix fun and(other: BooleanSupplier): NamedTrigger =
        NamedTrigger("($reason && ${other.reason})", super.and(other))

    override infix fun or(other: BooleanSupplier): NamedTrigger =
        NamedTrigger("($reason || ${other.reason})", super.or(other))

    override fun negate(): NamedTrigger =
        NamedTrigger("!$reason", super.negate())

    override fun debounce(duration: Time): NamedTrigger =
        NamedTrigger(
            "$reason (debounced ${duration.toShortString()})",
            super.debounce(duration),
        )

    override fun debounce(
        duration: Time,
        type: Debouncer.DebounceType,
    ): NamedTrigger =
        NamedTrigger(
            "$reason (debounced ${duration.toShortString()}, $type)",
            super.debounce(duration, type),
        )

    override fun risingEdge(): NamedTrigger =
        NamedTrigger("$reason (rising edge)", super.risingEdge())

    override fun fallingEdge(): NamedTrigger =
        NamedTrigger("$reason (falling edge)", super.fallingEdge())

    override fun multiPress(count: Int, window: Time): NamedTrigger =
        NamedTrigger(
            "$reason (pressed ${count}x in ${window.toShortString()})",
            super.multiPress(count, window),
        )

    override fun toString(): String = reason
}

/** The [NamedTrigger.reason], or `?` for an unnamed condition. */
private val BooleanSupplier.reason: String
    get() = (this as? NamedTrigger)?.reason ?: "?"

/**
 * Names a trigger or any other condition: `intake.jammedTrigger named
 * "jammed"`.
 */
infix fun BooleanSupplier.named(reason: String): NamedTrigger =
    NamedTrigger(reason, this)

/**
 * Names a lambda condition: `IDLE on ({ shooting } named "shoot") switchTo X`.
 */
infix fun (() -> Boolean).named(reason: String): NamedTrigger =
    NamedTrigger(reason, BooleanSupplier(this))

/** `!trigger` that keeps the name: `!(jammed named "jammed")` is `!jammed`. */
operator fun NamedTrigger.not(): NamedTrigger = negate()
