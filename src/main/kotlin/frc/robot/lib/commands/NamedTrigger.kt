package frc.robot.lib.commands

import java.util.function.BooleanSupplier
import org.wpilib.command3.Trigger
import org.wpilib.math.filter.Debouncer
import org.wpilib.units.measure.Time

/**
 * A [Trigger] that remembers how it was built, used by the state machine to log
 * why a transition fired.
 *
 * Combining named triggers keeps their structure: `(a and b) named "ready"` has
 * the [reason] `ready`, and [explain] adds the value of every operand, `ready:
 * (has ball (true) && false)`. Operands that were never named show only their
 * value; their position in the expression says which one it is.
 *
 * Every operand is a [Trigger] of its own, polled once per scheduler cycle
 * before the triggers built from it, so reading an operand's value for the log
 * never runs its condition again, and a stateful trigger such as a debounce or
 * an edge is not advanced by logging it.
 */
open class NamedTrigger
private constructor(
    private val label: String?,
    private val node: Node,
    condition: BooleanSupplier,
) : Trigger(condition) {

    /** A condition with a name: `NamedTrigger("jammed") { intake.jammed }`. */
    constructor(
        reason: String,
        condition: BooleanSupplier,
    ) : this(reason, Node.Leaf, condition)

    private sealed interface Node {
        data object Leaf : Node

        class Binary(
            val left: NamedTrigger,
            val op: String,
            val right: NamedTrigger,
        ) : Node

        class Not(val inner: NamedTrigger) : Node

        /** A filter on [inner], such as a debounce or an edge. */
        class Filter(val inner: NamedTrigger, val description: String) : Node
    }

    /** The name, without values: `ready`, or `(has ball && ?)` if unnamed. */
    val reason: String
        get() = label ?: formula { it.reason }

    /**
     * The name with the current value of every operand: `ready: (has ball
     * (true) && false)`. A named trigger with no operands is just its name.
     */
    fun explain(): String =
        when {
            label == null -> operand()
            node is Node.Leaf -> label
            else -> "$label: ${formula { it.operand() }}"
        }

    /**
     * How this trigger reads inside a bigger expression. An unnamed filter
     * shows its own output next to its description, `has piece (true) (rising
     * edge: false)`, since it can differ from its input's value.
     */
    private fun operand(): String =
        when {
            label != null -> "$label ($asBoolean)"
            node is Node.Leaf -> "$asBoolean"
            node is Node.Filter ->
                "${node.inner.operand()} (${node.description}: $asBoolean)"
            else -> formula { it.operand() }
        }

    private fun formula(child: (NamedTrigger) -> String): String =
        when (node) {
            Node.Leaf -> "?"
            is Node.Binary ->
                "(${child(node.left)} ${node.op} ${child(node.right)})"
            is Node.Not -> "!${child(node.inner)}"
            is Node.Filter -> "${child(node.inner)} (${node.description})"
        }

    /** The same trigger under a new name, keeping its operands. */
    infix fun named(reason: String): NamedTrigger =
        NamedTrigger(reason, node, this)

    override infix fun and(other: BooleanSupplier): NamedTrigger {
        val right = other.toNamed()
        return NamedTrigger(null, Node.Binary(this, "&&", right)) {
            asBoolean && right.asBoolean
        }
    }

    override infix fun or(other: BooleanSupplier): NamedTrigger {
        val right = other.toNamed()
        return NamedTrigger(null, Node.Binary(this, "||", right)) {
            asBoolean || right.asBoolean
        }
    }

    override fun negate(): NamedTrigger =
        NamedTrigger(null, Node.Not(this)) { !asBoolean }

    private fun filtered(description: String, trigger: Trigger) =
        NamedTrigger(null, Node.Filter(this, description), trigger)

    override fun debounce(duration: Time): NamedTrigger =
        filtered(
            "debounced ${duration.toShortString()}",
            super.debounce(duration),
        )

    override fun debounce(
        duration: Time,
        type: Debouncer.DebounceType,
    ): NamedTrigger =
        filtered(
            "debounced ${duration.toShortString()}, $type",
            super.debounce(duration, type),
        )

    override fun risingEdge(): NamedTrigger =
        filtered("rising edge", super.risingEdge())

    override fun fallingEdge(): NamedTrigger =
        filtered("falling edge", super.fallingEdge())

    override fun multiPress(count: Int, window: Time): NamedTrigger =
        filtered(
            "pressed ${count}x in ${window.toShortString()}",
            super.multiPress(count, window),
        )

    override fun toString(): String = reason

    internal companion object {
        /** An unnamed operand: shown in the log by its value alone. */
        fun unnamed(condition: BooleanSupplier): NamedTrigger =
            NamedTrigger(null, Node.Leaf, condition)
    }
}

private fun BooleanSupplier.toNamed(): NamedTrigger =
    this as? NamedTrigger ?: NamedTrigger.unnamed(this)

/**
 * Names a trigger or any other condition: `intake.jammedTrigger named
 * "jammed"`. Naming a combined trigger keeps its operands for the log.
 */
infix fun BooleanSupplier.named(reason: String): NamedTrigger =
    (this as? NamedTrigger)?.named(reason) ?: NamedTrigger(reason, this)

/**
 * Names a lambda condition: `IDLE on ({ shooting } named "shoot") switchTo X`.
 */
infix fun (() -> Boolean).named(reason: String): NamedTrigger =
    NamedTrigger(reason, BooleanSupplier(this))

/** `!trigger` that keeps the name: `!(jammed named "jammed")` is `!jammed`. */
operator fun NamedTrigger.not(): NamedTrigger = negate()

/**
 * Inside this scope, `and`, `or` and `!` on lambdas and other conditions build
 * a [NamedTrigger] instead of a plain [Trigger], so `({ a } and { b }) named
 * "ready"` logs the value of each operand. The state machine DSL is such a
 * scope; everywhere else the same operators build plain triggers.
 *
 * A plain [Trigger] on the left keeps [Trigger.and] and [Trigger.or], since a
 * member always wins over an extension: name it first to log its operands.
 */
interface NamedTriggerScope {
    infix fun BooleanSupplier.and(other: BooleanSupplier): NamedTrigger =
        toNamed() and other

    infix fun (() -> Boolean).and(other: BooleanSupplier): NamedTrigger =
        BooleanSupplier(this).toNamed() and other

    infix fun BooleanSupplier.or(other: BooleanSupplier): NamedTrigger =
        toNamed() or other

    infix fun (() -> Boolean).or(other: BooleanSupplier): NamedTrigger =
        BooleanSupplier(this).toNamed() or other

    operator fun BooleanSupplier.not(): NamedTrigger = toNamed().negate()

    operator fun (() -> Boolean).not(): NamedTrigger =
        BooleanSupplier(this).toNamed().negate()
}
