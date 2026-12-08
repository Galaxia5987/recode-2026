package frc.robot.lib.extensions

import java.util.function.BooleanSupplier
import org.wpilib.command3.Command
import org.wpilib.command3.Trigger
import org.wpilib.units.measure.Time

/*
 * Trigger extensions that work on any condition, not just on a [Trigger]:
 * every [BooleanSupplier] and every `() -> Boolean` lambda is implicitly turned
 * into a [Trigger] (bound to the default scheduler) when one is needed.
 *
 * ```kotlin
 * (!{ intake.hasNote } and { shooter.atSpeed })
 *     .onTrue(commandA())
 *     .onTrue(commandB(), commandC())
 * ```
 *
 * Note that infix calls bind more loosely than `.` calls, so
 * `a and b.onTrue(x)` binds `x` to `b` only; wrap the condition in parentheses.
 * The same goes for a statement that starts with a lambda, `({ a }).onTrue(x)`,
 * which Kotlin would otherwise read as a trailing lambda of the line before.
 *
 * Like any command-based [Trigger], the result reads its condition once per
 * scheduler cycle, so its value only changes when the scheduler runs.
 *
 * Kotlin lambdas are not [BooleanSupplier]s as receivers, which is why every
 * extension below has a `() -> Boolean` overload. As arguments they are
 * converted automatically, so `{ a } and { b }` works as is.
 */

/** Turns any condition into a [Trigger], reusing it if it already is one. */
fun BooleanSupplier.toTrigger(): Trigger = this as? Trigger ?: Trigger(this)

/** Turns a lambda condition into a [Trigger]. */
fun (() -> Boolean).toTrigger(): Trigger = Trigger(BooleanSupplier(this))

// --- Logic ---

operator fun Trigger.not(): Trigger = this.negate()

operator fun BooleanSupplier.not(): Trigger = toTrigger().negate()

operator fun (() -> Boolean).not(): Trigger = toTrigger().negate()

infix fun BooleanSupplier.and(other: BooleanSupplier): Trigger =
    toTrigger().and(other)

infix fun (() -> Boolean).and(other: BooleanSupplier): Trigger =
    toTrigger().and(other)

infix fun BooleanSupplier.or(other: BooleanSupplier): Trigger =
    toTrigger().or(other)

infix fun (() -> Boolean).or(other: BooleanSupplier): Trigger =
    toTrigger().or(other)

fun Trigger.and(vararg trigger: BooleanSupplier): Trigger =
    trigger.fold(this) { baseTrigger, trigger -> baseTrigger.and(trigger) }

fun Trigger.or(vararg trigger: BooleanSupplier): Trigger =
    trigger.fold(this) { baseTrigger, trigger -> baseTrigger.or(trigger) }

// --- Timing ---

operator fun Trigger.get(time: Time) = this.debounce(time)

fun Trigger.debounce(seconds: Time) = this[seconds]

// --- Bindings: one or more commands in one call ---
//
// Each binding takes `first` plus `vararg rest` so that binding no command at
// all, `trigger.onTrue()`, is a compile error. On a [Trigger] a single command
// resolves to the member function; these extensions cover two or more, and any
// number on a [BooleanSupplier] or lambda.

private inline fun Trigger.bindAll(
    first: Command,
    rest: Array<out Command>,
    bind: Trigger.(Command) -> Trigger,
): Trigger = apply {
    bind(first)
    rest.forEach { bind(it) }
}

fun Trigger.onTrue(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { onTrue(it) }

fun BooleanSupplier.onTrue(first: Command, vararg rest: Command): Trigger =
    toTrigger().onTrue(first, *rest)

fun (() -> Boolean).onTrue(first: Command, vararg rest: Command): Trigger =
    toTrigger().onTrue(first, *rest)

fun Trigger.onFalse(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { onFalse(it) }

fun BooleanSupplier.onFalse(first: Command, vararg rest: Command): Trigger =
    toTrigger().onFalse(first, *rest)

fun (() -> Boolean).onFalse(first: Command, vararg rest: Command): Trigger =
    toTrigger().onFalse(first, *rest)

fun Trigger.whileTrue(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { whileTrue(it) }

fun BooleanSupplier.whileTrue(first: Command, vararg rest: Command): Trigger =
    toTrigger().whileTrue(first, *rest)

fun (() -> Boolean).whileTrue(first: Command, vararg rest: Command): Trigger =
    toTrigger().whileTrue(first, *rest)

fun Trigger.whileFalse(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { whileFalse(it) }

fun BooleanSupplier.whileFalse(first: Command, vararg rest: Command): Trigger =
    toTrigger().whileFalse(first, *rest)

fun (() -> Boolean).whileFalse(first: Command, vararg rest: Command): Trigger =
    toTrigger().whileFalse(first, *rest)

fun Trigger.toggleOnTrue(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { toggleOnTrue(it) }

fun BooleanSupplier.toggleOnTrue(
    first: Command,
    vararg rest: Command,
): Trigger = toTrigger().toggleOnTrue(first, *rest)

fun (() -> Boolean).toggleOnTrue(
    first: Command,
    vararg rest: Command,
): Trigger = toTrigger().toggleOnTrue(first, *rest)

fun Trigger.toggleOnFalse(first: Command, vararg rest: Command): Trigger =
    bindAll(first, rest) { toggleOnFalse(it) }

fun BooleanSupplier.toggleOnFalse(
    first: Command,
    vararg rest: Command,
): Trigger = toTrigger().toggleOnFalse(first, *rest)

fun (() -> Boolean).toggleOnFalse(
    first: Command,
    vararg rest: Command,
): Trigger = toTrigger().toggleOnFalse(first, *rest)
