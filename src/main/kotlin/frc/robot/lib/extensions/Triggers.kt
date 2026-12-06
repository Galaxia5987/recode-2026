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

// --- Bindings: any number of commands in one call ---

private inline fun Trigger.bindAll(
    commands: Array<out Command>,
    bind: Trigger.(Command) -> Trigger,
): Trigger = commands.fold(this) { trigger, command -> trigger.bind(command) }

fun Trigger.onTrue(vararg commands: Command): Trigger =
    bindAll(commands) { onTrue(it) }

fun BooleanSupplier.onTrue(vararg commands: Command): Trigger =
    toTrigger().onTrue(*commands)

fun (() -> Boolean).onTrue(vararg commands: Command): Trigger =
    toTrigger().onTrue(*commands)

fun Trigger.onFalse(vararg commands: Command): Trigger =
    bindAll(commands) { onFalse(it) }

fun BooleanSupplier.onFalse(vararg commands: Command): Trigger =
    toTrigger().onFalse(*commands)

fun (() -> Boolean).onFalse(vararg commands: Command): Trigger =
    toTrigger().onFalse(*commands)

fun Trigger.whileTrue(vararg commands: Command): Trigger =
    bindAll(commands) { whileTrue(it) }

fun BooleanSupplier.whileTrue(vararg commands: Command): Trigger =
    toTrigger().whileTrue(*commands)

fun (() -> Boolean).whileTrue(vararg commands: Command): Trigger =
    toTrigger().whileTrue(*commands)

fun Trigger.whileFalse(vararg commands: Command): Trigger =
    bindAll(commands) { whileFalse(it) }

fun BooleanSupplier.whileFalse(vararg commands: Command): Trigger =
    toTrigger().whileFalse(*commands)

fun (() -> Boolean).whileFalse(vararg commands: Command): Trigger =
    toTrigger().whileFalse(*commands)

fun Trigger.toggleOnTrue(vararg commands: Command): Trigger =
    bindAll(commands) { toggleOnTrue(it) }

fun BooleanSupplier.toggleOnTrue(vararg commands: Command): Trigger =
    toTrigger().toggleOnTrue(*commands)

fun (() -> Boolean).toggleOnTrue(vararg commands: Command): Trigger =
    toTrigger().toggleOnTrue(*commands)

fun Trigger.toggleOnFalse(vararg commands: Command): Trigger =
    bindAll(commands) { toggleOnFalse(it) }

fun BooleanSupplier.toggleOnFalse(vararg commands: Command): Trigger =
    toTrigger().toggleOnFalse(*commands)

fun (() -> Boolean).toggleOnFalse(vararg commands: Command): Trigger =
    toTrigger().toggleOnFalse(*commands)
