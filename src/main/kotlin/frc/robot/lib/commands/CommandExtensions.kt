package frc.robot.lib.commands

import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.sec
import org.wpilib.command3.Command
import org.wpilib.command3.Coroutine
import org.wpilib.command3.Mechanism
import org.wpilib.command3.NeedsNameBuilderStage
import org.wpilib.command3.Scheduler
import org.wpilib.command3.Trigger
import org.wpilib.system.Timer
import org.wpilib.units.measure.Time

interface Cancellable {
    fun onCancel()
}

/**
 * A typealias for a command that hasn't finished it's building. This command
 * cannot be scheduled and `.named` must be called.
 */
typealias UnnamedCommand = NeedsNameBuilderStage

fun emptyCommand(): Command =
    Command.noRequirements(Coroutine::park)
        .withPriority(Command.LOWEST_PRIORITY)
        .named("EmptyCommand")

context(coroutine: Coroutine)
operator fun Command.unaryPlus() = coroutine.await(this)

context(coroutine: Coroutine)
operator fun List<Command>.unaryPlus() =
    coroutine.awaitAll(*(this.toTypedArray()))

inline fun command(crossinline block: Coroutine.() -> Unit): UnnamedCommand {
    return Command.noRequirements { coroutine ->
        coroutine.block()
    }
}

inline operator fun Mechanism.invoke(
    crossinline block: Coroutine.() -> Unit
): UnnamedCommand {
    return this.run { coroutine ->
            coroutine.block()
        }
        .apply {
            if (this@invoke is Cancellable) {
                whenCanceled { onCancel() }
            }
        }
}

context(coroutine: Coroutine)
fun Trigger.waitUntil() {
    do {
        coroutine.yield()
    } while (!this.asBoolean)
}

/**
 * A trigger that is active when this one is, or once [timeout] has passed, so
 * waiting for it can't get stuck: `atSetpoint.withTimeout(2.sec).waitUntil()`.
 *
 * The time starts when this is called, so call it inside the command that waits
 * for it instead of storing the result in a property.
 */
fun Trigger.withTimeout(timeout: Time): Trigger {
    val endTime = Timer.getTimestamp() + timeout[sec]
    return or { Timer.getTimestamp() >= endTime }
}

fun Trigger.onChange(command: Command): Trigger {
    onFalse(command)
    onTrue(command)
    return this
}

fun Trigger.onChange(runnable: (state: Boolean) -> Unit) {
    onFalse(command { runnable(false) }.named("onChangeFalse"))
    onTrue(command { runnable(true) }.named("onChangeTrue"))
}

context(coroutine: Coroutine)
fun Command.fork() {
    coroutine.fork(this)
}

fun Command.schedule() {
    Scheduler.getDefault().schedule(this)
}

fun Command.onlyIf(predicate: () -> Boolean): Command {
    return command {
            if (predicate()) {
                +this@onlyIf
            }
        }
        .named(this.name() + "/onlyIf")
}

fun Command.unless(predicate: () -> Boolean): Command {
    return command {
            if (!predicate()) {
                +this@unless
            }
        }
        .named(this.name() + "/unless")
}
