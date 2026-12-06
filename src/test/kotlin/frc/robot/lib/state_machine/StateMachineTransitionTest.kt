package frc.robot.lib.state_machine

import frc.robot.lib.commands.named
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import org.wpilib.command3.Scheduler

class StateMachineTransitionTest {
    private enum class S {
        A,
        B,
    }

    private fun poll() = Scheduler.getDefault().defaultEventLoop.poll()

    @Test
    fun `the reason keeps the values from the moment the transition fired`() {
        var hasBall = false
        var atSetpoint = true
        lateinit var condition: frc.robot.lib.commands.NamedTrigger
        val machine =
            buildStateMachine<S>("Test") {
                condition = ({ hasBall } and { atSetpoint }) named "ready"
            }
        val transition = machine.Transition({ error("not entered") }, condition)

        assertEquals("ready", transition.reason)
        poll()
        assertEquals(false, transition.shouldTransition())

        hasBall = true
        poll()
        assertEquals(true, transition.shouldTransition())
        assertEquals("ready: (true && true)", transition.reason)

        // Logged one cycle later, after the operands changed.
        atSetpoint = false
        poll()
        assertEquals("ready: (true && true)", transition.reason)
    }

    @Test
    fun `combinations in the builder are named triggers`() {
        buildStateMachine<S>("Scope") {
            assertIs<frc.robot.lib.commands.NamedTrigger>(
                { true } and { false }
            )
        }
    }
}
