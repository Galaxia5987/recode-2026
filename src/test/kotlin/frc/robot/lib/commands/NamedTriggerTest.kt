package frc.robot.lib.commands

import frc.robot.lib.extensions.and
import frc.robot.lib.extensions.or
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertTrue
import org.wpilib.command3.Scheduler
import org.wpilib.command3.Trigger
import org.wpilib.units.Units.Seconds

/**
 * Triggers read their condition once per scheduler cycle, so every check here
 * polls the default scheduler's event loop first.
 */
class NamedTriggerTest {
    private fun poll() = Scheduler.getDefault().defaultEventLoop.poll()

    /** A [NamedTriggerScope], as the state machine DSL is. */
    private fun <T> inScope(block: NamedTriggerScope.() -> T): T =
        object : NamedTriggerScope {}.block()

    @Test
    fun `reason is the name, explain adds every operand's value`() {
        var hasBall = true
        var atSetpoint = false
        val ready =
            ({
                hasBall
            } named "has ball") and ({ atSetpoint } named "at setpoint")

        poll()
        assertEquals("(has ball && at setpoint)", ready.reason)
        assertEquals(
            "(has ball (true) && at setpoint (false))",
            ready.explain(),
        )

        atSetpoint = true
        hasBall = false
        poll()
        assertEquals(
            "(has ball (false) && at setpoint (true))",
            ready.explain(),
        )
    }

    @Test
    fun `naming a combination keeps its unnamed operands`() {
        var a = true
        var b = false
        val ready = inScope { ({ a } and { b }) named "ready" }

        poll()
        assertFalse(ready.asBoolean)
        assertEquals("ready", ready.reason)
        assertEquals("ready: (true && false)", ready.explain())

        b = true
        poll()
        assertTrue(ready.asBoolean)
        assertEquals("ready: (true && true)", ready.explain())
    }

    @Test
    fun `a named combination reads as one operand inside a bigger one`() {
        var a = true
        var c = false
        val shoot =
            inScope { (({ a } and { true }) named "ready") or !{ c } } named
                "shoot"

        poll()
        assertTrue(shoot.asBoolean)
        assertEquals("shoot: (ready (true) || !false)", shoot.explain())
        a = false
        c = true
        poll()
        assertFalse(shoot.asBoolean)
    }

    @Test
    fun `filters keep the operand and say what they do`() {
        val held = { true } named "held"
        val debounced = held.debounce(Seconds.of(0.0))
        val edge = held.risingEdge()
        poll()
        assertTrue(debounced.reason.startsWith("held (debounced "))
        assertEquals("held (true) (rising edge)", edge.explain())
    }

    @Test
    fun `the scope builds named triggers, plain code builds plain triggers`() {
        val named = inScope { { true } and { true } }
        val plain: Trigger = { true } and { true }
        assertIs<NamedTrigger>(named)
        assertFalse(plain is NamedTrigger)
        assertIs<NamedTrigger>(inScope { !{ true } })
        assertIs<NamedTrigger>(inScope { { true } or { false } })
        assertFalse(({ true } or { false }) is NamedTrigger)
    }
}
