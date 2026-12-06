package frc.robot.lib.extensions

import frc.robot.lib.commands.NamedTrigger
import frc.robot.lib.commands.named
import frc.robot.lib.commands.not
import java.util.function.BooleanSupplier
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertSame
import kotlin.test.assertTrue
import org.wpilib.command3.Command
import org.wpilib.command3.Scheduler
import org.wpilib.command3.Trigger

/**
 * Command-based triggers read their condition once per scheduler cycle, so
 * every check here polls the default scheduler's event loop first.
 */
class TriggersTest {
    private val scheduler = Scheduler.getDefault()

    private fun Trigger.read(): Boolean {
        scheduler.defaultEventLoop.poll()
        return asBoolean
    }

    @Test
    fun `lambdas bind several commands at once`() {
        var condition = false
        val ran = mutableListOf<String>()
        fun command(name: String): Command =
            Command.noRequirements { ran += name }.named(name)

        ({ condition }).onTrue(command("A")).onTrue(command("B"), command("C"))

        scheduler.run()
        assertEquals(emptyList(), ran)
        condition = true
        scheduler.run()
        scheduler.run()
        assertEquals(listOf("A", "B", "C"), ran.sorted())
    }

    @Test
    fun `lambdas combine with infix and, or and not`() {
        var a = true
        var b = false
        val trigger: Trigger = !{ a } and { b }
        assertFalse(trigger.read())
        a = false
        assertFalse(trigger.read())
        b = true
        assertTrue(trigger.read())

        val either: Trigger = { a } or { b }
        assertTrue(either.read())
        b = false
        assertFalse(either.read())
    }

    @Test
    fun `boolean suppliers combine with infix and, or and not`() {
        var a = true
        val supplier = BooleanSupplier { a }
        val notA: Trigger = !supplier
        val aAndTrue: Trigger = supplier and { true }
        val aOrFalse: Trigger = supplier or BooleanSupplier { false }
        assertFalse(notA.read())
        assertTrue(aAndTrue.read())
        assertTrue(aOrFalse.read())
        a = false
        assertTrue(notA.read())
        assertFalse(aAndTrue.read())
        assertFalse(aOrFalse.read())
    }

    @Test
    fun `toTrigger reuses an existing trigger`() {
        val trigger = Trigger { true }
        assertSame(trigger, (trigger as BooleanSupplier).toTrigger())
    }

    @Test
    fun `not keeps a named trigger's name`() {
        val jammed: NamedTrigger = { true } named "jammed"
        assertEquals("!jammed", (!jammed).reason)
    }
}
