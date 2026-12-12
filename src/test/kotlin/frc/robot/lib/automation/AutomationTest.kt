package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationTest.Level.AutoAim
import frc.robot.lib.automation.AutomationTest.Level.AutoFire
import frc.robot.lib.automation.AutomationTest.Level.Manual
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationTest {
    sealed interface Level : AutomationLevel<Level> {
        override val automation
            get() = Level

        data object Manual : Level {
            override fun isAvailable() = false // Still the fallback
        }

        object AutoAim : Level {
            var available = false

            override fun isAvailable() = available
        }

        object AutoFire : Level {
            var available = false

            override fun isAvailable() = available

            val readyDebounce = 0.1
        }

        companion object :
            Automation<Level>({ listOf(Manual, AutoAim, AutoFire) })
    }

    private fun set(aim: Boolean, fire: Boolean) {
        AutoAim.available = aim
        AutoFire.available = fire
    }

    @Test
    fun `picks the most automated available level`() {
        set(aim = true, fire = false)
        assertEquals(AutoAim, Level.current)
        set(aim = true, fire = true)
        assertEquals(AutoFire, Level.current)
        assertEquals(0.1, (Level.current as AutoFire).readyDebounce)
        set(aim = false, fire = true)
        assertEquals(AutoFire, Level.current)
    }

    @Test
    fun `falls back to the first level`() {
        set(aim = false, fire = false)
        assertEquals(Manual, Level.current)
        assertTrue(Manual.isActive)
    }

    @Test
    fun `atLeast and comparisons work on the interface and on levels`() {
        set(aim = true, fire = false)
        assertTrue(Level.atLeast(AutoAim))
        assertFalse(Level.atLeast(AutoFire))

        val level: Level = AutoAim
        assertTrue(level.atLeast(Manual))
        assertTrue(level >= AutoAim)
        assertTrue(level < AutoFire)
        assertTrue(AutoAim.isActive)
        assertFalse(AutoFire.isActive)
    }
}
