package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationTest.Level.AutoAim
import frc.robot.lib.automation.AutomationTest.Level.AutoFire
import frc.robot.lib.automation.AutomationTest.Level.Manual
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationTest {

    sealed interface Level : AutomationLevel {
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
    }

    private val automation = Automation<Level>(Manual, AutoAim, AutoFire)

    private fun set(aim: Boolean, fire: Boolean) {
        AutoAim.available = aim
        AutoFire.available = fire
    }

    @Test
    fun `picks the most automated available level`() {
        set(aim = true, fire = false)
        assertEquals(AutoAim, automation.level)
        set(aim = true, fire = true)
        assertEquals(AutoFire, automation.level)
        assertEquals(0.1, (automation.level as AutoFire).readyDebounce)
        set(aim = false, fire = true)
        assertEquals(AutoFire, automation.level)
    }

    @Test
    fun `falls back to the first level`() {
        set(aim = false, fire = false)
        assertEquals(Manual, automation.level)
    }

    @Test
    fun `atLeast compares by order`() {
        set(aim = true, fire = false)
        assertTrue(automation.atLeast(Manual))
        assertTrue(automation.atLeast(AutoAim))
        assertFalse(automation.atLeast(AutoFire))
    }
}
