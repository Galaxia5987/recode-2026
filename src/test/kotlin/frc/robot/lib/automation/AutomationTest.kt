package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationTest.Level.AutoAim
import frc.robot.lib.automation.AutomationTest.Level.AutoFire
import frc.robot.lib.automation.AutomationTest.Level.Manual
import kotlin.test.BeforeTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationTest {
    sealed interface Level : AutomationLevel {
        var available: Boolean
        var forced: Boolean

        override fun isAvailable() = available

        override fun isForced() = forced

        object Manual : Level {
            override var available = false
            override var forced = false
        }

        object AutoAim : Level {
            override var available = false
            override var forced = false
        }

        object AutoFire : Level {
            override var available = false
            override var forced = false

            val readyDebounce = 0.1
        }
    }

    private val automation = Automation<Level>(Manual, AutoAim, AutoFire)

    @BeforeTest
    fun reset() {
        automation.levels.forEach {
            it.available = false
            it.forced = false
        }
    }

    @Test
    fun `picks the most automated available level`() {
        AutoAim.available = true
        assertEquals(AutoAim, automation.current)
        AutoFire.available = true
        assertEquals(AutoFire, automation.current)
        assertEquals(0.1, (automation.current as AutoFire).readyDebounce)
    }

    @Test
    fun `falls back to the first level`() {
        assertEquals(Manual, automation.current)
    }

    @Test
    fun `the least automated forced level wins over available ones`() {
        AutoFire.available = true
        AutoAim.forced = true
        assertEquals(AutoAim, automation.current)
        Manual.forced = true
        assertEquals(Manual, automation.current)
    }

    @Test
    fun `atLeast compares by order`() {
        AutoAim.available = true
        assertTrue(automation.atLeast(Manual))
        assertTrue(automation.atLeast(AutoAim))
        assertFalse(automation.atLeast(AutoFire))
    }

    @Test
    fun `defaults are available and not forced`() {
        val plain = object : AutomationLevel {}
        assertTrue(plain.isAvailable())
        assertFalse(plain.isForced())
    }
}

class AutomationInitializationTest {
    companion object {
        val created = mutableListOf<String>()
    }

    sealed interface Level : AutomationLevel {
        object Listed : Level {
            init {
                created += "Listed"
            }
        }

        sealed interface Group : Level {
            object Unlisted : Group {
                init {
                    created += "Unlisted"
                }
            }
        }
    }

    @Test
    fun `creating an automation creates every level of its sealed type`() {
        assertEquals(emptyList(), created)
        Automation<Level>(Level.Listed)
        assertEquals(setOf("Listed", "Unlisted"), created.toSet())
    }
}
