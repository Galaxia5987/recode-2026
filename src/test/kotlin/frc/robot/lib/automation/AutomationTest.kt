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

        override fun isAvailable() = available

        object Manual : Level {
            override var available = false
        }

        object AutoAim : Level {
            override var available = false
        }

        object AutoFire : Level {
            override var available = false

            val readyDebounce = 0.1
        }
    }

    private var manualButton = false
    private var autonomous = false

    private val automation =
        Automation<Level>("Test", Manual, AutoAim, AutoFire) {
            when {
                manualButton -> Manual
                autonomous -> AutoFire
                else -> null
            }
        }

    @BeforeTest
    fun reset() {
        automation.levels.forEach {
            it.available = false
        }
    }

    @Test
    fun `picks the most automated available level`() {
        AutoAim.available = true
        assertEquals(
            Automation.Selection<Level>(AutoAim, Automation.Reason.Available),
            automation.selection,
        )
        AutoFire.available = true
        assertEquals(AutoFire, automation.current)
        assertEquals(0.1, (automation.current as AutoFire).readyDebounce)
    }

    @Test
    fun `falls back to the first level`() {
        assertEquals(
            Automation.Selection<Level>(Manual, Automation.Reason.Fallback),
            automation.selection,
        )
    }

    @Test
    fun `the override wins, even with an unavailable level`() {
        AutoFire.available = true
        manualButton = true
        assertEquals(
            Automation.Selection<Level>(Manual, Automation.Reason.Forced),
            automation.selection,
        )

        manualButton = false
        AutoFire.available = false
        autonomous = true
        assertEquals(AutoFire, automation.current)

        manualButton = true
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
    fun `levels are available by default`() {
        assertTrue(object : AutomationLevel {}.isAvailable())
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
        Automation<Level>("Init", Level.Listed)
        assertEquals(setOf("Listed", "Unlisted"), created.toSet())
    }
}

class AutomationLoggingTest {
    sealed interface Level : AutomationLevel {
        data object Only : Level
    }

    @Test
    fun `logs every scheduler loop without failing`() {
        Automation<Level>("Logging", Level.Only)
        org.wpilib.command3.Scheduler.getDefault().run()
    }
}
