package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationTest.Level.Auto
import frc.robot.lib.automation.AutomationTest.Level.Auto.AutoAim
import frc.robot.lib.automation.AutomationTest.Level.Auto.AutoFire
import frc.robot.lib.automation.AutomationTest.Level.Manual
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationTest {
    sealed interface Level : AutomationLevel {
        val tracksTarget: Boolean

        data object Manual : Level {
            override val tracksTarget = false
            var entered = 0

            override fun onEnter() {
                entered++
            }
        }

        sealed interface Auto : Level {
            override val tracksTarget
                get() = true

            data object AutoAim : Auto

            data object AutoFire : Auto {
                val readyDebounce = 0.1
            }
        }

        /** Not an object, so only settable from code. */
        data class Custom(override val tracksTarget: Boolean) : Level
    }

    object Shooting :
        Automation<Level>(
            "TestShooting",
            default = AutoAim,
            fallback = Manual,
            order = listOf(Manual),
        )

    @Test
    fun `finds object levels in the sealed hierarchy`() {
        assertEquals(Level::class, Shooting.type)
        assertEquals(listOf(Manual, AutoAim, AutoFire), Shooting.levels)
        assertEquals(AutoFire, Shooting.levelNamed("AutoFire"))
    }

    @Test
    fun `levels carry behaviour and extra members`() {
        Shooting.requested = AutoFire
        assertTrue(Shooting { tracksTarget })
        assertTrue(Shooting.isIn<Auto>())
        assertEquals(0.1, (Shooting.level as? AutoFire)?.readyDebounce)

        Shooting.requested = Level.Custom(tracksTarget = false)
        assertFalse(Shooting { tracksTarget })
        assertFalse(Shooting.isIn<Auto>())
    }

    @Test
    fun `overrides and fallback replace the requested level`() {
        Shooting.requested = AutoFire
        var noVision = true
        Shooting.overrideWhile({ noVision }, "No vision", AutoAim)
        assertEquals(AutoAim, Shooting.level)
        noVision = false
        assertEquals(AutoFire, Shooting.level)
        Shooting.removeOverride("No vision")

        Automations.fallbackAllWhile({ true }, "Override")
        assertEquals(Manual, Shooting.level)
        Automations.removeFallback("Override")
        assertEquals(AutoFire, Shooting.level)
    }

    @Test
    fun `onEnter runs when the level changes`() {
        Shooting.requested = AutoAim
        Shooting.updateLevel()
        val before = Manual.entered
        Shooting.requested = Manual
        Shooting.updateLevel()
        Shooting.updateLevel()
        assertEquals(before + 1, Manual.entered)
    }

    @Test
    fun `when over levels is exhaustive`() {
        fun describe(level: Level) =
            when (level) {
                Manual -> "manual"
                is Auto -> "auto"
                is Level.Custom -> "custom"
            }
        assertEquals(
            listOf("manual", "auto", "auto"),
            Shooting.levels.map(::describe),
        )
    }
}
