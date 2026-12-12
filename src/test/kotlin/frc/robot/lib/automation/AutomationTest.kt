package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationTest.Shooting.Level
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationTest {
    object Shooting :
        Automation<Level>(
            "TestShooting",
            Level::class,
            listOf(Level.Manual, Level.AutoAim, Level.AutoFire),
        ) {
        sealed interface Level : AutomationLevel {
            data object Manual : Level

            data object AutoAim : Level

            data object AutoFire : Level
        }
    }

    sealed interface Partial : AutomationLevel {
        data object A : Partial

        data object B : Partial
    }

    @Test
    fun `levels are ordered and compared`() {
        Shooting.requested = Level.AutoAim
        assertEquals(Level.AutoAim, Shooting.level)
        assertTrue(Shooting.isAtLeast(Level.Manual))
        assertTrue(Shooting.isAtLeast(Level.AutoAim))
        assertFalse(Shooting.isAtLeast(Level.AutoFire))
        assertTrue(Shooting.isAtMost(Level.AutoFire))
        assertEquals("AutoAim", Shooting.level.label)
        assertEquals(Level.AutoFire, Shooting.levelNamed("AutoFire"))
    }

    @Test
    fun `limits lower the effective level`() {
        Shooting.requested = Level.AutoFire
        var noVision = true
        Shooting.limitWhile({ noVision }, "No vision", Level.AutoAim)
        assertEquals(Level.AutoAim, Shooting.level)
        noVision = false
        assertEquals(Level.AutoFire, Shooting.level)

        Automations.limitAllWhile({ true }, "Override")
        assertEquals(Level.Manual, Shooting.level)
        Automations.removeGlobalLimit("Override")
        Shooting.removeLimit("No vision")
        assertEquals(Level.AutoFire, Shooting.level)
    }

    @Test
    fun `every level must be listed`() {
        assertFailsWith<IllegalArgumentException> {
            object :
                Automation<Partial>(
                    "Partial",
                    Partial::class,
                    listOf(Partial.A),
                ) {}
        }
    }

    @Test
    fun `when over levels is exhaustive`() {
        val rank =
            Shooting.levels.map {
                when (it) {
                    Level.Manual -> 0
                    Level.AutoAim -> 1
                    Level.AutoFire -> 2
                }
            }
        assertEquals(listOf(0, 1, 2), rank)
    }
}
