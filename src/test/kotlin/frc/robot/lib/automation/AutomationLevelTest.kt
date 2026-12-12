package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationFeature.Drive
import frc.robot.lib.automation.AutomationFeature.Shooting
import frc.robot.lib.automation.AutomationLevel.Assisted
import frc.robot.lib.automation.AutomationLevel.Full
import frc.robot.lib.automation.AutomationLevel.Manual
import frc.robot.lib.automation.AutomationLevel.SemiAuto
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

class AutomationLevelTest {
    @Test
    fun `all finds every leaf feature`() {
        assertEquals(10, AutomationFeature.all.size)
        assertTrue(Shooting.AutoFire in AutomationFeature.all)
    }

    @Test
    fun `featuresOf selects a group`() {
        assertEquals(
            setOf(
                Shooting.TurretTracking,
                Shooting.HoodAdjust,
                Shooting.FlywheelPreSpin,
                Shooting.AutoFire,
            ),
            featuresOf<Shooting>(),
        )
    }

    @Test
    fun `built-in levels only grow`() {
        AutomationLevel.builtIn.zipWithNext().forEach { (lower, higher) ->
            assertTrue(
                higher.features.containsAll(lower.features),
                "$lower ⊆ $higher",
            )
        }
        assertTrue(Manual.features.isEmpty())
        assertEquals(AutomationFeature.all, Full.features)
    }

    @Test
    fun `plus and minus make custom levels`() {
        val noAutoFire = Full - Shooting.AutoFire
        assertFalse(Shooting.AutoFire in noAutoFire)
        assertTrue(Shooting.HoodAdjust in noAutoFire)
        assertEquals("Full - AutoFire", noAutoFire.name)

        val aligned = Assisted + Drive.AutoAlign
        assertTrue(Drive.AutoAlign in aligned)

        val noShooting = SemiAuto - featuresOf<Shooting>()
        assertTrue(noShooting.features.none { it is Shooting })
    }

    @Test
    fun `when over levels is exhaustive`() {
        fun describe(level: AutomationLevel) =
            when (level) {
                Manual -> 0
                Assisted -> 1
                SemiAuto -> 2
                Full -> 3
                is AutomationLevel.Custom -> -1
            }
        assertEquals(
            listOf(0, 1, 2, 3),
            AutomationLevel.builtIn.map(::describe),
        )
    }
}
