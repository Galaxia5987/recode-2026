package frc.robot.lib.autopilot

import frc.robot.lib.autopilot.sim.scenarios
import frc.robot.lib.autopilot.sim.simulate
import frc.robot.lib.autopilot.sim.summary
import frc.robot.lib.extensions.cm
import kotlin.math.sqrt
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue
import org.junit.jupiter.api.DynamicTest
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.TestFactory
import org.wpilib.math.geometry.Translation2d

private fun t(x: Double, y: Double) = Translation2d(x, y)

class APObstacleTest {
    @Test
    fun point() {
        assertEquals(
            5.0,
            APObstacle(t(1.0, 1.0)).signedDistance(t(4.0, 5.0)),
            1e-9,
        )
    }

    @Test
    fun segment() {
        val wall = APObstacle(t(0.0, 0.0), t(10.0, 0.0))
        assertEquals(t(10.0, 0.0), wall.nearestBoundaryPoint(t(12.0, 1.0)))
        assertEquals(-1.0, wall.outwardNormal(t(3.0, -2.0)).y, 1e-9)
    }

    @Test
    fun `concave polygon`() {
        val u =
            APObstacle(
                t(0.0, 0.0),
                t(3.0, 0.0),
                t(3.0, 3.0),
                t(2.0, 3.0),
                t(2.0, 1.0),
                t(1.0, 1.0),
                t(1.0, 3.0),
                t(0.0, 3.0),
            )
        assertEquals(-0.5, u.signedDistance(t(0.5, 2.0)), 1e-9)
        assertFalse(u.contains(t(1.5, 2.0)))
        assertEquals(0.5, u.signedDistance(t(1.5, 2.0)), 1e-9)
    }
}

class APPotentialFieldTest {
    private val field =
        APPotentialField(
            listOf(APObstacle(t(0.0, 0.0), t(0.0, 10.0))),
            50.cm,
            safetyMargin = 0.cm,
        )
    private val far = t(5.0, 50.0)

    @Test
    fun `parallel motion is untouched`() {
        assertEquals(
            Translation2d.ZERO,
            field.repulsiveVelocity(t(0.7, 5.0), t(0.0, 3.0), far),
        )
    }

    @Test
    fun `inward speed is capped and redirected`() {
        val desired = t(-4.0, 0.1)
        val result =
            desired + field.repulsiveVelocity(t(0.8, 5.0), desired, far)
        assertEquals(sqrt(2 * 4.0 * 0.3), -result.x, 1e-9)
        assertTrue(result.y > desired.y)
    }
}

class APFSimulationTest {
    @TestFactory
    fun routes() =
        scenarios().map {
            DynamicTest.dynamicTest(it.name) {
                val result = simulate(it)
                // Without the field the robot is expected to hit the hub.
                assertTrue(
                    result.reached && result.collided == !it.useField,
                    result.summary(),
                )
            }
        }
}
