package frc.robot.lib.autopilot

import frc.robot.lib.autopilot.sim.defaultScenarios
import frc.robot.lib.autopilot.sim.simulate
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue
import org.junit.jupiter.api.DynamicTest
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.TestFactory
import org.wpilib.math.geometry.Translation2d

private const val EPS = 1e-9

private fun t(x: Double, y: Double) = Translation2d(x, y)

class APObstacleTest {
    @Test
    fun `single vertex is a point obstacle`() {
        val post = APVertexObstacle(t(1.0, 1.0))
        assertEquals(t(1.0, 1.0), post.nearestBoundaryPoint(t(4.0, 5.0)))
        assertEquals(5.0, post.signedDistance(t(4.0, 5.0)), EPS)
        assertFalse(post.contains(t(1.0, 1.0)))
    }

    @Test
    fun `two vertices are a segment obstacle`() {
        val wall = APVertexObstacle(t(0.0, 0.0), t(10.0, 0.0))
        assertEquals(t(3.0, 0.0), wall.nearestBoundaryPoint(t(3.0, 2.0)))
        assertEquals(t(10.0, 0.0), wall.nearestBoundaryPoint(t(12.0, 1.0)))
        assertEquals(2.0, wall.signedDistance(t(3.0, -2.0)), EPS)
        val normal = wall.outwardNormal(t(3.0, -2.0))
        assertEquals(-1.0, normal.y, EPS)
    }

    @Test
    fun `polygon distance is negative inside`() {
        val box = APVertexObstacle.box(t(0.0, 0.0), 2.0, 2.0)
        assertTrue(box.contains(t(0.5, 0.0)))
        assertEquals(-0.5, box.signedDistance(t(0.5, 0.0)), EPS)
        assertEquals(1.0, box.signedDistance(t(2.0, 0.0)), EPS)
        // Inside, the outward normal points to the nearest face.
        assertEquals(1.0, box.outwardNormal(t(0.5, 0.0)).x, EPS)
    }

    @Test
    fun `concave polygon contains only its filled area`() {
        // A "U" shape opening upwards.
        val u =
            APVertexObstacle(
                t(0.0, 0.0),
                t(3.0, 0.0),
                t(3.0, 3.0),
                t(2.0, 3.0),
                t(2.0, 1.0),
                t(1.0, 1.0),
                t(1.0, 3.0),
                t(0.0, 3.0),
            )
        assertTrue(u.contains(t(0.5, 2.0)))
        assertFalse(u.contains(t(1.5, 2.0))) // inside the notch
        assertEquals(0.5, u.signedDistance(t(1.5, 2.0)), EPS)
    }

    @Test
    fun `circle obstacle`() {
        val c = APCircleObstacle(t(0.0, 0.0), 1.0)
        assertEquals(2.0, c.signedDistance(t(3.0, 0.0)), EPS)
        assertEquals(-0.5, c.signedDistance(t(0.0, 0.5)), EPS)
    }
}

class APPotentialFieldFunctionsTest {
    private val wall = APVertexObstacle(t(0.0, 0.0), t(0.0, 10.0)) // x = 0
    private val field =
        APPotentialField(listOf(wall), robotRadius = 0.5, safetyMargin = 0.0)
    private val farTarget = t(5.0, 50.0)

    @Test
    fun `moving away or parallel is untouched`() {
        val pos = t(0.7, 5.0)
        assertEquals(
            Translation2d.ZERO,
            field.repulsiveVelocity(pos, t(2.0, 0.0), farTarget),
        )
        assertEquals(
            Translation2d.ZERO,
            field.repulsiveVelocity(pos, t(0.0, 3.0), farTarget),
        )
    }

    @Test
    fun `approach speed never exceeds the braking limit`() {
        val pos = t(0.8, 5.0) // 0.3 m of clearance
        val desired = t(-4.0, 0.0)
        val result = desired + field.repulsiveVelocity(pos, desired, farTarget)
        val allowed = brakingSpeedLimit(0.3, field.brakingAcceleration)
        assertTrue(-result.x <= allowed + EPS, "inward ${-result.x} > $allowed")
    }

    @Test
    fun `removed speed is redirected sideways`() {
        val pos = t(0.6, 5.0)
        val desired = t(-3.0, 0.1) // slightly up
        val rep = field.repulsiveVelocity(pos, desired, farTarget)
        assertTrue(rep.x > 0.0)
        assertTrue(rep.y > 0.0, "slides towards the side it already leans to")
    }

    @Test
    fun `obstacles near the target fade out at the target`() {
        val dock = t(0.55, 5.0)
        val pos = t(0.56, 5.0)
        val rep = field.repulsiveVelocity(pos, t(-1.0, 0.0), dock)
        assertTrue(rep.norm < 0.05)
    }

    @Test
    fun `weights and limits`() {
        assertEquals(1.0, repulsionWeight(0.0, 0.4), EPS)
        assertEquals(0.0, repulsionWeight(0.4, 0.4), EPS)
        assertEquals(0.0, brakingSpeedLimit(-1.0, 4.0), EPS)
        assertEquals(2.0, brakingSpeedLimit(0.5, 4.0), EPS)
    }
}

class APDriverInputTest {
    private val config = APDriverConfig(maxSpeed = 4.0)

    @Test
    fun `no stick leaves autopilot alone and full stick takes over`() {
        val ap = t(3.0, 0.0)
        assertEquals(ap, blendDriverInput(ap, Translation2d.ZERO, config))
        assertEquals(t(0.0, 4.0), blendDriverInput(ap, t(0.0, 4.0), config))
        val half = blendDriverInput(ap, t(0.0, 2.0), config)
        assertEquals(1.5, half.x, EPS)
        assertEquals(1.0, half.y, EPS)
    }

    @Test
    fun `joystick is converted to the blue origin frame`() {
        val blue = joystickToFieldVelocity(1.0, 0.0, 4.0, isRed = false)
        val red = joystickToFieldVelocity(1.0, 0.0, 4.0, isRed = true)
        assertEquals(4.0, blue.x, EPS)
        assertEquals(-4.0, red.x, EPS)
        assertEquals(
            Translation2d.ZERO,
            joystickToFieldVelocity(0.05, 0.05, 4.0, false),
        )
    }
}

/** Every built-in simulation route must reach its target without a crash. */
class APFSimulationTest {
    @TestFactory
    fun scenarios() =
        defaultScenarios().map { scenario ->
            DynamicTest.dynamicTest(scenario.name) {
                val result = simulate(scenario)
                assertTrue(
                    result.passed,
                    "${scenario.name}: reached=${result.reached} " +
                        "minClearance=${result.minClearance}",
                )
            }
        }
}
