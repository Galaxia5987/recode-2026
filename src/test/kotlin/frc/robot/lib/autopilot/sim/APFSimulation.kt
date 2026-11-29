package frc.robot.lib.autopilot.sim

import choreo.trajectory.SwerveSample
import frc.robot.LOOP_TIME as DT
import frc.robot.field.FIELD_OBSTACLES
import frc.robot.lib.FlippingUtil
import frc.robot.lib.autopilot.APConstraints
import frc.robot.lib.autopilot.APPotentialField
import frc.robot.lib.autopilot.APProfile
import frc.robot.lib.autopilot.APTarget
import frc.robot.lib.autopilot.Autopilot
import frc.robot.lib.autopilot.nextSample
import frc.robot.lib.autopilot.swerveSample
import frc.robot.lib.extensions.Vector2d
import frc.robot.lib.extensions.clampNorm
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mps
import java.io.File
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.kinematics.ChassisVelocities

// Offline Autopilot + potential field simulation on a kinematic swerve model.
// ./gradlew apfSim [--args="startX startY targetX targetY [entryDeg]"]
// Writes build/apf-sim/report.html.

private const val MAX_SPEED = 4.0
private const val MAX_ACCEL = 7.0
private const val HEADING_KP = 8.0
private const val ROBOT_RADIUS = 0.45

private const val RELEASE_RADIUS = 0.75
private const val FINAL_STRETCH_RADIUS = 0.15
private const val TRAJECTORY_KP = 10.0 // Drive x/yController

val FIELD =
    APPotentialField(
        FIELD_OBSTACLES,
        ROBOT_RADIUS.m,
        releaseRadius = RELEASE_RADIUS.m,
    )

private val PROFILE =
    APProfile(
        APConstraints(MAX_SPEED, 5.5, 300.0),
        errorXY = 1.cm,
        errorTheta = 1.deg,
        beelineRadius = 8.cm,
    )

data class Scenario(
    val name: String,
    val start: Pose2d,
    val target: APTarget,
    val useField: Boolean = true,
    /** Driver input (m/s, field relative) as a function of time. */
    val driver: (Double) -> Vector2d = { Vector2d.ZERO },
)

data class Sample(
    val pose: Pose2d,
    val repulsive: Vector2d,
    val driver: Translation2d,
)

data class SimResult(
    val scenario: Scenario,
    val samples: List<Sample>,
    val reached: Boolean,
) {
    val time = (samples.size - 1) * DT
    val minClearance = samples.minOf { FIELD.minClearance(it.pose.translation) }
    val collided = minClearance < -0.02
}

fun simulate(scenario: Scenario, timeout: Double = 12.0): SimResult {
    val autopilot = Autopilot(PROFILE, FIELD.takeIf { scenario.useField })
    var pose = scenario.start
    var velocity = Vector2d.ZERO
    var finalStretch: SwerveSample? = null
    val samples = mutableListOf<Sample>()
    for (i in 0..(timeout / DT).toInt()) {
        val driver = scenario.driver(i * DT)
        val speeds =
            velocity.rotateBy(-pose.rotation).let {
                ChassisVelocities(it.x, it.y, 0.0)
            }
        val result = autopilot.calculate(pose, speeds, scenario.target, driver)
        samples += Sample(pose, result.repulsive, driver)
        if (autopilot.atTarget(pose, scenario.target)) {
            return SimResult(scenario, samples, true)
        }
        val distance =
            pose.translation.getDistance(scenario.target.reference.translation)
        if (finalStretch == null && distance < FINAL_STRETCH_RADIUS) {
            finalStretch = swerveSample(pose, velocity)
        }
        finalStretch = finalStretch?.let {
            autopilot.nextSample(it, scenario.target)
        }
        // Models Drive.followTrajectory: sample velocity plus P on the position
        // error.
        val command =
            finalStretch?.let {
                Vector2d(it.vx, it.vy) +
                    (it.pose.translation - pose.translation) * TRAJECTORY_KP
            } ?: Vector2d(result.vx[mps], result.vy[mps])
        velocity =
            (velocity + (command - velocity).clampNorm(MAX_ACCEL * DT))
                .clampNorm(MAX_SPEED)
        val omega = HEADING_KP * (result.targetAngle - pose.rotation).radians
        pose =
            Pose2d(
                pose.translation + velocity * DT,
                pose.rotation + Rotation2d(omega * DT),
            )
    }
    return SimResult(scenario, samples, false)
}

private fun pose(x: Double, y: Double, deg: Double = 0.0) =
    Pose2d(x, y, Rotation2d.fromDegrees(deg))

private fun target(
    x: Double,
    y: Double,
    deg: Double = 0.0,
    entryDeg: Double? = null,
) = APTarget(pose(x, y, deg), entryDeg?.let(Rotation2d::fromDegrees))

fun scenarios(): List<Scenario> =
    listOf(
        Scenario("Open field", pose(1.8, 6.6), target(7.0, 5.8, 90.0)),
        Scenario("Hub dead ahead", pose(2.2, 4.03), target(7.2, 4.03)),
        Scenario(
            "Hub dead ahead, no field",
            pose(2.2, 4.03),
            target(7.2, 4.03),
            useField = false,
        ),
        Scenario(
            "Diagonal past hub",
            pose(2.0, 6.0, -45.0),
            target(7.0, 2.5, 180.0),
        ),
        Scenario(
            "Entry angle",
            pose(6.5, 6.6),
            target(6.4, 2.4, entryDeg = 0.0),
        ),
        Scenario("Dock against wall", pose(3.2, 2.2), target(1.6, 0.48)),
        Scenario("Driver nudge", pose(2.2, 4.03), target(7.2, 4.03)) {
            if (it in 0.3..1.3) Vector2d(0.0, 2.0) else Vector2d.ZERO
        },
        Scenario("Red side", pose(14.4, 4.0, 180.0), target(9.4, 4.1, 180.0)),
    )

private const val PX = 60.0

private fun x(v: Double) = "%.1f".format(v * PX)

private fun y(v: Double) = "%.1f".format((FlippingUtil.fieldSizeY - v) * PX)

private fun points(list: List<Translation2d>) =
    list.joinToString(" ") { "${x(it.x)},${y(it.y)}" }

private fun line(from: Translation2d, vector: Translation2d, color: String) =
    (from + vector * 0.25).let {
        """<line x1="${x(from.x)}" y1="${y(from.y)}" x2="${x(it.x)}" y2="${y(it.y)}" stroke="$color" stroke-width="2"/>"""
    }

fun renderSvg(result: SimResult): String = buildString {
    append(
        """<svg viewBox="0 0 ${x(FlippingUtil.fieldSizeX)} ${y(0.0)}" width="100%" style="background:#eceee9">"""
    )
    // The obstacle stroked at twice the robot radius is where the robot center
    // can't go.
    for (o in FIELD.obstacles) {
        val tag = if (o.vertices.size >= 3) "polygon" else "polyline"
        append(
            """<$tag points="${points(o.vertices)}" fill="#777" stroke="#d9a59c" stroke-width="${x(2 * ROBOT_RADIUS)}" stroke-linejoin="round" stroke-linecap="round" stroke-opacity=".6"/>"""
        )
        append("""<$tag points="${points(o.vertices)}" fill="#777"/>""")
    }
    append(
        """<polyline points="${points(result.samples.map { it.pose.translation })}" fill="none" stroke="#1d4ed8" stroke-width="3"/>"""
    )
    result.samples
        .filterIndexed { i, _ -> i % 6 == 0 }
        .forEach {
            append(line(it.pose.translation, it.repulsive, "#d6336c"))
            append(line(it.pose.translation, it.driver, "#0ca678"))
        }
    val t = result.scenario.target.reference
    append(
        """<circle cx="${x(t.x)}" cy="${y(t.y)}" r="7" fill="none" stroke="#000" stroke-width="3"/></svg>"""
    )
}

fun SimResult.summary() =
    "%-26s reached=%-5s collided=%-5s time=%5.2fs minClearance=%6.3fm"
        .format(scenario.name, reached, collided, time, minClearance)

fun main(args: Array<String>) {
    val list =
        if (args.isEmpty()) scenarios()
        else
            args.map(String::toDouble).let {
                listOf(
                    Scenario(
                        "Custom",
                        pose(it[0], it[1]),
                        target(it[2], it[3], entryDeg = it.getOrNull(4)),
                    )
                )
            }
    val results = list.map(::simulate)
    val html =
        results.joinToString(
            "",
            "<!doctype html><meta charset=utf-8><title>APF Simulation</title><body style=\"font:14px sans-serif;max-width:1000px;margin:auto\">",
        ) {
            "<h3>${it.scenario.name}</h3>${renderSvg(it)}<pre>${it.summary()}</pre>"
        }
    val report = File("build/apf-sim/report.html").apply { parentFile.mkdirs() }
    report.writeText(html)
    results.forEach { println(it.summary()) }
    println("Report: ${report.absolutePath}")
}
