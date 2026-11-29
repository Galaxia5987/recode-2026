package frc.robot.lib.autopilot.sim

import frc.robot.field.FIELD_OBSTACLES
import frc.robot.lib.FlippingUtil
import frc.robot.lib.autopilot.APCircleObstacle
import frc.robot.lib.autopilot.APConstraints
import frc.robot.lib.autopilot.APDriverConfig
import frc.robot.lib.autopilot.APObstacle
import frc.robot.lib.autopilot.APPotentialField
import frc.robot.lib.autopilot.APProfile
import frc.robot.lib.autopilot.APTarget
import frc.robot.lib.autopilot.APVertexObstacle
import frc.robot.lib.autopilot.Autopilot
import frc.robot.lib.autopilot.clampMagnitude
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.get
import frc.robot.lib.extensions.mps
import java.io.File
import java.util.Locale
import kotlin.math.PI
import kotlin.math.atan2
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.kinematics.ChassisVelocities

/*
 * Offline simulation of Autopilot + the potential field on the 2026 field.
 *
 * Self contained: no HAL, no NetworkTables, no Phoenix, no sim GUI. It runs
 * the real Autopilot, APPotentialField and FIELD_OBSTACLES against a simple
 * kinematic swerve model, and writes an HTML report with one field drawing
 * per scenario.
 *
 * Run:
 *   ./gradlew apfSim                                    # built-in scenarios
 *   ./gradlew apfSim --args="2 4 7.5 4"                 # start x y, target x y
 *   ./gradlew apfSim --args="2 4 7.5 4 0 90"            # + entry angle, heading (deg)
 * Output: build/apf-sim/report.html
 */

// ---------------------------------------------------------------------------
// Configuration (mirrors lib/align/AlignToPose.kt)
// ---------------------------------------------------------------------------

/** Physical limits of the simulated robot. */
data class SimRobotConfig(
    val maxSpeed: Double = 4.0,
    val maxAcceleration: Double = 7.0,
    val maxOmega: Double = 2 * PI,
    val headingKp: Double = 8.0,
    val robotRadius: Double = 0.45,
    val dt: Double = 0.02,
)

/** Same profile as AlignToPose.kt. */
fun defaultProfile(maxSpeed: Double) =
    APProfile(
        APConstraints(velocity = maxSpeed, acceleration = 5.5, jerk = 300.0),
        errorXY = 1.cm,
        errorTheta = 1.deg,
        beelineRadius = 8.cm,
    )

fun defaultField(
    robot: SimRobotConfig,
    obstacles: List<APObstacle> = FIELD_OBSTACLES,
) = APPotentialField(obstacles = obstacles, robotRadius = robot.robotRadius)

// ---------------------------------------------------------------------------
// Robot model
// ---------------------------------------------------------------------------

/**
 * A holonomic robot that tracks commanded field velocity with a bounded
 * acceleration and a capped speed.
 */
class SimRobot(private val config: SimRobotConfig, var pose: Pose2d) {
    /** Field relative velocity, m/s. */
    var velocity: Translation2d = Translation2d.ZERO
        private set

    /** Angular velocity, rad/s. */
    var omega: Double = 0.0
        private set

    /** What a drivetrain would report: robot relative speeds. */
    fun robotRelativeSpeeds(): ChassisVelocities {
        val v = velocity.rotateBy(-pose.rotation)
        return ChassisVelocities(v.x, v.y, omega)
    }

    /**
     * Advances the model by one loop.
     *
     * @param commandedVelocity Field relative velocity command, m/s.
     * @param commandedOmega Angular velocity command, rad/s.
     */
    fun step(commandedVelocity: Translation2d, commandedOmega: Double) {
        val dt = config.dt
        val dv =
            (commandedVelocity - velocity).clampMagnitude(
                config.maxAcceleration * dt
            )
        velocity = (velocity + dv).clampMagnitude(config.maxSpeed)
        omega = commandedOmega.coerceIn(-config.maxOmega, config.maxOmega)
        pose =
            Pose2d(
                pose.translation + velocity * dt,
                pose.rotation + Rotation2d(omega * dt),
            )
    }
}

// ---------------------------------------------------------------------------
// Scenarios and results
// ---------------------------------------------------------------------------

/**
 * One route to simulate.
 *
 * @property driver The driver's stick as a field velocity (m/s), as a function
 *   of time (s) and pose.
 * @property useField false disables obstacle avoidance, for comparison.
 * @property expectCollision Marks a scenario that is meant to show a crash.
 */
data class Scenario(
    val name: String,
    val description: String,
    val start: Pose2d,
    val target: APTarget,
    val driver: (Double, Pose2d) -> Translation2d = { _, _ ->
        Translation2d.ZERO
    },
    val useField: Boolean = true,
    val expectCollision: Boolean = false,
    val timeout: Double = 12.0,
)

/** The state of one loop. */
data class Sample(
    val time: Double,
    val pose: Pose2d,
    val velocity: Translation2d,
    val driver: Translation2d,
    val debug: Autopilot.APDebug?,
    val clearance: Double,
)

data class SimResult(
    val scenario: Scenario,
    val samples: List<Sample>,
    val reached: Boolean,
) {
    val time: Double = samples.last().time
    val minClearance: Double = samples.minOf { it.clearance }
    val collided: Boolean = minClearance < -0.02
    val pathLength: Double =
        samples.zipWithNext().sumOf { (a, b) ->
            a.pose.translation.getDistance(b.pose.translation)
        }
    val passed: Boolean =
        if (scenario.expectCollision) collided else reached && !collided
}

/**
 * Runs one scenario until the robot reaches the target or times out.
 *
 * Collisions are always measured against [obstacles], even when the scenario
 * disables obstacle avoidance.
 */
fun simulate(
    scenario: Scenario,
    robotConfig: SimRobotConfig = SimRobotConfig(),
    obstacles: List<APObstacle> = FIELD_OBSTACLES,
): SimResult {
    val field = defaultField(robotConfig, obstacles)
    val autopilot =
        Autopilot(
            defaultProfile(robotConfig.maxSpeed),
            field.takeIf { scenario.useField },
            APDriverConfig(maxSpeed = robotConfig.maxSpeed),
        )
    val robot = SimRobot(robotConfig, scenario.start)
    val samples = mutableListOf<Sample>()
    var time = 0.0
    var reached = false

    while (time <= scenario.timeout) {
        val driver = scenario.driver(time, robot.pose)
        val result =
            autopilot.calculate(
                robot.pose,
                robot.robotRelativeSpeeds(),
                scenario.target,
                driver,
            )
        samples +=
            Sample(
                time,
                robot.pose,
                robot.velocity,
                driver,
                result.debug,
                field.minClearance(robot.pose.translation),
            )
        if (
            driver == Translation2d.ZERO &&
                autopilot.atTarget(robot.pose, scenario.target)
        ) {
            reached = true
            break
        }
        val headingError = (result.targetAngle - robot.pose.rotation).radians
        robot.step(
            Translation2d(result.vx[mps], result.vy[mps]),
            robotConfig.headingKp * headingError,
        )
        time += robotConfig.dt
    }
    return SimResult(scenario, samples, reached)
}

private fun pose(x: Double, y: Double, deg: Double = 0.0) =
    Pose2d(x, y, Rotation2d.fromDegrees(deg))

private fun target(
    x: Double,
    y: Double,
    deg: Double = 0.0,
    entryDeg: Double? = null,
) = APTarget(pose(x, y, deg), entryDeg?.let { Rotation2d.fromDegrees(it) })

/** The built-in scenarios. */
fun defaultScenarios(): List<Scenario> {
    val throughHubStart = pose(2.2, 4.03)
    val throughHubTarget = target(7.2, 4.03)
    return listOf(
        Scenario(
            "Open field",
            "No obstacle in the way; should match plain Autopilot.",
            pose(1.8, 6.6),
            target(7.0, 5.8, 90.0),
        ),
        Scenario(
            "Hub dead ahead",
            "Target directly behind the blue hub: the classic APF local minimum.",
            throughHubStart,
            throughHubTarget,
        ),
        Scenario(
            "Hub dead ahead, no APF",
            "Same route with obstacle avoidance off, for comparison (drives through the hub).",
            throughHubStart,
            throughHubTarget,
            useField = false,
            expectCollision = true,
        ),
        Scenario(
            "Diagonal past hub",
            "Crosses the hub's corner on the way.",
            pose(2.0, 6.0, -45.0),
            target(7.0, 2.5, 180.0),
        ),
        Scenario(
            "Entry angle",
            "Must arrive heading +X; the swirl path meets the hub.",
            pose(6.5, 6.6, 0.0),
            target(6.4, 2.4, 0.0, entryDeg = 0.0),
        ),
        Scenario(
            "Dock against wall",
            "Target 3 cm from the wall: the wall fades out near the target.",
            pose(3.2, 2.2),
            target(1.6, 0.48, 0.0),
        ),
        Scenario(
            "Driver nudge",
            "Hub route; driver pushes +Y (left) at 2 m/s from 0.3 s to 1.3 s.",
            throughHubStart,
            throughHubTarget,
            driver = { t, _ ->
                if (t in 0.3..1.3) Translation2d(0.0, 2.0)
                else Translation2d.ZERO
            },
        ),
        Scenario(
            "Driver pushes into hub",
            "Driver holds the stick straight at the hub for 1 s; the field keeps the robot off it.",
            pose(2.6, 5.4),
            target(2.6, 2.6),
            driver = { t, _ ->
                if (t in 0.2..1.2) Translation2d(3.0, -1.4)
                else Translation2d.ZERO
            },
        ),
        Scenario(
            "Red side",
            "Through the red hub, red tower nearby.",
            pose(14.4, 4.0, 180.0),
            target(9.4, 4.1, 180.0),
        ),
    )
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------

private const val PX = 58.0 // pixels per meter
private const val MARGIN = 14.0

private fun f(v: Double) = String.format(Locale.US, "%.1f", v)

private fun sx(x: Double) = MARGIN + x * PX

private fun sy(y: Double) = MARGIN + (FlippingUtil.fieldSizeY - y) * PX

private fun pt(p: Translation2d) = "${f(sx(p.x))},${f(sy(p.y))}"

/**
 * Draws an obstacle, its inflated footprint (obstacle grown by the robot
 * radius) and its influence band. A stroke with round joins and width 2r is
 * exactly the shape grown by r for convex shapes.
 */
private fun renderObstacle(o: APObstacle, field: APPotentialField): String {
    val inflate = 2 * field.robotRadius * PX
    val band = 2 * (field.robotRadius + field.influenceDistance) * PX
    fun shape(extra: String) =
        when (o) {
            is APCircleObstacle ->
                """<circle cx="${f(sx(o.center.x))}" cy="${f(sy(o.center.y))}" r="${f(o.radius * PX)}" $extra/>"""
            is APVertexObstacle ->
                when (o.vertices.size) {
                    1 ->
                        """<polyline points="${pt(o.vertices[0])} ${pt(o.vertices[0])}" $extra/>"""
                    2 ->
                        """<polyline points="${pt(o.vertices[0])} ${pt(o.vertices[1])}" $extra/>"""
                    else ->
                        """<polygon points="${o.vertices.joinToString(" ") { pt(it) }}" $extra/>"""
                }
        }
    val join = """stroke-linejoin="round" stroke-linecap="round""""
    val isArea = o !is APVertexObstacle || o.vertices.size >= 3
    return buildString {
        append(shape("""class="band" stroke-width="${f(band)}" $join"""))
        append(shape("""class="inflated" stroke-width="${f(inflate)}" $join"""))
        if (isArea) append(shape("""class="obstacle""""))
    }
}

private fun arrow(
    from: Translation2d,
    vector: Translation2d,
    cls: String,
    scale: Double = 0.25,
): String {
    if (vector.norm < 0.05) return ""
    val to = from + vector * scale
    return """<line x1="${f(sx(from.x))}" y1="${f(sy(from.y))}" x2="${f(sx(to.x))}" y2="${f(sy(to.y))}" class="$cls" marker-end="url(#head-$cls)"/>"""
}

private fun speedColor(speed: Double, maxSpeed: Double): String {
    val hue = 230.0 * (1.0 - (speed / maxSpeed).coerceIn(0.0, 1.0))
    return "hsl(${f(hue)},85%,48%)"
}

/** One scenario's field drawing, as an SVG string. */
fun renderSvg(
    result: SimResult,
    field: APPotentialField,
    robot: SimRobotConfig,
): String {
    val w = 2 * MARGIN + FlippingUtil.fieldSizeX * PX
    val h = 2 * MARGIN + FlippingUtil.fieldSizeY * PX
    val samples = result.samples
    val s = result.scenario
    return buildString {
        append(
            """<svg viewBox="0 0 ${f(w)} ${f(h)}" xmlns="http://www.w3.org/2000/svg">"""
        )
        append("<defs>")
        for (cls in listOf("rep", "drv")) {
            append(
                """<marker id="head-$cls" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="$cls-head"/></marker>"""
            )
        }
        append(
            """<clipPath id="field-clip"><rect x="${f(sx(0.0))}" y="${f(sy(FlippingUtil.fieldSizeY))}" width="${f(FlippingUtil.fieldSizeX * PX)}" height="${f(FlippingUtil.fieldSizeY * PX)}"/></clipPath>"""
        )
        append("</defs>")
        append(
            """<rect x="${f(sx(0.0))}" y="${f(sy(FlippingUtil.fieldSizeY))}" width="${f(FlippingUtil.fieldSizeX * PX)}" height="${f(FlippingUtil.fieldSizeY * PX)}" class="carpet"/>"""
        )
        append(
            """<line x1="${f(sx(FlippingUtil.fieldSizeX / 2))}" y1="${f(sy(0.0))}" x2="${f(sx(FlippingUtil.fieldSizeX / 2))}" y2="${f(sy(FlippingUtil.fieldSizeY))}" class="midline"/>"""
        )
        append("""<g clip-path="url(#field-clip)">""")
        field.obstacles.forEach { append(renderObstacle(it, field)) }
        append("</g>")

        // Robot footprint every 0.5 s
        samples
            .filterIndexed { i, _ -> i % 25 == 0 }
            .forEach {
                append(
                    """<circle cx="${f(sx(it.pose.x))}" cy="${f(sy(it.pose.y))}" r="${f(robot.robotRadius * PX)}" class="footprint"/>"""
                )
                val nose =
                    it.pose.translation +
                        Translation2d(robot.robotRadius, it.pose.rotation)
                append(
                    """<line x1="${f(sx(it.pose.x))}" y1="${f(sy(it.pose.y))}" x2="${f(sx(nose.x))}" y2="${f(sy(nose.y))}" class="heading"/>"""
                )
            }
        // Path, colored by speed
        samples.zipWithNext().forEach { (a, b) ->
            append(
                """<line x1="${f(sx(a.pose.x))}" y1="${f(sy(a.pose.y))}" x2="${f(sx(b.pose.x))}" y2="${f(sy(b.pose.y))}" stroke="${speedColor(a.velocity.norm, robot.maxSpeed)}" class="path"/>"""
            )
        }
        // Force arrows
        samples
            .filterIndexed { i, _ -> i % 6 == 0 }
            .forEach {
                it.debug?.let { d ->
                    append(arrow(it.pose.translation, d.repulsive, "rep"))
                }
                append(arrow(it.pose.translation, it.driver, "drv"))
            }
        // Start and target
        append(
            """<circle cx="${f(sx(s.start.x))}" cy="${f(sy(s.start.y))}" r="6" class="start"/>"""
        )
        val t = s.target.reference
        append(
            """<circle cx="${f(sx(t.x))}" cy="${f(sy(t.y))}" r="7" class="target"/>"""
        )
        s.target.entryAngle?.let {
            val back = t.translation - Translation2d(0.9, it)
            append(
                """<line x1="${f(sx(back.x))}" y1="${f(sy(back.y))}" x2="${f(sx(t.x))}" y2="${f(sy(t.y))}" class="entry"/>"""
            )
        }
        append("</svg>")
    }
}

private val CSS =
    """
    :root { --bg:#f6f7f9; --card:#fff; --ink:#1d2330; --muted:#5d6675; --line:#d9dde4;
            --carpet:#e9ece8; --ok:#1f8a4c; --bad:#c23a2b; }
    @media (prefers-color-scheme: dark) {
      :root { --bg:#14171c; --card:#1d2128; --ink:#e7eaef; --muted:#9aa3b2; --line:#323844;
              --carpet:#262b26; --ok:#4cc27d; --bad:#ef6b5b; } }
    * { box-sizing:border-box; }
    body { margin:0; padding:24px 16px 48px; background:var(--bg); color:var(--ink);
           font:15px/1.5 system-ui, -apple-system, Segoe UI, sans-serif; }
    main { max-width:1100px; margin:0 auto; }
    h1 { font-size:22px; margin:0 0 4px; } h2 { font-size:17px; margin:0 0 2px; }
    p { margin:0 0 12px; color:var(--muted); }
    table { width:100%; border-collapse:collapse; margin:16px 0 28px; font-variant-numeric:tabular-nums; }
    th, td { text-align:left; padding:6px 8px; border-bottom:1px solid var(--line); }
    th { color:var(--muted); font-weight:600; font-size:13px; }
    .card { background:var(--card); border:1px solid var(--line); border-radius:10px; padding:16px; margin:0 0 20px; }
    .stats { color:var(--muted); font-size:13px; margin:8px 0 0; }
    .pass { color:var(--ok); font-weight:600; } .fail { color:var(--bad); font-weight:600; }
    .legend { display:flex; flex-wrap:wrap; gap:6px 18px; font-size:13px; color:var(--muted); margin:0 0 16px; }
    .legend span::before { content:""; display:inline-block; width:12px; height:12px; border-radius:3px;
                           margin-right:6px; vertical-align:-1px; background:var(--c); }
    svg { width:100%; height:auto; display:block; }
    .carpet { fill:var(--carpet); stroke:var(--ink); stroke-width:2; }
    .midline { stroke:var(--muted); stroke-dasharray:6 6; stroke-width:1; }
    .band { fill:none; stroke:#e0a13a; stroke-opacity:.16; }
    .inflated { fill:none; stroke:#c23a2b; stroke-opacity:.22; }
    .obstacle { fill:#6b7280; stroke:#3b4250; stroke-width:1.5; }
    .footprint { fill:none; stroke:var(--muted); stroke-dasharray:3 3; stroke-width:1; }
    .heading { stroke:var(--muted); stroke-width:1.5; }
    .path { stroke-width:3.5; stroke-linecap:round; }
    .rep { stroke:#d6336c; stroke-width:2; } .rep-head { fill:#d6336c; }
    .drv { stroke:#1c7ed6; stroke-width:2; } .drv-head { fill:#1c7ed6; }
    .start { fill:#2f9e44; stroke:#fff; stroke-width:2; }
    .target { fill:none; stroke:var(--ink); stroke-width:3; }
    .entry { stroke:var(--ink); stroke-width:2; stroke-dasharray:5 4; }
    """
        .trimIndent()

/** The full HTML report for [results]. */
fun renderReport(
    results: List<SimResult>,
    robot: SimRobotConfig,
    obstacles: List<APObstacle>,
): String {
    val field = defaultField(robot, obstacles)
    fun n(v: Double, digits: Int = 2) =
        String.format(Locale.US, "%.${digits}f", v)
    return buildString {
        append(
            "<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\">"
        )
        append(
            "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
        )
        append(
            "<title>APF Route Simulation</title><style>$CSS</style></head><body><main>"
        )
        append("<h1>Autopilot + potential field simulation</h1>")
        append(
            "<p>Robot radius ${n(robot.robotRadius)} m, influence ${n(field.influenceDistance)} m, " +
                "max ${n(robot.maxSpeed, 1)} m/s, accel ${n(robot.maxAcceleration, 1)} m/s², loop ${n(robot.dt * 1000, 0)} ms.</p>"
        )
        append(
            "<table><tr><th>Scenario</th><th>Result</th><th>Reached</th><th>Time (s)</th><th>Path (m)</th><th>Min clearance (m)</th></tr>"
        )
        results.forEach {
            val cls = if (it.passed) "pass" else "fail"
            append(
                "<tr><td>${it.scenario.name}</td><td class=\"$cls\">${if (it.passed) "pass" else "FAIL"}</td>" +
                    "<td>${if (it.reached) "yes" else "no"}</td><td>${n(it.time)}</td>" +
                    "<td>${n(it.pathLength)}</td><td>${n(it.minClearance, 3)}</td></tr>"
            )
        }
        append("</table>")
        append(
            "<div class=\"legend\"><span style=\"--c:#6b7280\">obstacle</span>" +
                "<span style=\"--c:rgba(194,58,43,.35)\">robot can't center here</span>" +
                "<span style=\"--c:rgba(224,161,58,.3)\">influence band</span>" +
                "<span style=\"--c:#d6336c\">repulsive velocity</span>" +
                "<span style=\"--c:#1c7ed6\">driver input</span>" +
                "<span style=\"--c:linear-gradient(90deg,hsl(230,85%,48%),hsl(0,85%,48%))\">path, slow → fast</span></div>"
        )
        results.forEach {
            val cls = if (it.passed) "pass" else "fail"
            append(
                "<section class=\"card\"><h2>${it.scenario.name}</h2><p>${it.scenario.description}</p>"
            )
            append(renderSvg(it, field, robot))
            append(
                "<p class=\"stats\"><span class=\"$cls\">${if (it.passed) "pass" else "FAIL"}</span> · " +
                    "${if (it.reached) "reached in ${n(it.time)} s" else "did not reach (${n(it.time)} s)"} · " +
                    "path ${n(it.pathLength)} m · min clearance ${n(it.minClearance, 3)} m" +
                    "${if (it.collided) " · collided" else ""}</p></section>"
            )
        }
        append("</main></body></html>")
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/** Parses `startX startY targetX targetY [entryDeg] [targetHeadingDeg]`. */
fun scenarioFromArgs(args: Array<String>): Scenario {
    val v = args.map { it.toDouble() }
    require(v.size in 4..6) {
        "Usage: startX startY targetX targetY [entryDeg] [targetHeadingDeg]"
    }
    val heading =
        v.getOrNull(5) ?: Math.toDegrees(atan2(v[3] - v[1], v[2] - v[0]))
    return Scenario(
        "Custom route",
        "(${v[0]}, ${v[1]}) → (${v[2]}, ${v[3]})" +
            (v.getOrNull(4)?.let { ", entry $it°" } ?: ""),
        pose(v[0], v[1], heading),
        target(v[2], v[3], heading, v.getOrNull(4)),
    )
}

fun main(args: Array<String>) {
    val robot = SimRobotConfig()
    val scenarios =
        if (args.isEmpty()) defaultScenarios()
        else listOf(scenarioFromArgs(args))
    val results = scenarios.map { simulate(it, robot) }

    val out = File("build/apf-sim").apply { mkdirs() }
    val report = File(out, "report.html")
    report.writeText(renderReport(results, robot, FIELD_OBSTACLES))

    results.forEach {
        println(
            String.format(
                Locale.US,
                "%-26s %-5s reached=%-5s time=%5.2fs path=%5.2fm minClearance=%6.3fm",
                it.scenario.name,
                if (it.passed) "PASS" else "FAIL",
                it.reached,
                it.time,
                it.pathLength,
                it.minClearance,
            )
        )
    }
    println("Report: ${report.absolutePath}")
}
