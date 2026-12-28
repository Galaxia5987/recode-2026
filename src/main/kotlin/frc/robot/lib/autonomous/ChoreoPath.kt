package frc.robot.lib.autonomous

import choreo.Choreo
import choreo.trajectory.EventMarker
import choreo.trajectory.SwerveSample
import choreo.trajectory.Trajectory
import frc.robot.drive
import frc.robot.field.swapBlueCornerAndCenter
import frc.robot.lib.IS_RED
import frc.robot.lib.commands.invoke
import kotlin.math.PI
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Command
import org.wpilib.command3.Coroutine
import org.wpilib.math.geometry.Translation2d
import org.wpilib.system.Timer

/**
 * Converts from Choreo's blue corner origin to the field center. Choreo's axes
 * point the opposite way, so everything but the origin is a half turn.
 */
internal fun Trajectory<SwerveSample>.toFieldCenter():
    Trajectory<SwerveSample> {
    val samples =
        samples().map {
            val position = Translation2d(it.x, it.y).swapBlueCornerAndCenter()
            SwerveSample(
                it.t,
                position.x,
                position.y,
                it.heading + PI,
                -it.vx,
                -it.vy,
                it.omega,
                -it.ax,
                -it.ay,
                it.alpha,
                it.moduleForcesX().negated(),
                it.moduleForcesY().negated(),
            )
        }
    return Trajectory(name(), samples, splits(), events())
}

private fun DoubleArray.negated() = DoubleArray(size) { -this[it] }

/**
 * A Choreo trajectory from `deploy/choreo`, whose event markers run their
 * bindings in [markers].
 *
 * Don't extend this directly: KSP generates an object for every `.traj` file in
 * `frc.robot.autonomous.paths`.
 */
abstract class ChoreoPath(
    val name: String,
    private val markers: MarkerBindings,
) {
    private val trajectory: Trajectory<SwerveSample> by lazy {
        Choreo.loadTrajectory<SwerveSample>(name).orElseThrow {
            IllegalStateException("Failed to load Choreo trajectory '$name'")
        }
    }

    /**
     * Follows the path, flipped for the red alliance, running each event
     * marker's binding in this command's coroutine when its time is reached.
     *
     * A binding that awaits a command blocks the path: the drive stops and the
     * path's timer pauses until the binding returns. Fork a command to run it
     * alongside the path; forked commands are canceled when the path ends.
     *
     * @param mirrored Mirror the path across the field's long axis, to run a
     *   path drawn for one side of the field on the other side.
     */
    fun follow(mirrored: Boolean = false): Command =
        drive {
                val trajectory = resolve(mirrored)
                Logger.recordOutput("Autonomous/Trajectory", *trajectory.poses)

                val pendingEvents =
                    ArrayDeque(trajectory.events().sortedBy { it.timestamp })
                val timer = Timer().apply { start() }
                while (timer.get() < trajectory.totalTime) {
                    val reached = pendingEvents.popReached(timer.get())
                    if (reached.isNotEmpty()) {
                        timer.stop()
                        runMarkers(reached)
                        timer.start()
                    }
                    drive.followTrajectory(
                        trajectory.sampleAt(timer.get(), false).get()
                    )
                    yield()
                }
                drive.stop()
                with(markers) { pendingEvents.forEach { runMarker(it.event) } }
            }
            .whenCanceled(drive::stop)
            .named(if (mirrored) "$name (Mirrored)" else name)

    /** Runs the bindings of [events], stopping the drive while they block. */
    private fun Coroutine.runMarkers(events: List<EventMarker>) {
        val stopWhileBlocked =
            drive {
                    // Bindings that don't block return in this cycle, and the
                    // path drives on before this ever stops the drive.
                    yield()
                    while (true) {
                        drive.stop()
                        yield()
                    }
                }
                .named("$name/stopWhileBlocked")
        fork(stopWhileBlocked)
        with(markers) { events.forEach { runMarker(it.event) } }
        scheduler().cancel(stopWhileBlocked)
    }

    /**
     * Resets odometry to the start of the path, as [follow] with the same
     * [mirrored] would drive it.
     */
    fun resetOdometry(mirrored: Boolean = false): Command =
        drive {
                drive.resetOdometry(
                    resolve(mirrored).getInitialPose(false).get()
                )
            }
            .named("$name/resetOdometry")

    private fun resolve(mirrored: Boolean): Trajectory<SwerveSample> =
        trajectory
            .let { if (mirrored) it.mirrorY() else it }
            .let { if (IS_RED) it.flipped() else it }
            .toFieldCenter()

    private fun ArrayDeque<EventMarker>.popReached(
        time: Double
    ): List<EventMarker> {
        val reached = mutableListOf<EventMarker>()
        while (firstOrNull()?.let { it.timestamp <= time } == true) {
            reached += removeFirst()
        }
        return reached
    }
}
