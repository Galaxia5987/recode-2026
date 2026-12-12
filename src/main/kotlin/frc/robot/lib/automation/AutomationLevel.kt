package frc.robot.lib.automation

import frc.robot.lib.automation.AutomationFeature.Drive
import frc.robot.lib.automation.AutomationFeature.Intake
import frc.robot.lib.automation.AutomationFeature.Shooting

/**
 * How much the robot does for the driver: a named set of [AutomationFeature]s.
 *
 * The built-in levels are `data object`s, so a `when` over them is checked for
 * exhaustiveness. Anything else is a [Custom] level built with [Custom.of] or
 * [plus]/[minus], e.g. `Full - Shooting.AutoFire` for a match where the driver
 * wants to keep the trigger.
 */
sealed interface AutomationLevel {
    val name: String
    val features: Set<AutomationFeature>

    operator fun contains(feature: AutomationFeature): Boolean =
        feature in features

    /** A level with [feature] (or a whole group's features) added. */
    operator fun plus(feature: AutomationFeature): AutomationLevel =
        Custom("$name + ${feature.label}", features + feature)

    operator fun plus(more: Iterable<AutomationFeature>): AutomationLevel =
        Custom("$name + ${more.joinToString { it.label }}", features + more)

    /** A level without [feature]. */
    operator fun minus(feature: AutomationFeature): AutomationLevel =
        Custom("$name - ${feature.label}", features - feature)

    operator fun minus(less: Iterable<AutomationFeature>): AutomationLevel =
        Custom("$name - ${less.joinToString { it.label }}", features - less)

    /** Everything is the driver's job. Used when sensors can't be trusted. */
    data object Manual : AutomationLevel {
        override val name = "Manual"
        override val features = emptySet<AutomationFeature>()
    }

    /** The robot aims, the driver drives and decides when to shoot. */
    data object Assisted : AutomationLevel {
        override val name = "Assisted"
        override val features: Set<AutomationFeature> =
            setOf(
                Drive.HeadingLock,
                Shooting.TurretTracking,
                Shooting.HoodAdjust,
                Shooting.FlywheelPreSpin,
                Intake.AutoIndex,
            )
    }

    /** Everything but firing and driving to targets on its own. */
    data object SemiAuto : AutomationLevel {
        override val name = "Semi-Auto"
        override val features: Set<AutomationFeature> =
            Assisted.features +
                setOf(
                    Drive.ObstacleAvoidance,
                    Intake.GamePieceTracking,
                    Intake.AutoDeploy,
                )
    }

    /** Every feature there is. */
    data object Full : AutomationLevel {
        override val name = "Full"
        override val features: Set<AutomationFeature>
            get() = AutomationFeature.all
    }

    /** Any other combination. */
    data class Custom(
        override val name: String,
        override val features: Set<AutomationFeature>,
    ) : AutomationLevel {
        companion object {
            fun of(name: String, vararg features: AutomationFeature) =
                Custom(name, features.toSet())
        }
    }

    companion object {
        /** The built-in levels, least automated first. */
        val builtIn: List<AutomationLevel> by lazy {
            listOf(Manual, Assisted, SemiAuto, Full)
        }
    }
}

internal val AutomationFeature.label: String
    get() = this::class.simpleName ?: toString()
