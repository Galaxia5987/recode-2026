package frc.robot.lib.automation

/**
 * One thing the robot can do on its own instead of the driver. An
 * [AutomationLevel] is just a set of these.
 *
 * Features are grouped by sealed sub-interfaces, so a level (or a check) can
 * talk about a whole group, `AutomationFeature.Shooting`, as well as a single
 * feature, `AutomationFeature.Shooting.AutoFire`.
 *
 * To add a feature, add a `data object` to the matching group, or a new group
 * as a `sealed interface`. It must stay in this package (a Kotlin rule for
 * sealed types); [all] and every group's members pick it up on their own.
 */
sealed interface AutomationFeature {

    /** Driving assists. */
    sealed interface Drive : AutomationFeature {
        /**
         * Keep the heading pointed at the target while the driver translates.
         */
        data object HeadingLock : Drive

        /** Drive to a scoring or pickup pose on its own. */
        data object AutoAlign : Drive

        /** Slow down or steer around field obstacles. */
        data object ObstacleAvoidance : Drive
    }

    /** Aiming and firing. */
    sealed interface Shooting : AutomationFeature {
        /** Turret tracks the target. */
        data object TurretTracking : Shooting

        /** Hood angle from the shooting table instead of a preset. */
        data object HoodAdjust : Shooting

        /** Flywheel spins up when a shot is likely, not only on a button. */
        data object FlywheelPreSpin : Shooting

        /** Fire as soon as the shot is ready, without the driver's trigger. */
        data object AutoFire : Shooting
    }

    /** Game piece handling. */
    sealed interface Intake : AutomationFeature {
        /** Drive towards a game piece seen by object detection. */
        data object GamePieceTracking : Intake

        /** Extend and run the intake when a game piece is close. */
        data object AutoDeploy : Intake

        /** Index into the spindexer without the operator. */
        data object AutoIndex : Intake
    }

    companion object {
        /** Every concrete feature, found from the sealed hierarchy. */
        val all: Set<AutomationFeature> by lazy {
            leaves(AutomationFeature::class)
        }
    }
}

/** Every concrete feature in group [G], e.g. `featuresOf<Shooting>()`. */
inline fun <reified G : AutomationFeature> featuresOf():
    Set<AutomationFeature> =
    AutomationFeature.all.filterTo(linkedSetOf()) { it is G }

/** The concrete `object` features under a sealed class, depth first. */
private fun leaves(
    type: kotlin.reflect.KClass<out AutomationFeature>
): Set<AutomationFeature> =
    type.sealedSubclasses.flatMapTo(linkedSetOf()) { sub ->
        sub.objectInstance?.let { setOf(it) } ?: leaves(sub)
    }
