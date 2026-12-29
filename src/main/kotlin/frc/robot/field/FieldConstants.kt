package frc.robot.field

import frc.robot.lib.extensions.flipIfNeeded
import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.mirror
import frc.robot.lib.extensions.mm
import frc.robot.lib.extensions.periodic
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.shape.Rectangle2d
import org.wpilib.units.measure.Distance

// Blue alliance positions in the field center frame, see FieldFrame.kt. The
// red ones are the same positions flipped.

val ALLIANCE_ZONE_WIDTH: Distance = 4.03.m
val EXTENDED_ALLIANCE_ZONE_WIDTH: Distance = 5.237.m

internal val HUB_TRANSLATION_BLUE = Translation2d(3650.09.mm, 0.mm)

val HUB_TRANSLATION: Translation2d by periodic {
    HUB_TRANSLATION_BLUE.flipIfNeeded()
}

private val OUTPOST_FEED_TRANSLATION = Translation2d(5.6635.m, 2.4345.m)

val OUTPOST_LOCATION: Translation2d by periodic {
    OUTPOST_FEED_TRANSLATION.flipIfNeeded()
}

private val DEPOT_TRANSLATION_BLUE = OUTPOST_FEED_TRANSLATION.mirror()

val DEPOT_TRANSLATION: Translation2d by periodic {
    DEPOT_TRANSLATION_BLUE.flipIfNeeded()
}

private val ALLIANCE_ZONE_BLUE_RECTANGLE =
    Rectangle2d(
        Translation2d(
            FIELD_LENGTH / 2.0 - ALLIANCE_ZONE_WIDTH,
            Int.MIN_VALUE.m,
        ),
        Translation2d(FIELD_LENGTH / 2.0, Int.MAX_VALUE.m),
    )

private val EXTENDED_ALLIANCE_ZONE_BLUE_RECTANGLE =
    Rectangle2d(
        Translation2d(
            FIELD_LENGTH / 2.0 - EXTENDED_ALLIANCE_ZONE_WIDTH,
            Int.MIN_VALUE.m,
        ),
        Translation2d(FIELD_LENGTH / 2.0, Int.MAX_VALUE.m),
    )

val ALLIANCE_ZONE: Rectangle2d by periodic {
    ALLIANCE_ZONE_BLUE_RECTANGLE.flipIfNeeded()
}

val EXTENDED_ALLIANCE_ZONE: Rectangle2d by periodic {
    EXTENDED_ALLIANCE_ZONE_BLUE_RECTANGLE.flipIfNeeded()
}

internal val CLIMB_RECTANGLE_BLUE =
    Rectangle2d(Translation2d(7.2105, -0.3285), Translation2d(8.2705, 0.9215))

val CLIMB_RECTANGLE: Rectangle2d by periodic {
    CLIMB_RECTANGLE_BLUE.flipIfNeeded()
}

private val OUTPOST_CROSS_LINE_BLUE_RECTANGLE =
    Rectangle2d(
        Translation2d(-FIELD_LENGTH / 2.0, 0.m),
        Translation2d(FIELD_LENGTH / 2.0, Int.MAX_VALUE.m),
    )

val OUTPOST_CROSS_LINE_RECTANGLE: Rectangle2d by periodic {
    OUTPOST_CROSS_LINE_BLUE_RECTANGLE.flipIfNeeded()
}

private val DEPOT_SIDE_DOUBLE_FEEDING_RECTANGLE_BLUE: Rectangle2d =
    Rectangle2d(Translation2d(0.4185, 2.9345), Translation2d(4.2205, 3.8345))

private val OUTPOST_SIDE_DOUBLE_FEEDING_RECTANGLE_BLUE: Rectangle2d =
    DEPOT_SIDE_DOUBLE_FEEDING_RECTANGLE_BLUE.mirror()

val DEPOT_SIDE_DOUBLE_FEEDING_RECTANGLE: Rectangle2d by periodic {
    DEPOT_SIDE_DOUBLE_FEEDING_RECTANGLE_BLUE.flipIfNeeded()
}

val OUTPOST_SIDE_DOUBLE_FEEDING_RECTANGLE: Rectangle2d by periodic {
    OUTPOST_SIDE_DOUBLE_FEEDING_RECTANGLE_BLUE.flipIfNeeded()
}
