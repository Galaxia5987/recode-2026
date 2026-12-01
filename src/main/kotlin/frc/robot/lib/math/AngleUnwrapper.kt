package frc.robot.lib.math

import org.wpilib.math.util.MathUtil

/** Turns a wrapped angle stream (-π..π) into a continuous one, in radians. */
class AngleUnwrapper {
    private var last: Double? = null
    private var accumulated = 0.0

    fun reset() {
        last = null
    }

    fun update(wrappedRad: Double): Double {
        accumulated =
            last?.let { accumulated + MathUtil.angleModulus(wrappedRad - it) }
                ?: wrappedRad
        last = wrappedRad
        return accumulated
    }
}
