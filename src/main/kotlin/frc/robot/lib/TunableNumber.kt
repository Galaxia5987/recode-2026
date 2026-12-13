package frc.robot.lib

import frc.robot.TUNING_ENABLED
import java.util.function.DoubleSupplier
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber

/**
 * A number that can be tuned from the dashboard under [key] while
 * [TUNING_ENABLED]. Otherwise it is fixed at [default] and publishes nothing,
 * so it costs no NetworkTables read or log entry each loop.
 */
class TunableNumber(key: String, private val default: Double) : DoubleSupplier {
    private val entry =
        if (TUNING_ENABLED) LoggedNetworkNumber(key, default) else null

    fun get(): Double = entry?.get() ?: default

    override fun getAsDouble(): Double = get()
}
