package frc.robot.lib

import org.wpilib.tunable.TunableBoolean
import org.wpilib.tunable.TunableDouble
import org.wpilib.tunable.Tunables

/** The number published at `/Tunables/[path]`, created on first use. */
fun tunableDouble(path: String, default: Double): TunableDouble =
    Tunables.addDouble(path, default)

/** The boolean published at `/Tunables/[path]`, created on first use. */
fun tunableBoolean(path: String, default: Boolean): TunableBoolean =
    Tunables.addBoolean(path, default)
