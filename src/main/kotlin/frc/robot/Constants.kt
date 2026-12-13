package frc.robot

import frc.robot.lib.Mode
import org.littletonrobotics.junction.LoggedRobot
import org.team5987.annotation.LogLevel
import org.team5987.annotation.LoggedOutput
import org.wpilib.command3.Trigger
import org.wpilib.driverstation.RobotState

const val LOOP_TIME = 0.02 // [s]

val logLevel = LogLevel.DEBUG

/**
 * Whether tunable values (gains, limits) are published to the dashboard and
 * read back each loop. Off at [LogLevel.COMP] or when the FMS is attached at
 * startup; then every tunable keeps its default value.
 */
val TUNING_ENABLED: Boolean =
    (logLevel == LogLevel.DEBUG || logLevel == LogLevel.DEV) &&
        !RobotState.isFMSAttached()

@LoggedOutput(LogLevel.COMP)
val CURRENT_MODE: Mode
    get() =
        if (LoggedRobot.isReal()) {
            Mode.REAL
        } else {
            if (System.getenv("isReplay") == "true") {
                Mode.REPLAY
            } else {
                Mode.SIM
            }
        }

val isSim = Trigger { CURRENT_MODE == Mode.SIM }

@LoggedOutput(LogLevel.COMP)
val isAuto = Trigger { RobotState.isAutonomous() } // TODO!!!

val isEnabled = Trigger { RobotState.isEnabled() } // TODO!!
