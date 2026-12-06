package frc.robot.lib.universal_motor

import frc.robot.lib.extensions.m
import frc.robot.lib.extensions.toAngle
import org.littletonrobotics.junction.LogTable
import org.littletonrobotics.junction.inputs.LoggableInputs
import org.wpilib.units.measure.Distance

/**
 * Loggable motor inputs. Only the position input that matches [type] is
 * logged: `Position` for [MotorType.ROTATIONAL] and `Distance` for
 * [MotorType.LINEAR]. In replay, a linear motor's [position] is rebuilt from
 * the logged distance.
 *
 * @param type The kind of mechanism the motor drives.
 * @param diameter The wheel/spool diameter, used only by linear motors.
 * @param gearRatio The gear ratio, used only by linear motors.
 */
class LoggedMotorInputs(
    val type: MotorType = MotorType.ROTATIONAL,
    private val diameter: Distance = 0.m,
    private val gearRatio: Double = 1.0,
) : MotorIO.MotorInputs(), LoggableInputs {
    override fun toLog(table: LogTable) {
        when (type) {
            MotorType.ROTATIONAL -> table.put("Position", position)
            MotorType.LINEAR -> table.put("Distance", distance)
        }
        table.put("Velocity", velocity)
        table.put("Voltage", voltage)
        table.put("Current", current)
        table.put("StatorCurrent", statorCurrent)
        table.put(
            "AbsoluteEncoderPositionNoOffset",
            absoluteEncoderPositionNoOffset,
        )
        table.put("ControlModeValue", controlModeValue)
    }

    override fun fromLog(table: LogTable) {
        when (type) {
            MotorType.ROTATIONAL -> position = table.get("Position", position)
            MotorType.LINEAR -> {
                distance = table.get("Distance", distance)
                position = distance.toAngle(diameter, gearRatio)
            }
        }
        velocity = table.get("Velocity", velocity)
        voltage = table.get("Voltage", voltage)
        current = table.get("Current", current)
        statorCurrent = table.get("StatorCurrent", statorCurrent)
        absoluteEncoderPositionNoOffset =
            table.get(
                "AbsoluteEncoderPositionNoOffset",
                absoluteEncoderPositionNoOffset,
            )
        controlModeValue = table.get("ControlModeValue", controlModeValue)
    }
}
