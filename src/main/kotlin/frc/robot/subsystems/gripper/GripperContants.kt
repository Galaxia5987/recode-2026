package frc.robot.subsystems.gripper

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.CANrangeConfiguration
import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import frc.robot.lib.createCurrentLimits
import frc.robot.lib.extensions.amps
import frc.robot.lib.extensions.sec
import frc.robot.lib.extensions.volts
import org.team5987.annotation.command_enum.CommandEnum
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.Voltage

const val PORT = 18
const val CAN_RANGE_PORT = 2
val CAN_BUS = CANBus(CANPort.CAN_S1)

// Placeholders: tune on the robot from the logged StatorCurrent. The current
// must be above what the free-spinning rollers draw, and the time must be
// longer than the spike when the motor starts.
val HAS_CUBE_CURRENT = 15.amps
val HAS_CUBE_TIME = 0.2.sec

val CONFIG =
    TalonFXConfiguration().apply {
        MotorOutput =
            MotorOutputConfigs().apply {
                NeutralMode = NeutralModeValue.Coast
                Inverted = InvertedValue.Clockwise_Positive
            }
        CurrentLimits = createCurrentLimits(25.amps, 5.amps)
    }

val CAN_RANGE_CONFIG =
    CANrangeConfiguration().apply {
        FovParams.apply {
            FOVRangeX = 13.0 // [deg]
            FOVRangeY = 27.0 // [deg]
        }
        ProximityParams.ProximityThreshold = 0.2 // [m]
    }

@CommandEnum
enum class GripperState(val voltage: Voltage) {
    INTAKE(12.volts),
    OUTTAKE((-12).volts),
    STOP(0.volts),
}
