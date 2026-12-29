package frc.robot.subsystems.elevator

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import frc.robot.lib.Gains
import frc.robot.lib.createCurrentLimits
import frc.robot.lib.extensions.amps
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.mm
import frc.robot.lib.extensions.rot
import frc.robot.lib.extensions.toDistance
import org.team5987.annotation.command_enum.CommandEnum
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.Distance

const val MAIN_PORT = 16
const val AUX_PORT = 15
val CAN_BUS = CANBus(CANPort.CAN_S1)
val SIM_GAINS = Gains(kP = 2.3, kD = 4.56)
val REAL_GAINS = Gains(kP = 25.0, kD = 0.2, kS = 0.5, kG = 1.2)
const val GEAR_RATIO = 1 / 6.67
val DIAMETER = 48.54.mm
val TOLERANCE = 2.cm

val CONFIG =

    TalonFXConfiguration().apply {
        MotorOutput =
            MotorOutputConfigs().apply {
                NeutralMode = NeutralModeValue.Brake
                Inverted = InvertedValue.CounterClockwise_Positive
            }
        Slot0 = REAL_GAINS.toSlotConfig()
        CurrentLimits = createCurrentLimits(25.amps, 5.amps)
        SoftwareLimitSwitch.apply {
            ForwardSoftLimitEnable = true
            ReverseSoftLimitEnable = true
            ForwardSoftLimitThreshold = 18.049
            ReverseSoftLimitThreshold = 0.0
        }
        MotionMagic.apply {
            MotionMagicCruiseVelocity = 100.0
            MotionMagicAcceleration = 180.0
            MotionMagicJerk = 1600.0
        }
    }

@CommandEnum
enum class Level(val height: Distance) {
    CLOSE(0.0.cm),
    MID(20.0.cm),
    HIGH(38.0.cm),
    TOP(18.0.rot.toDistance(DIAMETER, GEAR_RATIO)),
}
