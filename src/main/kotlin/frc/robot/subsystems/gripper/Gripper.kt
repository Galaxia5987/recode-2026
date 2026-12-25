package frc.robot.subsystems.gripper

import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import frc.robot.lib.Gains
import frc.robot.lib.createCurrentLimits
import frc.robot.lib.extensions.amps
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.mm
import frc.robot.lib.logged_output.LoggedMechanism

object Gripper : LoggedMechanism() {

    const val PORT = 3
    val SIM_GAINS = Gains(kP = 2.3, kD = 4.56)
    val REAL_GAINS = Gains(kP = 2.3, kD = 4.56)
    const val GEAR_RATIO = 0.62
    val DIAMETER = 35.mm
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
        }
}
