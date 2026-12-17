package frc.robot.subsystems.elevator

import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import frc.robot.lib.Gains
import frc.robot.lib.createCurrentLimits
import frc.robot.lib.extensions.amps

const val PORT =2
val SIM_GAINS= Gains(kP = 2.3 , kD=4.56)
val REAL_GAINS= Gains(kP = 2.3 , kD = 4.56)
const val GEAS_RATIO= 0.57



val CONFIG =
    TalonFXConfiguration().apply {
        MotorOutput =
            MotorOutputConfigs().apply {
                NeutralMode = NeutralModeValue.Brake
                Inverted = InvertedValue.CounterClockwise_Positive
            }
        Slot0 = REAL_GAINS.toSlotConfig()
        CurrentLimits= createCurrentLimits(25.amps , 5.amps)
    }

enum class Level(val heightMeters: Double) {
    L0(0.0),
    L1(1.0),
    L2(2.0),
    L3(3.0),
    L4(4.0)
}
