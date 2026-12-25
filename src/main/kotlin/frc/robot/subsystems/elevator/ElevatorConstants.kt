package frc.robot.subsystems.elevator

import com.ctre.phoenix6.configs.MotorOutputConfigs
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import frc.robot.lib.Gains
import frc.robot.lib.createCurrentLimits
import frc.robot.lib.extensions.amps
import frc.robot.lib.extensions.cm
import frc.robot.lib.extensions.mm
import org.wpilib.units.measure.Distance

const val PORT =2
val SIM_GAINS= Gains(kP = 2.3 , kD=4.56)
val REAL_GAINS= Gains(kP = 2.3 , kD = 4.56)
const val GEAR_RATIO= 0.57
val DIAMETER = 32.5.mm
val TOLERANCE = 2.cm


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

enum class Level(val heightMeters: Distance) {
    L0(0.0.cm),
    L1(30.0.cm),
    L2(50.0.cm),
    L3(70.0.cm),
    L4(90.0.cm)
}
