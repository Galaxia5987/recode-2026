package frc.robot.subsystems.elevator

import com.ctre.phoenix6.CANBus
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.MotorType
import frc.robot.subsystems.hood.GEAR_RATIO

object Elevator : LoggedMechanism() {
   private val motor =
       Motor(
           port = PORT,
           type = MotorType.LINEAR,
           config = CONFIG ,
           simGains = SIM_GAINS,
           gearRatio = GEAR_RATIO,
           linearSystemWheelDiameter =
       )

}