package frc.robot.subsystems.preShooter

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.VelocityVoltage
import frc.robot.lib.commands.addPeriodic
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control
import org.littletonrobotics.junction.Logger
import org.wpilib.command3.Mechanism
import org.wpilib.command3.Trigger
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.AngularVelocity

object PreShooter : Mechanism, PreShooterVelocityCommandFactory {
    val motor =
        Motor(
            canbus = CANBus(CANPort.CAN_S0),
            port = PORT,
            gearRatio = GEAR_RATIO,
            config = CONFIG,
            logConfig = LOG_CONFIG,
            simGains = SIM_GAINS,
        )
    private var setpoint: AngularVelocity by
        motor.control(VelocityVoltage(0.0))

    val atSetpoint = Trigger {
        motor.inputs.velocity.isNear(setpoint, SETPOINT_TOLERANCE)
    }

    init {
        addPeriodic(::periodic)
    }

    override fun setTarget(value: PreShooterVelocity) = this {
        setpoint = value.velocity
        atSetpoint.waitUntil()
    }

    private fun periodic() {
        motor.periodic()
        Logger.recordOutput("Subsystems/PreShooter/setpoint", setpoint)
        Logger.recordOutput("Subsystems/PreShooter/atSetpoint", atSetpoint)
    }
}
