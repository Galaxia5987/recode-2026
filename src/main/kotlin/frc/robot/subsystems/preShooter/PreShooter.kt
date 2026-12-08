package frc.robot.subsystems.preShooter

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.VelocityVoltage
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control
import org.wpilib.command3.Trigger
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.AngularVelocity

object PreShooter : LoggedMechanism(), PreShooterVelocityCommandFactory {
    val motor =
        Motor(
                canbus = CANBus(CANPort.CAN_S0),
                port = PORT,
                gearRatio = GEAR_RATIO,
                config = CONFIG,
                logConfig = LOG_CONFIG,
                simGains = SIM_GAINS,
            )
            .register()

    private var setpoint: AngularVelocity by motor.control(VelocityVoltage(0.0))

    val atSetpoint: Trigger by
        output(
            Trigger {
                motor.inputs.velocity.isNear(setpoint, SETPOINT_TOLERANCE)
            }
        )

    override fun setTarget(value: PreShooterVelocity) = this {
        setpoint = value.velocity
        atSetpoint.waitUntil()
    }
}
