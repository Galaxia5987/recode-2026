package frc.robot.subsystems.spindexer

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.VelocityVoltage
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.extensions.rps
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.UniversalTalonFX
import org.wpilib.command3.Trigger
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.AngularVelocity

object Spindexer : LoggedMechanism(), SpindexerVelocitiesCommandFactory {
    private val motor =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = PORT,
                config = MOTOR_CONFIG,
                simGains = SIM_GAINS,
            )
            .register()

    private val velocityRequest = VelocityVoltage(0.0)

    private var setpoint: AngularVelocity by output(0.rps)

    val atSetpoint: Trigger by
        output(
            Trigger {
                motor.inputs.velocity.isNear(setpoint, SETPOINT_TOLERANCE)
            }
        )

    override fun setTarget(value: SpindexerVelocities) = this {
        setpoint = value.velocity
        motor.setControl(velocityRequest.withVelocity(value.velocity))
        atSetpoint.waitUntil()
    }
}
