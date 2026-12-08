package frc.robot.subsystems.intake.funnel

import com.ctre.phoenix6.controls.VoltageOut
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control

object Funnel : LoggedMechanism(), FunnelStateCommandFactory {
    private val mainMotor =
        Motor(
                port = MAIN_MOTOR_PORT,
                config = MOTOR_CONFIG,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()

    private var voltage by mainMotor.control(VoltageOut(0.0))

    override fun setTarget(value: FunnelState): UnnamedCommand = this {
        voltage = value.voltage
    }
}
