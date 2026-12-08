package frc.robot.subsystems.intake.roller

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.signals.MotorAlignmentValue
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.volts
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.universal_motor.UniversalTalonFX
import org.wpilib.command3.Command
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.Voltage

object Roller : LoggedMechanism() {
    private val mainMotor =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = MAIN_MOTOR_PORT,
                config = MOTOR_CONFIG,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()
    private val auxMotor =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = AUX_MOTOR_PORT,
                config = MOTOR_CONFIG,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()

    init {
        auxMotor.setControl(
            Follower(MAIN_MOTOR_PORT, MotorAlignmentValue.Opposed)
        )
    }

    private val voltageOut = VoltageOut(0.0)

    private fun setVoltage(voltage: Voltage): UnnamedCommand = this {
        mainMotor.setControl(voltageOut.withOutput(voltage))
    }

    fun intake(): Command =
        setVoltage(CLOCKWISE).named("Subsystems/Roller/intake")

    fun outtake(): Command =
        setVoltage(-CLOCKWISE).named("Subsystems/Roller/outtake")

    fun stop(): Command = setVoltage(0.0.volts).named("Subsystems/Roller/stop")
}
