package frc.robot.subsystems.intake.roller

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.signals.MotorAlignmentValue
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.addPeriodic
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.volts
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control
import org.wpilib.command3.Command
import org.wpilib.command3.Mechanism
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.Voltage

object Roller : Mechanism {
    private val mainMotor =
        Motor(
            canbus = CANBus(CANPort.CAN_S0),
            port = MAIN_MOTOR_PORT,
            config = MOTOR_CONFIG,
            logConfig = MOTOR_LOG_CONFIG,
        )
    private val auxMotor =
        Motor(
            canbus = CANBus(CANPort.CAN_S0),
            port = AUX_MOTOR_PORT,
            config = MOTOR_CONFIG,
            logConfig = MOTOR_LOG_CONFIG,
        )

    init {
        auxMotor.setControl(
            Follower(MAIN_MOTOR_PORT, MotorAlignmentValue.Opposed)
        )
        addPeriodic(::periodic)
    }

    private var voltage: Voltage by mainMotor.control(VoltageOut(0.0))

    private fun setVoltage(output: Voltage): UnnamedCommand = this {
        voltage = output
    }

    private fun periodic() {
        mainMotor.periodic()
        auxMotor.periodic()
    }

    fun intake(): Command =
        setVoltage(CLOCKWISE).named("Subsystems/Roller/intake")

    fun outtake(): Command =
        setVoltage(-CLOCKWISE).named("Subsystems/Roller/outtake")

    fun stop(): Command = setVoltage(0.0.volts).named("Subsystems/Roller/stop")
}
