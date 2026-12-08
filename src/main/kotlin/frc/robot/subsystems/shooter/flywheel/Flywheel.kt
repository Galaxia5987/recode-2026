package frc.robot.subsystems.shooter.flywheel

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.VelocityVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.signals.MotorAlignmentValue
import frc.robot.lib.commands.command
import frc.robot.lib.extensions.rps
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.UniversalTalonFX
import org.wpilib.command3.Trigger
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.AngularVelocity

object Flywheel : LoggedMechanism() {
    val mainMotor =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = MAIN_MOTOR_PORT,
                config = MOTOR_CONFIG,
                gearRatio = GEAR_RATIO,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()

    val auxMotor1 =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = FIRST_AUX_MOTOR_PORT,
                config = MOTOR_CONFIG,
                gearRatio = GEAR_RATIO,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()
    val auxMotor2 =
        UniversalTalonFX(
                canbus = CANBus(CANPort.CAN_S0),
                port = SECOND_AUX_MOTOR_PORT,
                config = MOTOR_CONFIG,
                gearRatio = GEAR_RATIO,
                logConfig = MOTOR_LOG_CONFIG,
            )
            .register()

    var setpoint: AngularVelocity by output(0.rps)
    val atSetpoint: Trigger by
        output(
            Trigger { mainMotor.inputs.velocity.isNear(setpoint, TOLERANCE) }
        )

    private val setpointError: AngularVelocity by output {
        setpoint - mainMotor.inputs.velocity
    }

    private val velocityVoltage = VelocityVoltage(0.0)

    init {
        auxMotor1.setControl(
            Follower(MAIN_MOTOR_PORT, MotorAlignmentValue.Opposed)
        )
        auxMotor2.setControl(
            Follower(MAIN_MOTOR_PORT, MotorAlignmentValue.Aligned)
        )
    }

    val setVelocity = command {
        mainMotor.setControl(VoltageOut(0.0))
    }

    //        supplierCommand<AngularVelocity> { velocity ->
    //                setpoint = velocity
    //
    // mainMotor.setControl(velocityVoltage.withVelocity(velocity))
    //
    //                whenOneShot {
    //                    atSetpoint.waitUntil()
    //                }
    //            }
    //            .configure {
    //                whenCanceled {
    //                    mainMotor.setControl(VoltageOut(0.0))
    //                }
    //            }
    //            .named("Subsystems/Flywheel/setVelocity")
}
