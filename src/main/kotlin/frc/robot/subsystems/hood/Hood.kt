package frc.robot.subsystems.hood

import com.ctre.phoenix6.controls.PositionVoltage
import frc.robot.lib.commands.supplierCommand
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.extensions.deg
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.UniversalTalonFX
import org.wpilib.command3.Trigger
import org.wpilib.units.measure.Angle

object Hood : LoggedMechanism() {
    private val motor =
        UniversalTalonFX(
                port = PORT,
                canbus = CANBUS,
                config = CONFIG,
                gearRatio = GEAR_RATIO,
                simGains = SIM_GAINS,
                absoluteEncoderOffset = ABSOLUTE_ENCODER_OFFSET.deg,
            )
            .addAbsoluteEncoder(ENCODER_ID, CANBUS, ENCODER_CONFIG)
            .register()

    private var positionRequest = PositionVoltage(0.deg)

    private var setpoint: Angle by output(0.deg)

    private val setpointError: Angle by output {
        setpoint - motor.inputs.position
    }

    val atSetpoint: Trigger by
        output(Trigger { motor.inputs.position.isNear(setpoint, TOLERANCE) })

    val setPosition =
        supplierCommand<Angle> { angle ->
                setpoint = angle
                motor.setControl(positionRequest.withPosition(setpoint))

                whenOneShot { atSetpoint.waitUntil() }
            }
            .named("Subsystems/Hood/setPosition")
}
