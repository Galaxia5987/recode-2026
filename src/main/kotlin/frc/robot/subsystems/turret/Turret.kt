package frc.robot.subsystems.turret

import com.ctre.phoenix6.controls.PositionVoltage
import frc.robot.lib.commands.supplierCommand
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.extensions.rot
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control
import org.wpilib.command3.Trigger
import org.wpilib.units.measure.Angle

object Turret : LoggedMechanism() {
    private val motor: Motor =
        Motor(
                port = PORT,
                config = CONFIG,
                gearRatio = RATIO,
                simGains = SIM_GAINS,
            )
            .addAbsoluteEncoder(ENCODER_ID, encoderConfig = ENCODER_CONFIG)
            .register()

    var setpoint: Angle by motor.control(PositionVoltage(0.0))
        private set

    val atSetpoint: Trigger by
        output(Trigger { motor.inputs.position.isNear(setpoint, TOLERANCE) })

    val motorPosition: Angle
        get() = motor.inputs.position

    val setAngle =
        supplierCommand<Angle> { angle ->
                setpoint = constraintTurretLimit(angle)

                whenOneShot {
                    atSetpoint.waitUntil()
                }
            }
            .withMechanismName("setAngle")

    fun constraintTurretLimit(angle: Angle): Angle {
        if (angle < REVERSE_LIMIT) return 1.rot + angle
        return angle
    }
}
