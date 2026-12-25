package frc.robot.subsystems.elevator

import com.ctre.phoenix6.controls.PositionVoltage
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.extensions.meters
import frc.robot.lib.extensions.toAngle
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.MotorType
import frc.robot.lib.universal_motor.control
import org.wpilib.command3.Command
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance

object Elevator : LoggedMechanism() {
    private val motor =
        Motor(
                port = PORT,
                type = MotorType.LINEAR,
                config = CONFIG,
                simGains = SIM_GAINS,
                gearRatio = GEAR_RATIO,
                linearSystemWheelDiameter = DIAMETER,
            )
            .register()

    private var position: Angle by motor.control(PositionVoltage(0.0))

    var setpoint: Distance by output(0.meters)
        private set

    val atSetpoint by output {
        motor.inputs.distance.isNear(setpoint, TOLERANCE)
    }

    fun setLevel(level: Level): Command =
        this {
                setpoint = level.heightMeters
                position = level.heightMeters.toAngle(DIAMETER, GEAR_RATIO)

                atSetpoint.waitUntil()
            }
            .withMechanismName("setLevel")
}
