package frc.robot.subsystems.elevator

import com.ctre.phoenix6.controls.DynamicMotionMagicTorqueCurrentFOC
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC
import com.ctre.phoenix6.controls.PositionVoltage
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.createDisableTriggerForCoast
import frc.robot.lib.extensions.meters
import frc.robot.lib.extensions.toAngle
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.MotorType
import frc.robot.lib.universal_motor.control
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance

object Elevator : LoggedMechanism(), LevelCommandFactory {
    private val motor =
        Motor(
                port = MAIN_PORT,
                type = MotorType.LINEAR,
                canbus = CAN_BUS,
                config = CONFIG,
                simGains = SIM_GAINS,
                gearRatio = GEAR_RATIO,
                linearSystemWheelDiameter = DIAMETER,
            )
            .register()

    init {
        motor.reset()
        addFollower(motor, AUX_PORT).reset()
        createDisableTriggerForCoast(motor)
    }

    private var position: Angle by motor.control(MotionMagicTorqueCurrentFOC(0.0))

    var setpoint: Distance by output(0.meters)
        private set

    val atSetpoint by output {
        motor.inputs.distance.isNear(setpoint, TOLERANCE)
    }

    override fun setTarget(value: Level): UnnamedCommand = this {
        setpoint = value.height
        position = value.height.toAngle(DIAMETER, GEAR_RATIO)

        atSetpoint.waitUntil()
    }
}
