package frc.robot.subsystems.intake.extender

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.ControlRequest
import frc.robot.lib.createDisableTriggerForCoast
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.deg_ps
import frc.robot.lib.extensions.m
import frc.robot.lib.universal_motor.ControlTarget
import frc.robot.lib.universal_motor.LoggedMotorInputs
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.MotorLogConfig
import frc.robot.lib.universal_motor.MotorType
import org.wpilib.hardware.bus.CANPort

interface ExtenderIO : ControlTarget {
    val inputs: LoggedMotorInputs

    fun updateInputs() {}

    override fun setControl(request: ControlRequest) {}
}

open class ExtenderIOReal(simConstraints: (LoggedMotorInputs) -> Unit = {}) :
    ExtenderIO {

    protected val motor =
        Motor(
            port = PORT,
            type = MotorType.LINEAR,
            canbus = CANBus(CANPort.CAN_S0),
            config = CONFIG,
            simGains = SIM_GAINS,
            gearRatio = GEAR_RATIO,
            linearSystemWheelDiameter = DIAMETER,
            logConfig =
                MotorLogConfig(
                    current = false,
                    velocity = true,
                    absoluteEncoder = false,
                    controlRequest = true,
                ),
            simConstraints = simConstraints,
        )

    init {
        createDisableTriggerForCoast(motor)
    }

    override val inputs: LoggedMotorInputs
        get() = motor.inputs

    override fun updateInputs() {
        motor.updateInputs()
    }

    override fun setControl(request: ControlRequest) {
        motor.setControl(request)
    }
}

/**
 * Simulated extender. It cannot close past zero, so the simulated inputs are
 * clamped before they are logged.
 */
class ExtenderIOSim :
    ExtenderIOReal(
        simConstraints = { inputs ->
            if (inputs.position <= 0.deg) {
                inputs.position = 0.deg
                inputs.distance = 0.m
                inputs.velocity = 0.deg_ps
            }
        }
    )
