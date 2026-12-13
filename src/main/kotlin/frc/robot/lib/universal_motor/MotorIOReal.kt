package frc.robot.lib.universal_motor

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.ControlRequest
import com.ctre.phoenix6.hardware.TalonFX
import frc.robot.lib.extensions.toDistance
import frc.robot.lib.toLoggedNetworkGains
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance

/**
 * Real implementation of [MotorIO] for interacting with actual TalonFX
 * hardware.
 *
 * @param port The CAN ID of the motor controller.
 * @param canBus The CAN bus name (use empty string for default).
 * @param config The TalonFX configuration to apply on startup.
 * @param gearRatio The gear ratio between motor rotations and mechanism output.
 * @param diameter The diameter of the wheel/spool if used in a linear system.
 * @param type The kind of mechanism, which decides the logged position input.
 */
class MotorIOReal(
    private val motorName: String,
    private val subsystem: String,
    private val port: Int,
    private val canBus: CANBus,
    override val config: TalonFXConfiguration,
    private val gearRatio: Double,
    private val diameter: Distance,
    private val type: MotorType,
    private val absoluteEncoderOffset: Angle,
    private val logConfig: MotorLogConfig,
) : MotorIO {
    override val inputs = LoggedMotorInputs(type, diameter, gearRatio)
    private val motor = TalonFX(port, canBus)

    private val gains =
        config.Slot0.toLoggedNetworkGains(
            name = "$motorName/RealGains",
            subsystem = subsystem,
            motionMagicConfigs = config.MotionMagic,
        )

    // Fetched once; refreshed together in [updateInputs] with one call
    // instead of one blocking refresh per signal.
    private val supplyCurrent = motor.supplyCurrent
    private val statorCurrent = motor.statorCurrent
    private val motorVoltage = motor.motorVoltage
    private val velocity = motor.velocity
    private val position = motor.position
    private val controlMode = motor.controlMode

    private val signals: Array<BaseStatusSignal> =
        buildList {
                if (logConfig.current) add(supplyCurrent)
                if (logConfig.statorCurrent) add(statorCurrent)
                if (logConfig.voltage) add(motorVoltage)
                if (logConfig.velocity) add(velocity)
                if (logConfig.position || logConfig.absoluteEncoder)
                    add(position)
                if (logConfig.controlRequest) add(controlMode)
            }
            .toTypedArray()

    init {
        motor.configurator.apply(config)
    }

    override fun setRequest(controlRequest: ControlRequest) {
        motor.setControl(controlRequest)
    }

    override fun resetInternalEncoder(angle: Angle) {
        motor.setPosition(angle)
    }

    override fun applyConfiguration(configuration: TalonFXConfiguration) {
        motor.configurator.apply(configuration)
    }

    override fun updateInputs() {
        if (signals.isNotEmpty()) BaseStatusSignal.refreshAll(*signals)

        if (logConfig.current) inputs.current = supplyCurrent.value
        if (logConfig.statorCurrent) inputs.statorCurrent = statorCurrent.value
        if (logConfig.voltage) inputs.voltage = motorVoltage.value
        if (logConfig.velocity) inputs.velocity = velocity.value
        if (logConfig.position || logConfig.absoluteEncoder) {
            val angle = position.value
            if (logConfig.absoluteEncoder)
                inputs.absoluteEncoderPositionNoOffset =
                    angle - absoluteEncoderOffset
            if (logConfig.position) {
                inputs.position = angle
                inputs.distance = angle.toDistance(diameter, gearRatio)
            }
        }
        if (logConfig.controlRequest) {
            inputs.controlModeValue = controlMode.value.value
        }

        if (gains.updatePIDGains()) {
            motor.configurator.apply(gains.toSlotConfig())
        }

        if (gains.updateMotionMagicGains()) {
            motor.configurator.apply(gains.toMotionMagicConfig())
        }
    }
}
