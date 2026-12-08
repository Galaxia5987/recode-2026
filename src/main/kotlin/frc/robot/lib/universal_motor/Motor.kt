package frc.robot.lib.universal_motor

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.CANcoderConfiguration
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.ControlRequest
import com.ctre.phoenix6.hardware.CANcoder
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue
import frc.robot.CURRENT_MODE
import frc.robot.lib.Gains
import frc.robot.lib.InputSource
import frc.robot.lib.Mode
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.kg2m
import frc.robot.lib.extensions.m
import frc.robot.lib.getFileNameFromStack
import frc.robot.lib.unit_test.allMotorsFromPorts
import org.littletonrobotics.junction.Logger
import org.wpilib.hardware.bus.CANPort
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.MomentOfInertia

/**
 * Represents a universal wrapper for a motor, which abstracts the real and
 * simulated implementations.
 *
 * @param port The CAN ID of the motor controller.
 * @param canbus The CAN bus name (optional, default is the default bus).
 * @param config Configuration for the TalonFX motor controller.
 * @param momentOfInertia The moment of inertia used in simulation.
 * @param gearRatio The gear ratio between the motor and the mechanism (default
 *   is 1.0).
 * @param linearSystemWheelDiameter The diameter of the wheel or spool for
 *   linear mechanisms. Required when [type] is [MotorType.LINEAR]; do not pass
 *   it otherwise.
 * @param type The kind of mechanism the motor drives. It decides whether the
 *   motor logs its position as an angle or as a distance.
 * @param simConstraints Runs in [Mode.SIM] only (not in replay), right after
 *   the simulated inputs are updated and before they are logged. It receives
 *   the inputs by reference and may modify them, e.g. to clamp the position to
 *   the mechanism's physical limits.
 *
 * Send requests with [setControl], or declare a property backed by a request
 * with [control] (see [ControlDelegate]).
 */
class Motor(
    val port: Int,
    val type: MotorType = MotorType.ROTATIONAL,
    internal val canbus: CANBus = CANBus(CANPort.CAN_S0),
    internal val subsystem: String = getFileNameFromStack(),
    private val motorName: String = "motorId $port",
    config: TalonFXConfiguration = TalonFXConfiguration(),
    internal val simGains: Gains = Gains(1.0),
    internal val momentOfInertia: MomentOfInertia = 0.003.kg2m,
    internal val gearRatio: Double = 1.0,
    internal val linearSystemWheelDiameter: Distance = 0.m,
    private val absoluteEncoderOffset: Angle = 0.deg,
    internal val logConfig: MotorLogConfig = MotorLogConfig(),
    private val simConstraints: (LoggedMotorInputs) -> Unit = {},
) : ControlTarget, InputSource {
    /** The configuration currently applied to the motor. */
    internal var config: TalonFXConfiguration = config
        private set

    init {
        require(type != MotorType.LINEAR || linearSystemWheelDiameter > 0.m) {
            "$subsystem/$motorName is LINEAR but has no linearSystemWheelDiameter"
        }

        if (CURRENT_MODE == Mode.SIM) {
            allMotorsFromPorts[port to canbus.name] = this
        }
    }

    private val motorIO: MotorIO =
        if (CURRENT_MODE == Mode.REAL)
            MotorIOReal(
                motorName,
                subsystem,
                port,
                canbus,
                config,
                gearRatio,
                linearSystemWheelDiameter,
                type,
                absoluteEncoderOffset,
                logConfig,
            )
        else {
            MotorIOSim(
                motorName,
                subsystem,
                momentOfInertia,
                config,
                simGains,
                gearRatio,
                linearSystemWheelDiameter,
                type,
                logConfig,
                if (CURRENT_MODE == Mode.SIM) simConstraints else { _ -> },
            )
        }
    val inputs: LoggedMotorInputs = motorIO.inputs

    private var absoluteEncoder: CANcoder? = null

    /**
     * Sends a control request to the motor (e.g., voltage, velocity, position).
     *
     * @param request The control request to apply.
     */
    override fun setControl(request: ControlRequest) =
        motorIO.setRequest(request)

    fun reset(angle: Angle = 0.deg) = motorIO.resetInternalEncoder(angle)

    override fun updateInputs() {
        motorIO.updateInputs()
        Logger.processInputs("Subsystems/$subsystem/$motorName", inputs)
    }

    fun addAbsoluteEncoder(
        encoderId: Int,
        canbus: CANBus = this.canbus,
        encoderConfig: CANcoderConfiguration,
        configureMotor: Boolean = true,
    ) = apply {
        if (CURRENT_MODE != Mode.REAL) return@apply
        absoluteEncoder =
            CANcoder(encoderId, canbus).apply {
                configurator.apply(encoderConfig)
            }
        if (configureMotor) {
            config.Feedback.FeedbackRemoteSensorID = encoderId
            config.Feedback.FeedbackSensorSource =
                FeedbackSensorSourceValue.FusedCANcoder
            motorIO.applyConfiguration(config)
        }
    }

    fun resetInputs() {
        motorIO.resetInputs()
    }

    /**
     * Applies [config] and keeps it as the motor's configuration, so later
     * changes (such as [addAbsoluteEncoder]) build on it.
     */
    fun applyConfiguration(config: TalonFXConfiguration) {
        this.config = config
        motorIO.applyConfiguration(config)
    }
}
