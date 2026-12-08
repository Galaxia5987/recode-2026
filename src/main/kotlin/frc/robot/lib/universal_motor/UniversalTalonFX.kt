package frc.robot.lib.universal_motor

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.CANcoderConfiguration
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.ControlRequest
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.hardware.CANcoder
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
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
 *   linear mechanisms.
 *
 * ```
 *        Do Not pass this parameter if the motor does not actuate a linear mechanism (e.g., elevator or a linear intake).
 * ```
 */
class UniversalTalonFX(
    val port: Int,
    private val canbus: CANBus = CANBus(CANPort.CAN_S0),
    private val subsystem: String = getFileNameFromStack(),
    private val motorName: String = "motorId $port",
    private var config: TalonFXConfiguration = TalonFXConfiguration(),
    private val simGains: Gains = Gains(1.0),
    private val momentOfInertia: MomentOfInertia = 0.003.kg2m,
    private val gearRatio: Double = 1.0,
    private val linearSystemWheelDiameter: Distance = 0.m,
    private val absoluteEncoderOffset: Angle = 0.deg,
    private val logConfig: MotorLogConfig = MotorLogConfig(),
) : InputSource {
    init {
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
                logConfig,
            )
        }
    val inputs: LoggedMotorInputs = motorIO.inputs

    private var absoluteEncoder: CANcoder? = null

    /**
     * Sends a control request to the motor (e.g., voltage, velocity, position).
     *
     * @param control The control request to apply.
     */
    fun setControl(control: ControlRequest) = motorIO.setRequest(control)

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

    /**
     * Makes this motor follow [leader]. Both motors must be on the same CAN
     * bus. In simulation each motor is simulated separately, so a follower does
     * not move with its leader.
     *
     * @param alignment [MotorAlignmentValue.Opposed] if this motor spins
     *   opposite to the leader.
     */
    fun follow(
        leader: UniversalTalonFX,
        alignment: MotorAlignmentValue = MotorAlignmentValue.Aligned,
    ) = apply {
        require(leader.canbus.name == canbus.name) {
            "Motor $port can't follow motor ${leader.port}: different CAN buses"
        }
        setControl(Follower(leader.port, alignment))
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
