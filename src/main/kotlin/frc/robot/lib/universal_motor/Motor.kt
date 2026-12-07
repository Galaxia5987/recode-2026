package frc.robot.lib.universal_motor

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.ControlRequest
import frc.robot.CURRENT_MODE
import frc.robot.lib.Gains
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
 * @param simConstraints Runs in [Mode.SIM] only (not in replay), right after the simulated
 *   inputs are updated and before they are logged. It receives the inputs by
 *   reference and may modify them, e.g. to clamp the position to the
 *   mechanism's physical limits.
 *
 * Send requests with [setControl], or declare a property backed by a request
 * with [control] (see [ControlDelegate]).
 */
class Motor(
    val port: Int,
    val type: MotorType = MotorType.ROTATIONAL,
    private val canbus: CANBus = CANBus(CANPort.CAN_S0),
    private val subsystem: String = getFileNameFromStack(),
    private val motorName: String = "motorId $port",
    private val config: TalonFXConfiguration = TalonFXConfiguration(),
    private val simGains: Gains = Gains(1.0),
    private val momentOfInertia: MomentOfInertia = 0.003.kg2m,
    private val gearRatio: Double = 1.0,
    private val linearSystemWheelDiameter: Distance = 0.m,
    private val absoluteEncoderOffset: Angle = 0.deg,
    private val logConfig: MotorLogConfig = MotorLogConfig(),
    private val simConstraints: (LoggedMotorInputs) -> Unit = {},
) : ControlTarget {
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

    /**
     * Sends a control request to the motor (e.g., voltage, velocity, position).
     *
     * @param request The control request to apply.
     */
    override fun setControl(request: ControlRequest) =
        motorIO.setRequest(request)

    fun reset(angle: Angle = 0.deg) = motorIO.resetInternalEncoder(angle)

    fun periodic() {
        motorIO.updateInputs()
        Logger.processInputs("Subsystems/$subsystem/$motorName", inputs)
    }

    fun resetInputs() {
        motorIO.resetInputs()
    }

    fun applyConfiguration(config: TalonFXConfiguration) {
        motorIO.applyConfiguration(config)
    }
}
