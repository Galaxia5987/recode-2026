package frc.robot.lib.universal_motor

import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.ControlRequest
import frc.robot.lib.extensions.*
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Current
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.Voltage

/**
 * Interface that defines the common motor input/output operations for both real
 * and simulated motors.
 */
interface MotorIO {
    /** Current configuration for the TalonFX motor. */
    val config: TalonFXConfiguration

    /** Container for the current state of motor inputs. */
    val inputs: LoggedMotorInputs

    /**
     * Sends a control request to the motor (e.g., velocity, position, voltage
     * control).
     *
     * @param controlRequest The control request to apply.
     */
    fun setRequest(controlRequest: ControlRequest) {}

    fun resetInternalEncoder(angle: Angle = 0.deg) {}

    fun applyConfiguration(configuration: TalonFXConfiguration) {}

    /**
     * Updates the latest inputs from the motor or simulation. Should be called
     * periodically.
     */
    fun updateInputs() {}

    fun resetInputs() {}

    /**
     * Base class representing the observable inputs from a motor. Logged by
     * [LoggedMotorInputs], which logs only the position field that matches
     * the motor's [MotorType].
     */
    open class MotorInputs {
        /**
         * Current position of the mechanism. Logged only for
         * [MotorType.ROTATIONAL] motors.
         */
        var position: Angle = 0.deg

        /**
         * Linear distance the mechanism has moved, accounting for gear ratio
         * and wheel diameter. Logged only for [MotorType.LINEAR] motors.
         */
        var distance: Distance = 0.m

        var velocity: AngularVelocity = 0.rps

        /** Voltage applied to the motor. */
        var voltage: Voltage = 0.volts

        /** Current drawn by the motor. */
        var current: Current = 0.amps

        var statorCurrent = 0.amps

        var absoluteEncoderPositionNoOffset: Angle = 0.deg

        var controlModeValue: Int = 0
    }
}
