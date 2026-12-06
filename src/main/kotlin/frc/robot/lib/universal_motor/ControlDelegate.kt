package frc.robot.lib.universal_motor

import com.ctre.phoenix6.controls.*
import frc.robot.lib.extensions.amps
import frc.robot.lib.extensions.deg
import frc.robot.lib.extensions.rps
import frc.robot.lib.extensions.volts
import frc.robot.lib.extensions.with
import kotlin.properties.ReadWriteProperty
import kotlin.reflect.KProperty
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Current
import org.wpilib.units.measure.Voltage

/** Anything that accepts Phoenix control requests, such as a [Motor]. */
fun interface ControlTarget {
    fun setControl(request: ControlRequest)
}

/**
 * A property backed by a control request. Assigning the property fills in the
 * request and sends it to the [target]; reading it returns the last value that
 * was assigned (the setpoint).
 *
 * The caller builds the request, so its type, slot, FOC and feedforward stay in
 * the subsystem:
 * ```
 * private var setpoint: Angle by motor.control(PositionVoltage(0.0).withSlot(1))
 * ...
 * setpoint = 30.deg // sends the request
 * ```
 *
 * Nothing is sent until the property is first assigned.
 */
class ControlDelegate<R : ControlRequest, T>(
    private val target: ControlTarget,
    private val request: R,
    private var value: T,
    private val apply: R.(T) -> R,
) : ReadWriteProperty<Any?, T> {
    override fun getValue(thisRef: Any?, property: KProperty<*>): T = value

    override fun setValue(thisRef: Any?, property: KProperty<*>, value: T) {
        this.value = value
        target.setControl(request.apply(value))
    }
}

/**
 * Escape hatch for request types without a dedicated overload: [apply] fills
 * the request with the assigned value.
 */
fun <R : ControlRequest, T> ControlTarget.control(
    request: R,
    initial: T,
    apply: R.(T) -> R,
) = ControlDelegate(this, request, initial, apply)

// Open-loop requests
fun ControlTarget.control(request: VoltageOut) =
    control<VoltageOut, Voltage>(request, 0.volts) { this with it }

fun ControlTarget.control(request: DutyCycleOut) =
    control<DutyCycleOut, Double>(request, 0.0) { this with it }

fun ControlTarget.control(request: TorqueCurrentFOC) =
    control<TorqueCurrentFOC, Current>(request, 0.amps) { this with it }

// Position requests
fun ControlTarget.control(request: PositionVoltage) =
    control<PositionVoltage, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: PositionDutyCycle) =
    control<PositionDutyCycle, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: PositionTorqueCurrentFOC) =
    control<PositionTorqueCurrentFOC, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: MotionMagicVoltage) =
    control<MotionMagicVoltage, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: MotionMagicDutyCycle) =
    control<MotionMagicDutyCycle, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: MotionMagicTorqueCurrentFOC) =
    control<MotionMagicTorqueCurrentFOC, Angle>(request, 0.deg) {
        this with it
    }

fun ControlTarget.control(request: MotionMagicExpoVoltage) =
    control<MotionMagicExpoVoltage, Angle>(request, 0.deg) { this with it }

fun ControlTarget.control(request: MotionMagicExpoTorqueCurrentFOC) =
    control<MotionMagicExpoTorqueCurrentFOC, Angle>(request, 0.deg) {
        this with it
    }

// Velocity requests
fun ControlTarget.control(request: VelocityVoltage) =
    control<VelocityVoltage, AngularVelocity>(request, 0.rps) { this with it }

fun ControlTarget.control(request: VelocityDutyCycle) =
    control<VelocityDutyCycle, AngularVelocity>(request, 0.rps) {
        this with it
    }

fun ControlTarget.control(request: VelocityTorqueCurrentFOC) =
    control<VelocityTorqueCurrentFOC, AngularVelocity>(request, 0.rps) {
        this with it
    }

fun ControlTarget.control(request: MotionMagicVelocityVoltage) =
    control<MotionMagicVelocityVoltage, AngularVelocity>(request, 0.rps) {
        this with it
    }

fun ControlTarget.control(request: MotionMagicVelocityTorqueCurrentFOC) =
    control<MotionMagicVelocityTorqueCurrentFOC, AngularVelocity>(
        request,
        0.rps,
    ) {
        this with it
    }
