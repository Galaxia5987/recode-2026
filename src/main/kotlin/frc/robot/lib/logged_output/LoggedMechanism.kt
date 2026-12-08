package frc.robot.lib.logged_output

import com.ctre.phoenix6.controls.ControlRequest
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.signals.MotorAlignmentValue
import frc.robot.lib.InputSource
import frc.robot.lib.commands.SupplierCommand
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.addPeriodic
import frc.robot.lib.extensions.PeriodicDelegate
import frc.robot.lib.extensions.log
import frc.robot.lib.extensions.periodic
import frc.robot.lib.universal_motor.ControlDelegate
import frc.robot.lib.universal_motor.Motor
import kotlin.properties.ReadOnlyProperty
import kotlin.reflect.KProperty
import org.wpilib.command3.Command
import org.wpilib.command3.Mechanism
import org.wpilib.command3.Trigger

abstract class LoggedMechanism : Mechanism, OutputRecorder {
    final override val logPath = "Subsystems/$name"
    private val _outputs = linkedMapOf<String, () -> Any?>()
    private val inputSources = mutableListOf<InputSource>()

    val outputs: Map<String, () -> Any?> = _outputs

    init {
        addPeriodic {
            inputSources.forEach { it.updateInputs() }
            periodic()
            logOutputs()
        }
    }

    open fun periodic() {}

    private fun logOutputs() = _outputs.forEach { (key, value) ->
        value()?.log(key)
    }

    protected operator fun <T> StoredOutput<T>.provideDelegate(
        thisRef: LoggedMechanism,
        property: KProperty<*>,
    ) = also {
        registerOutput(key ?: property.name) { it.getValue(thisRef, property) }
    }

    protected operator fun <T> ComputedOutput<T>.provideDelegate(
        thisRef: LoggedMechanism,
        property: KProperty<*>,
    ): PeriodicDelegate<T> =
        periodic(calculation).also {
            registerOutput(key ?: property.name) {
                it.getValue(thisRef, property)
            }
        }

    /**
     * A Boolean lambda output becomes a [Trigger], so it can be bound to
     * commands and waited on. It is evaluated on every check (not cached).
     *
     * ```kotlin
     * val atSetpoint by output { motor.inputs.position.isNear(setpoint, TOLERANCE) }
     * ```
     */
    @JvmName("provideTriggerDelegate")
    protected operator fun ComputedOutput<Boolean>.provideDelegate(
        thisRef: LoggedMechanism,
        property: KProperty<*>,
    ): ReadOnlyProperty<LoggedMechanism, Trigger> {
        val trigger = Trigger(calculation)
        registerOutput(key ?: property.name) { trigger }
        return ReadOnlyProperty { _, _ -> trigger }
    }

    /**
     * Logs a control delegate (`by motor.control(...)`) under the property's
     * name: the last value assigned, i.e. the setpoint.
     */
    protected operator fun <R : ControlRequest, T> ControlDelegate<R, T>
        .provideDelegate(
        thisRef: LoggedMechanism,
        property: KProperty<*>,
    ) = also {
        registerOutput(property.name) { it.getValue(thisRef, property) }
    }

    /**
     * Creates a motor that follows [leader], on the leader's CAN bus and with
     * its configuration, gear ratio and log settings. The follower is
     * registered, so its inputs are logged.
     *
     * In simulation each motor is simulated separately, so a follower does not
     * move with its leader.
     *
     * @param alignment [MotorAlignmentValue.Opposed] if the follower spins
     *   opposite to the leader.
     * @return The follower, in case the mechanism needs its inputs.
     */
    protected fun addFollower(
        leader: Motor,
        followerId: Int,
        alignment: MotorAlignmentValue = MotorAlignmentValue.Aligned,
    ): Motor =
        Motor(
                port = followerId,
                type = leader.type,
                canbus = leader.canbus,
                subsystem = leader.subsystem,
                config = leader.config,
                simGains = leader.simGains,
                momentOfInertia = leader.momentOfInertia,
                gearRatio = leader.gearRatio,
                linearSystemWheelDiameter = leader.linearSystemWheelDiameter,
                logConfig = leader.logConfig,
            )
            .apply { setControl(Follower(leader.port, alignment)) }
            .register()

    protected fun registerOutput(key: String, value: () -> Any?) {
        _outputs["$logPath/$key"] = value
    }

    protected fun <T : InputSource> T.register() = apply {
        inputSources += this
    }

    /**
     * Names the command `Subsystems/<mechanism>/<name>`.
     *
     * Not called `named`: the builder's own `named` member would always be
     * chosen over an extension with the same name.
     */
    protected fun UnnamedCommand.withMechanismName(name: String): Command =
        named("$logPath/$name")

    /** Names the commands `Subsystems/<mechanism>/<name>`. */
    protected fun <T> SupplierCommand<T>.withMechanismName(
        name: String
    ): SupplierCommand<T> = named("$logPath/$name")
}
