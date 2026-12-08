package frc.robot.lib.logged_output

import frc.robot.lib.InputSource
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.addPeriodic
import frc.robot.lib.extensions.PeriodicDelegate
import frc.robot.lib.extensions.log
import frc.robot.lib.extensions.periodic
import kotlin.reflect.KProperty
import kotlin.reflect.KProperty0
import org.wpilib.command3.Command
import org.wpilib.command3.Mechanism

abstract class LoggedMechanism : Mechanism {
    private val logPath = "Subsystems/$name"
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

    protected fun registerOutput(key: String, value: () -> Any?) {
        _outputs["$logPath/$key"] = value
    }

    protected fun recordOutput(key: String, value: Any) {
        value.log("$logPath/$key")
    }

    protected fun recordOutput(property: KProperty0<*>, key: String? = null) {
        property.get()?.let { recordOutput(key ?: property.name, it) }
    }

    protected fun <T : InputSource> T.register() = apply {
        inputSources += this
    }

    protected fun UnnamedCommand.named(name: String): Command =
        named("$logPath/$name")
}
