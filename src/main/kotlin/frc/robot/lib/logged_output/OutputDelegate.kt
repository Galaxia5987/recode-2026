package frc.robot.lib.logged_output

import kotlin.properties.ReadWriteProperty
import kotlin.reflect.KProperty

class StoredOutput<T>(private var value: T) :
    ReadWriteProperty<LoggedMechanism, T> {
    override fun getValue(thisRef: LoggedMechanism, property: KProperty<*>) =
        value

    override fun setValue(
        thisRef: LoggedMechanism,
        property: KProperty<*>,
        value: T,
    ) {
        this.value = value
    }
}

class ComputedOutput<T>(internal val calculation: () -> T)

fun <T> output(initial: T) = StoredOutput(initial)

fun <T> output(calculation: () -> T) = ComputedOutput(calculation)
