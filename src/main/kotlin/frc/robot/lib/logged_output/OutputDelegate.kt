package frc.robot.lib.logged_output

import kotlin.properties.ReadWriteProperty
import kotlin.reflect.KProperty

/**
 * A stored value that is logged every loop.
 *
 * @param key Log key, relative to the mechanism's log path. Defaults to the
 *   property name.
 */
class StoredOutput<T>(private var value: T, internal val key: String? = null) :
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

/**
 * A value calculated once per loop and logged every loop.
 *
 * @param key Log key, relative to the mechanism's log path. Defaults to the
 *   property name.
 */
class ComputedOutput<T>(
    internal val key: String? = null,
    internal val calculation: () -> T,
)

fun <T> output(initial: T, key: String? = null) = StoredOutput(initial, key)

fun <T> output(key: String? = null, calculation: () -> T) =
    ComputedOutput(key, calculation)
