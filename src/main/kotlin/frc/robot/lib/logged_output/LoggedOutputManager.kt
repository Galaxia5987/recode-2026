package frc.robot.lib.logged_output

import frc.robot.lib.extensions.log
import frc.robot.lib.extensions.toPrimitiveTypeJava
import frc.robot.lib.ifNotNull
import frc.robot.lib.logged_output.generated.registerAllLoggedOutputs
import frc.robot.logLevel
import java.util.function.*
import kotlin.reflect.KFunction0
import kotlin.reflect.KProperty0
import kotlin.reflect.jvm.javaGetter
import kotlin.reflect.jvm.javaMethod
import org.littletonrobotics.junction.Logger.recordOutput
import org.littletonrobotics.junction.Logger.recordOutputMeasure
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d
import org.team5987.annotation.LogLevel
import org.wpilib.command3.Scheduler
import org.wpilib.driverstation.DriverStationErrors
import org.wpilib.driverstation.RobotState
import org.wpilib.math.controller.ProfiledPIDController
import org.wpilib.system.RobotController
import org.wpilib.units.Measure
import org.wpilib.units.Units.Microsecond
import org.wpilib.units.Units.Millisecond
import org.wpilib.util.Color
import org.wpilib.util.WPISerializable
import org.wpilib.util.struct.StructSerializable

object LoggedOutputManager {
    private val callbacks = mutableListOf<Runnable>()

    private val currentLogLevel =
        if (RobotState.isFMSAttached()) LogLevel.COMP else logLevel

    init {
        registerAllLoggedOutputs()
        Scheduler.getDefault().addPeriodic {
            val startTime = RobotController.getTime()
            periodic()
            val totalTime =
                Millisecond.convertFrom(
                    (RobotController.getTime() - startTime).toDouble(),
                    Microsecond,
                )
            recordOutput("LoggedOutput/loopTime", totalTime)
        }
    }

    fun periodic() = callbacks.forEach { it.run() }

    private fun makeKey(
        key: String,
        path: String = "",
        name: String,
        declaringClass: String?,
    ): String {
        return if (path.isBlank())
            key.ifBlank { "${declaringClass ?: "<unknown>"}/$name" }
        else "$path/${key.ifBlank { name }}"
    }

    fun <T> registerField(
        key: String,
        level: LogLevel,
        property: KProperty0<T>,
        path: String = "",
    ) {
        val declaringClass = property.javaGetter?.declaringClass?.simpleName
        val actualKey = makeKey(key, path, property.name, declaringClass)
        if (currentLogLevel.level <= level.level)
            register(actualKey, level, property::get)
    }

    fun <T> registerMethod(
        key: String,
        level: LogLevel,
        function: KFunction0<T>,
        path: String = "",
    ) {
        val declaringClass =
            function.javaMethod?.declaringClass?.simpleName ?: "<top-level>"
        val actualKey = makeKey(key, path, function.name, declaringClass)
        // `function::invoke` calls the function directly; `function::call`
        // would go through reflection on every loop.
        register(actualKey, level, function::invoke)
    }

    // Taken from advantageKit's `AutoLogOutputManager`,
    // https://github.com/rakrakon/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/AutoLogOutputManager.java
    private fun addRunnable(action: () -> Unit) {
        callbacks.add(Runnable(action))
    }

    private fun addRunnable(key: String, action: () -> Unit) {
        if (currentLogLevel == LogLevel.DEBUG)
            recordOutput("LoggedOutputManager/Callbacks/$action", key)

        callbacks.add(Runnable(action))
    }

    @Suppress("UNCHECKED_CAST")
    private fun register(key: String, level: LogLevel, supplier: Supplier<*>) {
        if (currentLogLevel.level > level.level) return
        fun value() = supplier.get()
        val type = value()::class.java.toPrimitiveTypeJava()!!
        if (!type.isArray) {
            // Single types
            when {
                type == Boolean::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Boolean) }
                    }
                type == Int::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Int) }
                    }
                type == Long::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Long) }
                    }
                type == Float::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Float) }
                    }
                type == Double::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Double) }
                    }
                type == String::class.java ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as String?) }
                    }
                type == LoggedMechanism2d::class.java ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as LoggedMechanism2d)
                        }
                    }
                type == Color::class.java ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, (it as Color).toHexString())
                        }
                    }
                type.isEnum -> {
                    val constants =
                        type.declaredFields.filter {
                            !java.lang.reflect.Modifier.isStatic(
                                it.modifiers
                            ) && !it.isSynthetic
                        }
                    constants.forEach { it.trySetAccessible() }
                    // Built once, not on every loop.
                    val subKeys = constants.map { "$key/${it.name}" }
                    addRunnable(key) {
                        value().ifNotNull {
                            val enum = (it as Enum<*>)
                            recordOutput(key, enum.name)
                            constants.forEachIndexed { index, constant ->
                                try {
                                    val value = constant.get(it)
                                    val subKey = subKeys[index]
                                    when (value) {
                                        is Number ->
                                            recordOutput(
                                                subKey,
                                                value.toDouble(),
                                            )
                                        is Measure<*> ->
                                            recordOutputMeasure(subKey, value)
                                        else ->
                                            recordOutput(
                                                subKey,
                                                value.toString(),
                                            )
                                    }
                                } catch (_: Exception) {}
                            }
                        }
                    }
                }
                type.isRecord ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as Record) }
                    }
                type == ProfiledPIDController::class.java -> {
                    addRunnable(key) {
                        value().ifNotNull {
                            (it as ProfiledPIDController).log(key)
                        }
                    }
                }
                BooleanSupplier::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as BooleanSupplier?)
                        }
                    }
                IntSupplier::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as IntSupplier?)
                        }
                    }
                LongSupplier::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as LongSupplier?)
                        }
                    }
                DoubleSupplier::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as DoubleSupplier?)
                        }
                    }
                Measure::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutputMeasure(key, it as Measure<*>)
                        }
                    }
                String::class.java.isAssignableFrom(type) ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as String) }
                    }
                else -> {
                    var reported = false
                    addRunnable(key) {
                        value().ifNotNull {
                            try {
                                recordOutput(key, it as WPISerializable)
                            } catch (e: ClassCastException) {
                                if (!reported) {
                                    reported = true
                                    reportUnsupported("type", type, key)
                                }
                            }
                        }
                    }
                }
            }
        } else if (!type.componentType.isArray) {
            // Array types
            val componentType = type.componentType
            when {
                componentType == Byte::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as ByteArray) }
                    }
                componentType == Boolean::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as BooleanArray)
                        }
                    }
                componentType == Int::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as IntArray) }
                    }
                componentType == Long::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull { recordOutput(key, it as LongArray) }
                    }
                componentType == Float::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as FloatArray)
                        }
                    }
                componentType == Double::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as DoubleArray)
                        }
                    }
                componentType == String::class.java ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<String>)
                        }
                    }
                componentType.isEnum ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(
                                key,
                                (it as Array<*>)
                                    .map { e -> (e as Enum<*>).name }
                                    .toTypedArray(),
                            )
                        }
                    }
                componentType.isRecord ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, *it as Array<Record>)
                        }
                    }
                else -> {
                    var reported = false
                    addRunnable(key) {
                        value().ifNotNull {
                            try {
                                recordOutput(
                                    key,
                                    *it as Array<StructSerializable?>,
                                )
                            } catch (e: ClassCastException) {
                                if (!reported) {
                                    reported = true
                                    reportUnsupported(
                                        "array type",
                                        componentType,
                                        key,
                                    )
                                }
                            }
                        }
                    }
                }
            }
        } else {
            // 2D array types
            val componentType = type.componentType.componentType
            when {
                componentType == Byte::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<ByteArray>)
                        }
                    }
                componentType == Boolean::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<BooleanArray>)
                        }
                    }
                componentType == Int::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<IntArray>)
                        }
                    }
                componentType == Long::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<LongArray>)
                        }
                    }
                componentType == Float::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<FloatArray>)
                        }
                    }
                componentType == Double::class.javaPrimitiveType ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<DoubleArray>)
                        }
                    }
                componentType == String::class.java ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<Array<String>>)
                        }
                    }
                componentType.isEnum ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(
                                key,
                                (it as Array<*>)
                                    .map { row ->
                                        (row as Array<*>)
                                            .map { e -> (e as Enum<*>).name }
                                            .toTypedArray()
                                    }
                                    .toTypedArray(),
                            )
                        }
                    }
                componentType.isRecord ->
                    addRunnable(key) {
                        value().ifNotNull {
                            recordOutput(key, it as Array<Array<Record>>)
                        }
                    }
                else -> {
                    var reported = false
                    addRunnable(key) {
                        value().ifNotNull {
                            try {
                                recordOutput(
                                    key,
                                    it as Array<Array<StructSerializable>>,
                                )
                            } catch (e: ClassCastException) {
                                if (!reported) {
                                    reported = true
                                    reportUnsupported(
                                        "2D array type",
                                        componentType,
                                        key,
                                    )
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    private fun reportUnsupported(kind: String, type: Class<*>, key: String) =
        DriverStationErrors.reportError(
            "[LoggedOutputManager] Auto serialization is not supported for " +
                "$kind ${type.simpleName} ($key)",
            false,
        )
}
