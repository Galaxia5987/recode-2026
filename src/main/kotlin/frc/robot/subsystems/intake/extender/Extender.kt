package frc.robot.subsystems.intake.extender

import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.controls.VoltageOut
import frc.robot.CURRENT_MODE
import frc.robot.lib.Mode
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.unaryPlus
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.extensions.*
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.LoggedMotorInputs
import org.wpilib.command3.Command
import org.wpilib.command3.Trigger
import org.wpilib.math.filter.LinearFilter
import org.wpilib.system.Timer
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.Voltage

object Extender : LoggedMechanism() {
    private val io =
        when (CURRENT_MODE) {
            Mode.REAL -> ExtenderIOReal()
            Mode.SIM -> ExtenderIOSim()
            Mode.REPLAY ->
                object : ExtenderIO {
                    override val inputs: LoggedMotorInputs = LoggedMotorInputs()
                }
        }
    private val voltageOut = VoltageOut(0.0)
    private val positionVoltage = PositionVoltage(0.0)

    var setpoint: Distance by output(0.meters)
        private set

    val atSetpoint: Trigger by
        output(Trigger { io.inputs.distance.isNear(setpoint, TOLERANCE) })

    var extenderState by output(ExtenderState.IDLE, key = "extender")
        private set

    fun pump(): Command =
        this {
                while (true) {
                    +open()
                    +close()
                    yield()
                }
            }
            .whenCanceled {
                setVoltage(0.volts)
            }
            .withPriority(Command.LOWEST_PRIORITY)
            .named("Subsystems/Extender/Pump")

    fun open(): Command =
        this {
                setpoint = OPEN_POSITION
                extenderState = ExtenderState.OPEN

                setPosition(OPEN_POSITION_ANGLE)

                atSetpoint.waitUntil()
            }
            .withPriority(Command.DEFAULT_PRIORITY)
            .named("Subsystems/Extender/Open")

    fun close(): Command =
        this {
                setVoltage(CLOSING_VOLTAGE)

                extenderState = ExtenderState.CLOSE
                setpoint = 0.meters

                val filter = LinearFilter.movingAverage(5)

                fun waitWhile(
                    condition: (velocity: AngularVelocity) -> Boolean
                ) {
                    val startTimestamp = Timer.getTimestamp()
                    while (
                        Timer.getTimestamp() - startTimestamp <
                            CLOSING_TIMEOUT[sec]
                    ) {
                        val currentVelocity =
                            filter.calculate(io.inputs.velocity[deg_ps]).deg_ps
                        recordOutput("filteredVelocity", currentVelocity)

                        if (!condition(currentVelocity)) break
                        yield()
                    }
                }

                waitWhile { it >= CLOSING_MIN_VELOCITY }
                waitWhile { it <= CLOSING_MIN_VELOCITY }
                +stop()
            }
            .withPriority(Command.DEFAULT_PRIORITY)
            .named("Subsystems/Extender/Close")

    fun stop(): Command =
        this {
                setVoltage(0.volts)
                extenderState = ExtenderState.IDLE
            }
            .named("Subsystems/Extender/Stop")

    private fun setPosition(position: Angle) =
        io.setControl(positionVoltage.withPosition(position))

    private fun setVoltage(voltage: Voltage) =
        io.setControl(voltageOut.withOutput(voltage))

    override fun periodic() {
        io.updateInputs()
    }
}
