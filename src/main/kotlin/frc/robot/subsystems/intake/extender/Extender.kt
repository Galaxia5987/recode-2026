package frc.robot.subsystems.intake.extender

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.controls.VoltageOut
import frc.robot.lib.commands.invoke
import frc.robot.lib.commands.unaryPlus
import frc.robot.lib.commands.waitUntil
import frc.robot.lib.createDisableTriggerForCoast
import frc.robot.lib.extensions.*
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.MotorLogConfig
import frc.robot.lib.universal_motor.MotorType
import frc.robot.lib.universal_motor.control
import org.wpilib.command3.Command
import org.wpilib.hardware.bus.CANPort
import org.wpilib.math.filter.LinearFilter
import org.wpilib.system.Timer
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Distance
import org.wpilib.units.measure.Voltage

object Extender : LoggedMechanism() {
    private val motor =
        Motor(
                port = PORT,
                type = MotorType.LINEAR,
                canbus = CANBus(CANPort.CAN_S0),
                config = CONFIG,
                simGains = SIM_GAINS,
                gearRatio = GEAR_RATIO,
                linearSystemWheelDiameter = DIAMETER,
                logConfig =
                    MotorLogConfig(
                        current = false,
                        velocity = true,
                        absoluteEncoder = false,
                        controlRequest = true,
                    ),
                // The extender can't close past zero.
                simConstraints = { inputs ->
                    if (inputs.position <= 0.deg) {
                        inputs.position = 0.deg
                        inputs.distance = 0.m
                        inputs.velocity = 0.deg_ps
                    }
                },
            )
            .register()

    init {
        createDisableTriggerForCoast(motor)
    }

    private var voltage: Voltage by motor.control(VoltageOut(0.0))
    private var position: Angle by motor.control(PositionVoltage(0.0))

    var setpoint: Distance by output(0.meters)
        private set

    val atSetpoint by output {
        motor.inputs.distance.isNear(setpoint, TOLERANCE)
    }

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
                voltage = 0.volts
            }
            .withPriority(Command.LOWEST_PRIORITY)
            .withMechanismName("Pump")

    fun open(): Command =
        this {
                setpoint = OPEN_POSITION
                extenderState = ExtenderState.OPEN

                position = OPEN_POSITION_ANGLE

                atSetpoint.waitUntil()
            }
            .withPriority(Command.DEFAULT_PRIORITY)
            .withMechanismName("Open")

    fun close(): Command =
        this {
                voltage = CLOSING_VOLTAGE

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
                            filter
                                .calculate(motor.inputs.velocity[deg_ps])
                                .deg_ps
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
            .withMechanismName("Close")

    fun stop(): Command =
        this {
                voltage = 0.volts
                extenderState = ExtenderState.IDLE
            }
            .withMechanismName("Stop")
}
