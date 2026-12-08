# Motor Subsystem Examples

This document shows how to create subsystems using the `Motor` class.

A `Motor` has a `type` (`MotorType.ROTATIONAL` by default, or
`MotorType.LINEAR`). Rotational motors log their position as an angle
(`Position`); linear motors log it as a distance (`Distance`) and must be given
a `linearSystemWheelDiameter`.

Requests can be sent with `motor.setControl(request)`, or through a property
backed by a request with `motor.control(request)`. Assigning the property fills
in the request and sends it; reading it returns the last assigned value. The
subsystem still builds the request, so it chooses the type, slot, FOC and
feedforward.

---

## Hood Example (closed-loop, rotational)

```kotlin
object Hood : LoggedMechanism() {
    private val motor =
        Motor(
                port = PORT,
                config = CONFIG,
                gearRatio = GEAR_RATIO,
                simGains = SIM_GAINS,
            )
            .register() // refreshes and logs motor.inputs every loop

    // Sends the PositionVoltage request when assigned, logged as "setpoint".
    private var setpoint: Angle by motor.control(PositionVoltage(0.deg))

    // A Boolean output is a Trigger, logged as "atSetpoint".
    val atSetpoint by output {
        motor.inputs.position.isNear(setpoint, TOLERANCE)
    }

    val setPosition =
        supplierCommand<Angle> { angle ->
                setpoint = angle
                whenOneShot { atSetpoint.waitUntil() }
            }
            .withMechanismName("setPosition")
}
```

## Extender Example (linear)

```kotlin
private val motor =
    Motor(
        port = PORT,
        type = MotorType.LINEAR,
        config = CONFIG,
        gearRatio = GEAR_RATIO,
        linearSystemWheelDiameter = DIAMETER,
    )

val atSetpoint = Trigger { motor.inputs.distance.isNear(setpoint, TOLERANCE) }
```

## Roller Example (open-loop)

```kotlin
object Roller : Mechanism {
    private val motor = Motor(port = PORT, config = CONFIG)

    private var voltage: Voltage by motor.control(VoltageOut(0.0))

    fun intake(): Command = this { voltage = INTAKE_VOLTAGE }.named("Roller/intake")

    fun stop(): Command = this { voltage = 0.volts }.named("Roller/stop")
}
```

For request types without a dedicated `control` overload, pass the value type
and how to fill in the request:

```kotlin
private var output: Double by
    motor.control(DutyCycleOut(0.0).withEnableFOC(true), 0.0) { withOutput(it) }
```
