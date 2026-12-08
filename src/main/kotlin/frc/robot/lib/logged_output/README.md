# Writing a Mechanism

Every mechanism is an `object` that extends `LoggedMechanism`.
Everything below is logged under `Subsystems/<Mechanism>/`.

## 1. The smallest mechanism

```kotlin
object Funnel : LoggedMechanism() {
    private val motor = Motor(port = PORT, config = CONFIG).register()

    private var voltage by motor.control(VoltageOut(0.0))

    fun intake(): Command = this { voltage = 6.volts }.withMechanismName("intake")
}
```

| Line | What it does |
|---|---|
| `.register()` | Updates and logs the motor's inputs every loop |
| `by motor.control(...)` | Assigning sends the request; the value is logged (`voltage`) |
| `.withMechanismName("intake")` | Names the command `Subsystems/Funnel/intake` |

## 2. Closed loop: setpoint + at-setpoint

```kotlin
object Hood : LoggedMechanism() {
    private val motor =
        Motor(port = PORT, config = CONFIG, gearRatio = GEAR_RATIO)
            .addAbsoluteEncoder(ENCODER_ID, encoderConfig = ENCODER_CONFIG)
            .register()

    private var setpoint: Angle by motor.control(PositionVoltage(0.deg))

    private val error: Angle by output { setpoint - motor.inputs.position }

    val atSetpoint by output { motor.inputs.position.isNear(setpoint, TOLERANCE) }

    val setPosition =
        supplierCommand<Angle> { angle ->
                setpoint = angle
                whenOneShot { atSetpoint.waitUntil() }
            }
            .withMechanismName("setPosition")
}
```

```kotlin
Hood.setPosition(30.deg)              // goes to 30° and waits
Hood.setPosition { shot.hoodAngle }   // follows the supplier continuously
Hood.atSetpoint.onTrue(rumble())      // atSetpoint is a Trigger
```

## 3. States from an enum

```kotlin
@CommandEnum
enum class FunnelState(val voltage: Voltage) { INTAKE(-6.volts), OUTTAKE(6.volts), STOP(0.volts) }

object Funnel : LoggedMechanism(), FunnelStateCommandFactory {
    private val motor = Motor(port = PORT, config = CONFIG).register()
    private var voltage by motor.control(VoltageOut(0.0))

    override fun setTarget(value: FunnelState) = this { voltage = value.voltage }
}
```

```kotlin
Funnel.intake()  // generated: one command per enum value
```

## 4. Several motors

```kotlin
object Flywheel : LoggedMechanism() {
    private val main = Motor(port = MAIN_PORT, config = CONFIG).register()

    init {
        addFollower(main, AUX_PORT_1, MotorAlignmentValue.Opposed)
        addFollower(main, AUX_PORT_2) // Aligned by default
    }
}
```

Followers copy the leader's CAN bus, config and gear ratio, and are logged.

## 5. Custom logic, sensors and simulation

```kotlin
object Extender : LoggedMechanism() {
    private val motor =
        Motor(
                port = PORT,
                type = MotorType.LINEAR,
                linearSystemWheelDiameter = DIAMETER,
                config = CONFIG,
                simConstraints = { if (it.position < 0.deg) it.position = 0.deg },
            )
            .register()

    var state by output(ExtenderState.IDLE, key = "extender")
        private set

    override fun periodic() {
        // Runs every loop after inputs are updated, before outputs are logged.
    }

    fun close(): Command =
        this {
                val velocity = filter.calculate(motor.inputs.velocity[deg_ps]).deg_ps
                recordOutput("filteredVelocity", velocity) // one-off log
            }
            .withMechanismName("close")
}
```

## Cheat sheet

| You want | Write |
|---|---|
| Update and log a motor | `Motor(...).register()` |
| Send a request by assigning | `var x by motor.control(VelocityVoltage(0.0))` |
| A logged value you set | `var x by output(0.rps)` |
| A logged value computed once per loop | `val x by output { ... }` |
| A logged `Trigger` | `val x by output { boolean }` |
| A different log key | `output(0.rps, key = "Target speed")` |
| Log once, from anywhere in the mechanism | `recordOutput("key", value)` |
| A follower motor | `addFollower(leader, id, alignment)` |
| Per-loop logic | `override fun periodic()` |
| A command name | `.withMechanismName("name")` |

## Things to know

- Forgetting `.register()` compiles but the motor's inputs never update.
- `output { }` values are cached for the loop; `Boolean` outputs (triggers) are not.
- Don't call `motor.updateInputs()` yourself on a registered motor.
