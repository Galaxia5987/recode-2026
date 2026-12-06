# State Machine Builder DSL

Usage Example:

```kotlin
enum class ShooterState {
    IDLE,
    SPIN_UP,
    SHOOT,
    COOLDOWN;

    companion object {
        val stateMachine = buildStateMachine<ShooterState>("Shooter State Machine") {
            IDLE {
                shooter.stop()
            }.initial()

            SPIN_UP(shooter.runSpinUpCommand())

            SHOOT {
                shooter.feedNote()
            }

            COOLDOWN {
                shooter.idleFlywheels()

            }

            IDLE on shootTrigger switchTo SPIN_UP

            SPIN_UP on isAtTargetSpeed switchTo SHOOT

            SHOOT.onComplete switchTo COOLDOWN

            COOLDOWN.onComplete switchTo IDLE

            allOf<ShooterState>() on { !shootTrigger.asBoolean } switchTo IDLE
        }
    }
}
```

## Enter and exit callbacks

```kotlin
SHOOT onEnter { leds.flash() }

// Runs on every transition out of SHOOT and when the whole machine is
// cancelled, so it is the right place to stop motors the state started.
SHOOT onExit { feeder.stop() }
```

`onStateChange { }` can be called more than once; every callback runs.

## Forcing a transition

`stateMachine.forceTransition(IDLE)` leaves the current state on the next loop,
running its exit callbacks and then the target's enter callbacks. It does
nothing while the machine is not scheduled.

## Logging and named transitions

Unless the machine is created with `log = false`, it records:

- `States/<name>/state`: the current state.
- `States/<name>/lastTransition`: the last transition taken and why, with the
  value of each operand at the moment it fired, for example
  `IDLE -> SHOOT (ready: (has ball (true) && false))`.

The reason comes from the transition's condition when it is a `NamedTrigger`
(in `frc.robot.lib.commands`). Other conditions show as `unnamed condition`,
`.onComplete` transitions as `onComplete` and `forceTransition` as `forced`.

Inside the state machine builder, `and`, `or` and `!` on lambdas build a
`NamedTrigger`, so you only need to name the whole condition. Operands you did
not name show their value alone, in the order you wrote them. Outside the
builder the same operators build a plain `Trigger`.

```kotlin
val hasPiece = NamedTrigger("has piece") { intake.hasPiece }
val jammed = intake.jammedTrigger named "jammed"

IDLE on (hasPiece and !jammed) switchTo HOLD // "(has piece (true) && !jammed (false))"
IDLE on ({ shooting } named "shoot pressed") switchTo SPIN_UP
HOLD on (({ hasBall } and { atSetpoint }) named "ready") switchTo SHOOT // "ready: (true && true)"
```

Write each operand as its own lambda: inside `{ a && b }` the values cannot be
seen. A plain `Trigger` on the left (`intake.hasNoteTrigger and { x }`) keeps
`Trigger.and` and builds a plain trigger; name it first to log its operands.

`and`, `or`, `negate`, `debounce`, `risingEdge`, `fallingEdge` and `multiPress`
on a `NamedTrigger` return a `NamedTrigger` that keeps the original as an
operand. `StateMachineCompanion.trigger(state)` returns one named like
`ShooterState == SHOOT`.
