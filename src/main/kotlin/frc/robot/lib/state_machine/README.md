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
- `States/<name>/lastTransition`: the last transition taken and why, for
  example `IDLE -> SPIN_UP (shoot pressed)`.

The reason comes from the transition's condition when it is a `NamedTrigger`
(in `frc.robot.lib.commands`). Other conditions show as `unnamed condition`,
`.onComplete` transitions as `onComplete` and `forceTransition` as `forced`.

```kotlin
val hasPiece = NamedTrigger("has piece") { intake.hasPiece }
val jammed = intake.jammedTrigger named "jammed"

IDLE on (hasPiece and jammed.negate()) switchTo HOLD // "(has piece && !jammed)"
IDLE on ({ shooting } named "shoot pressed") switchTo SPIN_UP
```

`and`, `or`, `negate`, `debounce`, `risingEdge`, `fallingEdge` and `multiPress`
on a `NamedTrigger` return a `NamedTrigger` whose name is built from the
original. `StateMachineCompanion.trigger(state)` returns one named like
`ShooterState == SHOOT`.
