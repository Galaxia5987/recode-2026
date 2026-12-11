# 7. State machine

**Goal:** drive several mechanisms from a state machine that never gets stuck.

Read the [State Machine DSL guide](../src/main/kotlin/frc/robot/lib/state_machine/README.md).

## The machine

Build `GamePieceState` with `buildStateMachine` for your Kicker and Wrist:

| State | What runs | Leaves when |
|---|---|---|
| `IDLE` (initial) | wrist stowed, kicker stopped | intake button pressed → `INTAKING` |
| `INTAKING` | wrist to `INTAKE`, kicker reversing | has piece → `HOLDING`; button released → `IDLE` |
| `HOLDING` | wrist stowed, kicker stopped | score button pressed → `SCORING` |
| `SCORING` | `score()` from assignment 6 | it completes → `IDLE` |

"Has piece" has no sensor in simulation. Fake it with a
`LoggedNetworkBoolean` (or a button) so you can flip it by hand.

## Tasks

1. Write every condition as a `NamedTrigger` (`{ ... } named "has piece"`).
2. Add an `onExit` to `INTAKING` that stops the kicker.
3. Add one transition from **every** state back to `IDLE` on a "reset" button.
4. Run it in simulation and watch `States/<name>/state` and
   `States/<name>/lastTransition` in AdvantageScope.
5. Add tests that walk through `IDLE → INTAKING → HOLDING → SCORING → IDLE`.

## Done when

- Every transition shows a readable reason in `lastTransition`.
- A mentor can't find a way to get the machine stuck.

## Questions

- What happens if the "has piece" signal flickers? How would `debounce` help?
- Where is the right place to stop a motor that a state started: in the next
  state, or in `onExit`? Why?
- Draw the machine as a diagram. Does it match what the code does?
