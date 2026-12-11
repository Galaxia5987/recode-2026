# New Member Training

Eight assignments that take a new programmer from "never opened the repo" to
"can write, test and review a mechanism on their own". Each one builds on the
last, so do them in order.

| # | Assignment | You learn | Time |
|---|---|---|---|
| 0 | [Setup and first simulation](00-setup.md) | Gradle, simulation, AdvantageScope | 1 meeting |
| 1 | [Read the code](01-read-the-code.md) | How a mechanism is put together | 1 meeting |
| 2 | [Your first mechanism](02-first-mechanism.md) | `LoggedMechanism`, `Motor`, open-loop commands | 1-2 meetings |
| 3 | [States from an enum](03-command-enum.md) | `@CommandEnum`, generated commands, priorities | 1 meeting |
| 4 | [Closed-loop position](04-closed-loop.md) | `PositionVoltage`, `setpoint` / `atSetpoint`, limits | 2 meetings |
| 5 | [Simulation tests](05-unit-tests.md) | `SubsystemSimRuntime`, writing tests | 1-2 meetings |
| 6 | [Composing commands](06-composition.md) | Sequencing, parallel, `fork`, cleanup | 1-2 meetings |
| 7 | [State machine](07-state-machine.md) | `buildStateMachine`, `NamedTrigger`, logging | 2 meetings |
| 8 | [Capstone](08-capstone.md) | A real change, reviewed like any other PR | 2-3 meetings |

## How to work

1. Make your own branch from `main`: `training/<your-name>`.
2. Put all practice code under `src/main/kotlin/frc/robot/training/<yourname>/`
   and tests under `src/test/kotlin/frc/robot/training/<yourname>/`.
3. Use CAN IDs **50-59** for practice motors. They are not used on the robot.
4. When an assignment is done, run `./gradlew spotlessApply build test`, push,
   and open a **draft** pull request into `main` titled
   `Training <n>: <your name>`. CI runs the build, tests and formatting.
5. Ask a mentor to review it. Fix what they ask, then move on.

> **Never merge a training PR.** Every `Mechanism` in `src/main` is found and
> started automatically (`initializeAllMechanisms()`), so practice mechanisms
> would run on the real robot. Close the PR once it is approved.
> The only exception is assignment 8, which is a real change.

## Reading list

Keep these open; most answers are in them.

- [Writing a Mechanism](../src/main/kotlin/frc/robot/lib/logged_output/README.md)
- [CommandV3 Explanation](../src/main/kotlin/frc/robot/lib/commands/commandv3.md)
- [UniversalMotor Explanation](../src/main/kotlin/frc/robot/lib/universal_motor/UsageExample.md)
- [CommandEnum Explanation](../annotation/src/main/kotlin/org/team5987/annotation/command_enum/README.md)
- [Unit Testing Explanation](../src/main/kotlin/frc/robot/lib/unit_test/ExtenderTesting.md)
- [State Machine DSL](../src/main/kotlin/frc/robot/lib/state_machine/README.md)
- [SysId Extensions](../src/main/kotlin/frc/robot/lib/sysid/README.md)
- [Code review rules](../.github/copilot-instructions.md): the same rules a
  mentor checks your PR against.

## For mentors: review checklist

Check every training PR against these before approving:

- [ ] Builds, tests pass, `spotlessCheck` passes (CI is green).
- [ ] Every command is named (`.withMechanismName(...)` inside a mechanism).
- [ ] Target and completion are called `setpoint` and `atSetpoint`, nothing else.
- [ ] Every motor config has current limits; mechanisms with hard stops have soft limits.
- [ ] Every loop inside a command yields (`yield()`, `waitUntil`, `Trigger.waitUntil()`).
- [ ] Setpoints, errors and state are logged with `output`.
- [ ] Comments explain *why*, not *what*.
- [ ] The member can explain every line when asked. Ask them about one.
