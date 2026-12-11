# 6. Composing commands

**Goal:** combine mechanism commands into routines.

Re-read "Composing Commands" in the [CommandV3 guide](../src/main/kotlin/frc/robot/lib/commands/commandv3.md)
and look at `Extender.pump()`.

## Tasks

In `frc/robot/training/<yourname>/Routines.kt`, using your Kicker and Wrist:

1. `score()`: move the wrist to `SCORE`, **then** kick for 0.5 s, **then**
   stop the kicker and stow the wrist. Use `+` to sequence.
2. `prepareAndScore()`: move the wrist to `SCORE` **while** spinning the kicker
   in reverse (to hold the piece), then kick. Use `+[a, b]` for the parallel part.
3. `intakeWhileHeld()`: wrist to `INTAKE` and kicker reversing for as long as
   a button is held. When it is released (the command is canceled), stop the
   kicker and stow the wrist. Use `whenCanceled`.
4. `pumpKicker()`: kicks and reverses forever, 0.2 s each, at the lowest
   priority. Fork it from a routine and check what happens when `score()`
   starts.
5. Bind each to a button and test it in simulation.
6. Add at least one test for `score()` to your test class: check that the
   kicker's voltage is zero and the wrist is stowed when it finishes.

## Done when

- Each routine does what it says in simulation and its name shows in the log.
- The `score()` test passes.

## Questions

- What is the difference between `+cmd` and `cmd.fork()` inside a command?
- What happens to a forked command when the command that forked it ends?
- Why does a waiting loop need `yield()`? What happens to the robot if you
  forget it?
