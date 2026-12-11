# 2. Your first mechanism: Kicker

**Goal:** write an open-loop mechanism from scratch and drive it from a controller.

A *Kicker* is a single roller that pushes a game piece into the shooter.

## Tasks

In `frc/robot/training/<yourname>/kicker/`:

1. `KickerConstants.kt`:
   - `PORT = 50`
   - `KICK_VOLTAGE = 8.volts`
   - A `TalonFXConfiguration` with **current limits** (use
     `createCurrentLimits`), brake mode, and an inversion.
2. `Kicker.kt`: an `object Kicker : LoggedMechanism()` with
   - one registered `Motor`,
   - `private var voltage by motor.control(VoltageOut(0.0))`,
   - three commands: `kick()`, `reverse()` and `stop()`, each named with
     `.withMechanismName(...)`.
3. On your branch only, bind them in `RobotContainer.configureButtonBindings()`:
   cross runs `kick()`, circle runs `reverse()`, and letting go runs `stop()`.
4. Run the simulation, press the buttons, and watch
   `Subsystems/Kicker/voltage` in AdvantageScope.

## Done when

- The voltage in AdvantageScope matches the button you press.
- Each command shows up under `Subsystems/Kicker/` with its name.
- CI is green on your draft PR.

## Stretch

- Make `kick()` keep running until the button is released and set the voltage
  back to zero when it ends, without a separate `stop()` binding.
  (Look at `whenCanceled` in `Extender.pump()`.)

## Hints

- Copy the shape of `Roller.kt`, not its contents.
- `Trigger.onTrue`, `whileTrue` and `onFalse` take commands.
