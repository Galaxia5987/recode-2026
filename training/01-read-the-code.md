# 1. Read the code

**Goal:** understand how existing mechanisms are built before writing one.

Read [Writing a Mechanism](../src/main/kotlin/frc/robot/lib/logged_output/README.md)
and the [CommandV3 guide](../src/main/kotlin/frc/robot/lib/commands/commandv3.md)
first. Then read these files and answer the questions in
`training/<yourname>/01-answers.md` on your branch.

## Funnel (`subsystems/intake/funnel/`)

1. Which CAN ID is the Funnel motor on, and what is its current limit?
2. `Funnel` never defines a function called `intake()`. Where does
   `Funnel.intake()` come from?
3. What does `.register()` do? What happens if you forget it?
4. What does assigning `voltage = value.voltage` actually send to the motor?

## Roller (`subsystems/intake/roller/`)

5. The Roller has two motors. How does the second one get its commands, and
   why is it `Opposed`?
6. `setVoltage` returns an `UnnamedCommand`. Why can't it be bound to a button
   directly?

## Hood (`subsystems/hood/`)

7. What is the difference between `Hood.setPosition(30.deg)` and
   `Hood.setPosition { someAngle }`?
8. `atSetpoint` is declared with `by output { ... }`. What type is it, and
   what can you do with it besides reading it?
9. What does `setpointError` log, and under which key?

## Extender (`subsystems/intake/extender/`)

10. How does `close()` know the extender has closed, with no sensor?
11. What does `simConstraints` do, and why is it only used in simulation?
12. `pump()` uses `+open()` and `+close()`. What does the `+` mean?
    What would change if it were `open().fork()` instead?

## Done when

A mentor has read your answers and you have talked through any you got wrong.
