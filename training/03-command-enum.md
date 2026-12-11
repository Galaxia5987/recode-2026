# 3. States from an enum

**Goal:** replace hand-written commands with generated ones.

Read the [CommandEnum guide](../annotation/src/main/kotlin/org/team5987/annotation/command_enum/README.md)
and look at `FunnelConstants.kt` and `SpindexerConstants.kt`.

## Tasks

1. Add a `@CommandEnum enum class KickerState(val voltage: Voltage)` with
   `KICK`, `REVERSE` and `STOP`.
2. Build once. Find the generated `KickerStateCommandFactory` interface under
   `build/generated/ksp/` and read it.
3. Make `Kicker` implement it and override `setTarget`. Delete your old
   `kick()` / `reverse()` / `stop()` functions; the generated ones replace them.
4. Your bindings from assignment 2 should still compile unchanged. If they
   don't, find out why.
5. Add a `Priority` to each state so that `STOP` wins over everything else.

## Done when

- `Kicker` has no hand-written command functions, only `setTarget`.
- In simulation, pressing a button while another command runs does what the
  priorities say. Explain to a mentor what happened.

## Questions

- What is the generated command called for an enum value named `SLOW_KICK`?
- When would you **not** use a `@CommandEnum`? (Hint: compare with `Hood`.)
