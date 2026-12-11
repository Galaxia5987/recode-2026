# 0. Setup and first simulation

**Goal:** build the code, run the robot in simulation, and find a logged value.

## Tasks

1. Install WPILib (the 2027 beta matching `build.gradle`), Git and
   [AdvantageScope](https://docs.advantagescope.org).
2. Clone the repository and open it in IntelliJ IDEA or VS Code.
3. Run `./gradlew build`. It should finish with `BUILD SUCCESSFUL`.
   The first build downloads dependencies and takes a while.
4. Run the robot in simulation: `./gradlew simulateJava`, or the
   **Simulation** run configuration in IntelliJ.
5. Open AdvantageScope, connect to the simulator, and find:
   - `Subsystems/Funnel/` and the Funnel motor's voltage.
   - `Subsystems/Hood/atSetpoint`.
   - The robot pose on the 2D field view.
6. Enable teleop in the simulation GUI and drive with a controller or the
   keyboard.
7. Create your branch `training/<your-name>` and push it.

## Done when

- You can show a mentor the robot driving in simulation and the Hood's
  `atSetpoint` value in AdvantageScope.
- Your branch exists on GitHub.

## Questions to answer (write them in your PR description later)

- What does `./gradlew spotlessApply` do, and why does CI fail without it?
- Where does a log file go when the simulation runs?
