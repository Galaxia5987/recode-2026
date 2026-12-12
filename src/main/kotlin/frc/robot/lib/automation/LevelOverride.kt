package frc.robot.lib.automation

/**
 * Uses [level] while [isActive] holds, whether or not it or any other level is
 * available: `LevelOverride(Manual) { driver.manualButton }`.
 */
class LevelOverride<L : AutomationLevel>(
    val level: L,
    val isActive: () -> Boolean,
)
