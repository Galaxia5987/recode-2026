package frc.robot.lib.universal_motor

/**
 * The kind of mechanism a [Motor] drives. It decides which position input is
 * logged: an angle for [ROTATIONAL] mechanisms, a distance for [LINEAR] ones.
 */
enum class MotorType {
    /** Turrets, hoods, arms, rollers, flywheels: logs `Position` (an angle). */
    ROTATIONAL,

    /**
     * Elevators and linear extenders: logs `Distance`. Requires a wheel/spool
     * diameter.
     */
    LINEAR,
}
