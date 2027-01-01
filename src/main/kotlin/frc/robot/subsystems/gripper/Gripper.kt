package frc.robot.subsystems.gripper

import com.ctre.phoenix6.controls.VoltageOut
import frc.robot.lib.commands.UnnamedCommand
import frc.robot.lib.commands.invoke
import frc.robot.lib.extensions.volts
import frc.robot.lib.logged_output.LoggedMechanism
import frc.robot.lib.logged_output.output
import frc.robot.lib.unified_canrange.UnifiedCANRange
import frc.robot.lib.universal_motor.Motor
import frc.robot.lib.universal_motor.control
import org.wpilib.units.measure.Voltage

object Gripper : LoggedMechanism(), GripperStateCommandFactory {
    private val motor =
        Motor(port = PORT, canbus = CAN_BUS, config = CONFIG).register()

    private val canRange =
        UnifiedCANRange(
                port = CAN_RANGE_PORT,
                canbus = CAN_BUS,
                configuration = CAN_RANGE_CONFIG,
            )
            .register()

    private var voltage: Voltage by motor.control(VoltageOut(0.0))

    val hasObject by output { canRange.isInRange }

    // Only while intaking, since outtaking can also spike the current.
    private val intakeCurrentSpike by output {
        voltage > 0.volts && motor.inputs.statorCurrent > HAS_CUBE_CURRENT
    }

    private val longCurrentSpike = intakeCurrentSpike.debounce(HAS_CUBE_TIME)

    /** Whether the rollers have been stalled by a cube for long enough. */
    val hasCube by output { longCurrentSpike.asBoolean }

    override fun setTarget(value: GripperState): UnnamedCommand =
        this {
                voltage = value.voltage
                park()
            }
            .whenCanceled { voltage = 0.volts }
}
