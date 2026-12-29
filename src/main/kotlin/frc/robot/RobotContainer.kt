package frc.robot

import frc.robot.autonomous.Autos
import frc.robot.lib.AutoChooser
import frc.robot.lib.BasicAlerts
import frc.robot.lib.DriverInput
import frc.robot.lib.MechanismRegistry
import frc.robot.lib.Mode
import frc.robot.lib.autonomous.autoRoutines
import frc.robot.lib.commands.emptyCommand
import frc.robot.lib.commands.initializeAllMechanisms
import frc.robot.lib.extensions.enableAutoLogOutputFor
import frc.robot.lib.sysid.SysIdable
import frc.robot.lib.sysid.sysId
import frc.robot.subsystems.drive.DriveCommands
import frc.robot.subsystems.elevator.Elevator
import frc.robot.subsystems.gripper.Gripper
import frc.robot.subsystems.objectDetection.driveToObject
import org.ironmaple.simulation.SimulatedArena
import org.wpilib.command3.Command
import org.wpilib.command3.button.CommandDualSenseController
import org.wpilib.tunable.Tunables

object RobotContainer {

    private val driverController = CommandDualSenseController(0)
    private val autoChooser: AutoChooser

    init {
        drive // Ensure Drive is initialized
        autoChooser = AutoChooser()

        registerAutoCommands()
        configureButtonBindings()
        configureDefaultCommands()

        if (CURRENT_MODE == Mode.SIM) {
            SimulatedArena.getInstance()
                .addDriveTrainSimulation(driveSimulation)
            SimulatedArena.getInstance().resetFieldForAuto()
        }
        enableAutoLogOutputFor(this)
        initializeAllMechanisms()
        BasicAlerts
    }

    private fun configureDefaultCommands() {
        DriverInput.bind(
            { -driverController.leftY },
            { -driverController.leftX },
            { -driverController.rightX },
        )
        drive.defaultCommand =
            DriveCommands.joystickDrive(DriverInput::fieldVelocities)
    }

    private fun configureButtonBindings() {
        driverController.create().onTrue(DriveCommands.resetGyro())
        driverController.R1().whileTrue(driveToObject())
        driverController.cross().whileTrue(Elevator.close())
        driverController.circle().whileTrue(Elevator.mid())
        driverController.triangle().whileTrue(Elevator.high())
        driverController.square().whileTrue(Elevator.top())
        driverController.dpadUp().whileTrue(Gripper.intake())
        driverController.dpadDown().whileTrue(Gripper.outtake())
    }

    fun getAutonomousCommand(): Command = autoChooser.selectedCommand()

    private fun registerAutoCommands() {
        autoChooser.addCmd("Empty", ::emptyCommand)

        Autos // Registers the routines declared in it
        autoRoutines.forEach { routine ->
            autoChooser.addCmd(routine.name()) { routine }
        }

        // SysIds
        autoChooser.addCmd(
            "Drive Wheel Radius Characterization",
            DriveCommands::wheelRadiusCharacterization,
        )
        autoChooser.addCmd(
            "Drive Simple FF Characterization",
            DriveCommands::feedforwardCharacterization,
        )

        autoChooser.addCmd(
            "swerveFFCharacterization",
            DriveCommands::feedforwardCharacterization,
        )

        // Register all mechanisms that implement SysIdable
        MechanismRegistry.allMechanisms.forEach { mechanismClass ->
            val mechanism = mechanismClass.objectInstance
            if (mechanism is SysIdable) {
                autoChooser.addCmd(
                    "${mechanism.name} SysId",
                    mechanism::sysId,
                )
            }
        }

        Tunables.publish("Chooser", autoChooser)
    }
}
