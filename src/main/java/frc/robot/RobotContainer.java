package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.auto.PreloadAutoCommands;
import frc.robot.commands.drive.TankTeleopCommand;
import frc.robot.constants.MechanismConstants;
import frc.robot.constants.drive.TankDriveConstants;
import frc.robot.constants.subsystems.IntakeConstants;
import frc.robot.constants.subsystems.ShooterConstants;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIO;
import frc.robot.subsystems.motor.Motor;
import frc.robot.subsystems.motor.MotorIO;
import frc.robot.subsystems.position_joint.PositionJoint;
import frc.robot.subsystems.position_joint.PositionJointIO;
import frc.robot.subsystems.tank.TankDrive;
import frc.robot.subsystems.tank.TankDriveIO;
import frc.robot.util.mechanical_advantage.LoggedTunableNumber;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** Assembles mode-specific IO and commands following the 2026 base project pattern. */
public class RobotContainer {
  private final TankDrive drive = new TankDrive(TankDriveIO.fromSparkMax(MotorType.kBrushless));
  private final Flywheel shooter =
      new Flywheel(
          FlywheelIO.fromSparkMax("Shooter", ShooterConstants.FLYWHEEL_CONFIG),
          ShooterConstants.FLYWHEEL_GAINS);
  private final PositionJoint pivot =
      new PositionJoint(
          PositionJointIO.fromSparkMax(
              "Pivot", IntakeConstants.PIVOT_CONFIG, IntakeConstants.PIVOT_MAX_VOLTS),
          IntakeConstants.PIVOT_GAINS);
  private final Motor intake =
      new Motor("Intake", MotorIO.create(MechanismConstants.INTAKE_CAN_ID, 1, false, 0.002), 6);
  private final Motor indexer =
      new Motor("Indexer", MotorIO.create(MechanismConstants.INDEXER_CAN_ID, 1, false, 0.002), 6);
  private final LoggedTunableNumber stow =
      new LoggedTunableNumber(
          "Pivot/Presets/StowRotations", MechanismConstants.PIVOT_HOME_ROTATIONS);
  private final LoggedTunableNumber deployed =
      new LoggedTunableNumber(
          "Pivot/Presets/DeployedRotations", MechanismConstants.PIVOT_DEPLOYED_ROTATIONS);
  private final LoggedTunableNumber intermediate =
      new LoggedTunableNumber(
          "Pivot/Presets/IntermediateRotations", MechanismConstants.PIVOT_INTERMEDIATE_ROTATIONS);
  private final LoggedTunableNumber agitateMaxVelo =
      new LoggedTunableNumber("Pivot/Agitate/kMaxVelo", 0.25, true);
  private final LoggedTunableNumber agitateMaxAccel =
      new LoggedTunableNumber("Pivot/Agitate/kMaxAccel", 0.5, true);
  private final LoggedTunableNumber shooterA =
      new LoggedTunableNumber("Shooter/Presets/A_Rps", ShooterConstants.FREE_SPEED_RPS * 0.5);
  private final LoggedTunableNumber shooterX =
      new LoggedTunableNumber("Shooter/Presets/X_Rps", ShooterConstants.FREE_SPEED_RPS * 0.75);
  private final LoggedTunableNumber autoSpinupSeconds =
      new LoggedTunableNumber("Auto/Shoot/SpinupSeconds", 1.5);
  private final LoggedTunableNumber autoFullSpeedRps =
      new LoggedTunableNumber("Auto/Shoot/FullSpeed_Rps", ShooterConstants.FREE_SPEED_RPS);
  private final LoggedTunableNumber autoBackupSpeedRps =
      new LoggedTunableNumber("Auto/Shoot/BackupSpeed_Rps", ShooterConstants.FREE_SPEED_RPS * 0.75);
  private final LoggedTunableNumber autoReadyTimeoutSeconds =
      new LoggedTunableNumber("Auto/Shoot/ReadyTimeoutSeconds", 5.0);
  private final LoggedTunableNumber autoFeedSeconds =
      new LoggedTunableNumber("Auto/Shoot/FeedSeconds", 1.5);
  private final LoggedTunableNumber autoIndexerVolts =
      new LoggedTunableNumber("Auto/Shoot/IndexerVolts", 6.0);
  private final LoggedTunableNumber autoIntakeVolts =
      new LoggedTunableNumber("Auto/Intake/Volts", 6.0);
  private final LoggedTunableNumber autoPivotTimeoutSeconds =
      new LoggedTunableNumber("Auto/Pivot/TimeoutSeconds", 2.0);
  private final CommandXboxController driverController =
      new CommandXboxController(TankDriveConstants.DRIVER_CONTROLLER_PORT);
  private final LoggedDashboardChooser<Command> autoChooser;

  public void periodic() {
    autoChooser.periodic();
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () ->
            pivot.configureAlternateMotionConstraints(agitateMaxVelo.get(), agitateMaxAccel.get()),
        agitateMaxVelo,
        agitateMaxAccel);
  }

  public RobotContainer() {
    pivot.configureAlternateMotionConstraints(agitateMaxVelo.get(), agitateMaxAccel.get());
    drive.setDefaultCommand(new TankTeleopCommand(drive, driverController));
    configureButtonBindings();
    registerNamedCommands();
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
  }

  private void registerNamedCommands() {
    NamedCommands.registerCommand(
        "DeployIntake",
        PreloadAutoCommands.moveIntake(
            pivot, deployed::get, autoPivotTimeoutSeconds::get, "DeployIntake"));
    NamedCommands.registerCommand(
        "RaiseIntakeToFeed",
        PreloadAutoCommands.moveIntake(
            pivot, intermediate::get, autoPivotTimeoutSeconds::get, "RaiseIntakeToFeed"));
    NamedCommands.registerCommand(
        "StowIntake",
        PreloadAutoCommands.moveIntake(
            pivot, stow::get, autoPivotTimeoutSeconds::get, "StowIntake"));
    NamedCommands.registerCommand(
        "SpinIntake", intake.voltageCommand(autoIntakeVolts::get).withName("SpinIntake"));
    NamedCommands.registerCommand(
        "StopIntake", Commands.runOnce(intake::stop, intake).withName("StopIntake"));
    NamedCommands.registerCommand(
        "SpinUpShooter", Flywheel.holdVelocity(shooter, shooterA::get).withName("SpinUpShooter"));
    NamedCommands.registerCommand(
        "StopShooter", Commands.runOnce(shooter::stop, shooter).withName("StopShooter"));
    NamedCommands.registerCommand(
        "FeedIndexer", indexer.voltageCommand(autoIndexerVolts::get).withName("FeedIndexer"));
    NamedCommands.registerCommand(
        "FeedRollers", indexer.voltageCommand(autoIndexerVolts::get).withName("FeedRollers"));
    NamedCommands.registerCommand(
        "StopIndexer", Commands.runOnce(indexer::stop, indexer).withName("StopIndexer"));
    NamedCommands.registerCommand(
        "IdleRollers",
        Commands.runOnce(
                () -> {
                  intake.stop();
                  indexer.stop();
                },
                intake,
                indexer)
            .withName("IdleRollers"));
    NamedCommands.registerCommand(
        "Agitate", PositionJoint.holdPosition(pivot, intermediate::get).withName("Agitate"));
    NamedCommands.registerCommand(
        "AutoSpinUp",
        Commands.run(() -> shooter.setVelocity(shooterA.get()), shooter)
            .withTimeout(2.0)
            .withName("AutoSpinUp"));
    NamedCommands.registerCommand("Shoot", shootCommand());
    NamedCommands.registerCommand("Shoot75Percent", shoot75PercentCommand());
    NamedCommands.registerCommand("ShootFullSpeed", shootFullSpeedCommand());
    NamedCommands.registerCommand(
        "StopAll",
        Commands.runOnce(this::stop, drive, shooter, pivot, intake, indexer).withName("StopAll"));
  }

  private Command shootCommand() {
    return PreloadAutoCommands.shootPreloads(
        shooter,
        pivot,
        indexer,
        shooterA::get,
        intermediate::get,
        deployed::get,
        autoSpinupSeconds::get,
        autoFeedSeconds::get,
        autoIndexerVolts::get,
        autoPivotTimeoutSeconds::get);
  }

  private Command shootFullSpeedCommand() {
    return PreloadAutoCommands.shootWhenReady(
        shooter,
        pivot,
        indexer,
        autoFullSpeedRps::get,
        intermediate::get,
        autoReadyTimeoutSeconds::get,
        autoFeedSeconds::get,
        autoIndexerVolts::get,
        "ShootFullSpeed");
  }

  private Command shoot75PercentCommand() {
    return PreloadAutoCommands.shootWhenReady(
        shooter,
        pivot,
        indexer,
        autoBackupSpeedRps::get,
        intermediate::get,
        autoReadyTimeoutSeconds::get,
        autoFeedSeconds::get,
        autoIndexerVolts::get,
        "Shoot75Percent");
  }

  private void configureButtonBindings() {
    Trigger teleop =
        new Trigger(
            () ->
                DriverStation.isTeleopEnabled()
                    && DriverStation.isJoystickConnected(
                        TankDriveConstants.DRIVER_CONTROLLER_PORT));

    // The intake picks up a game piece. The indexer moves it toward the shooter.
    // This code already sends power to their rollers. Leave it as it is.
    // Start at STUDENT TODO 1a below, do 1b, then come back here for step 2.
    intake.setDefaultCommand(
        intake.voltageCommand(() -> teleop.getAsBoolean() ? 6 * rollerRequest() : 0));
    indexer.setDefaultCommand(
        indexer.voltageCommand(
            () ->
                teleop.getAsBoolean()
                    ? 6 * MathUtil.clamp(rollerRequest() + indexerOnlyRequest(), -1, 1)
                    : 0));

    // STUDENT TODO 2 - Give each robot action its own Xbox button.
    // A "binding" connects a button to a command (an action the robot can do).
    // Lines starting with // are notes. Java ignores them when the robot runs.
    //
    // Start with a way to stop the spinning shooter wheel. Here is an example:
    // driverController.b().and(teleop).onTrue(shooter.stopCommand());
    //
    // Copy that line below without the two slashes. Keep the semicolon at the end.
    // b() means the B button. Try a(), x(), y(), povUp() or povDown() instead.
    // "pov" means the D-pad. Use a button you haven't used for another action.
    // Keep .and(teleop) so the control only works when the robot is enabled for
    // driver control and the controller is connected.
    // .onTrue(...) starts the action when you press the button.
    // Write your stop line here:

    // Now copy your stop line twice. Give each copy a new button and replace
    // just shooter.stopCommand() inside onTrue(...) with one of these actions.
    // Slower shot: Flywheel.holdVelocity(shooter, shooterA::get)
    // Faster shot: Flywheel.holdVelocity(shooter, shooterX::get)
    // A and X in those names are saved speed labels. You choose the actual buttons.
    // The wheel keeps spinning after release. Test your stop button at both speeds.
    // Write your two shooter lines here:

    // The pivot swings the intake arm. Use the same pattern with three new buttons.
    // Tuck the arm away: PositionJoint.holdPosition(pivot, stow::get)
    // Lower it to collect a piece: PositionJoint.holdPosition(pivot, deployed::get)
    // Move it partway: agitateCommand()
    // Record your button choices in README.md once you finish.
    // Write your three arm lines here:

  }

  private double rollerRequest() {
    // STUDENT TODO 1a - Use the two triggers to move both sets of rollers.
    // A trigger gives you a number from 0.0 (released) to 1.0 (fully squeezed).
    // Read the right trigger with driverController.getRightTriggerAxis()
    // Read the left trigger with driverController.getLeftTriggerAxis()
    //
    // Pick which trigger pulls a piece in. The other should push it back out.
    // Replace only 0.0 below with the first trigger reading minus the second.
    // Keep "return" and the semicolon. This sends the result back to the motor code.
    // Check your math: squeezing both equally should give zero and stop the rollers.
    return 0.0;
  }

  private double indexerOnlyRequest() {
    // STUDENT TODO 1b - Move a piece toward or away from the shooter with the
    // intake still. Leave both triggers released when testing these buttons.
    //
    // Buttons are pressed (true) or released (false). This turns that into a number:
    // double forward = driverController.rightBumper().getAsBoolean() ? 1 : 0;
    // The part after ? means "use 1 if pressed, otherwise use 0".
    //
    // Copy the example below without //. Copy it again and change forward to reverse.
    // Pick a different button for the second line, such as leftBumper().
    // Then replace 0.0 with forward - reverse. What happens if you press both?
    return 0.0;
  }

  private Command agitateCommand() {
    return PositionJoint.holdPosition(
            pivot, intermediate::get, agitateMaxVelo::get, agitateMaxAccel::get)
        .withName("Pivot to Agitate");
  }

  public void stop() {
    drive.stop();
    shooter.stop();
    pivot.stop();
    intake.stop();
    indexer.stop();
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
