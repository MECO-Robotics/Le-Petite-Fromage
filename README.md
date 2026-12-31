# Pete — tank robot

Team 9924. Uses the rebuilt command/subsystem/IO structure and AdvantageKit logging.

Pete sets the roboRIO 2 brownout threshold to `5.0 V` at robot-program startup.

## Student exercise

Fork this repository, clone your fork, and open the folder containing `build.gradle`. The Xbox controller on USB 0 already drives and turns. Mechanism controls start unassigned. Autonomous commands are still active when selected.

Search for `STUDENT TODO` in VS Code.

1. In [RobotContainer.java](src/main/java/frc/robot/RobotContainer.java), complete `rollerRequest()` and `indexerOnlyRequest()`. Try typing `driverController.` to see the available inputs.
2. In `configureButtonBindings()`, bind shooter stop first, then add both shooter speeds and the pivot controls. Keep `.and(teleop)` on each binding. Replace each blank below with your choices.
3. In [TankDriveConstants.java](src/main/java/frc/robot/constants/drive/TankDriveConstants.java), choose a `TELEOP_DRIVE_SCALE` above 0 and at most 1. Compare two settings in simulation and leave a comment explaining your choice. This scales the voltage for driving and turning. Actual travel speed depends on the robot and load.

| Xbox control | Action |
| --- | --- |
| Left Y / right X | Drive / turn (already wired) |
| ___ / ___ | Hold to run intake and indexer forward / reverse |
| ___ / ___ | Hold to run indexer alone forward / reverse |
| ___ | Stop shooter |
| ___ / ___ | Start shooter at 50% / 75% of geared free speed |
| ___ / ___ / ___ | Pivot to stow (+90°) / deploy (−60°) / intermediate (+15°) |

Run `./gradlew test` and `./gradlew simulateJava` (Windows uses `.\gradlew.bat`). The tests pass even with blank bindings. In simulated teleop, check each row and verify what happens on release. Rollers should stop, equal opposing inputs should cancel, and presets should stay active until replaced or disabled. Confirm the stop button ends either shooter preset. At full forward, both values in `/AdvantageKit/RealOutputs/TankDrive/CommandedVolts` should equal 12 times your scale. Commit your code and completed table to your fork.

## Match logs

At startup, the robot records AdvantageKit `.wpilog` files to writable USB storage at `/U/logs`, or falls back to `/home/lvuser/logs` onboard when USB is missing or unwritable. Logs include Driver Station match information, controller inputs, and mechanism telemetry. AdvantageScope can open these files. The selected directory is published at `/AdvantageKit/RealOutputs/Logging/Directory` and recorded in log metadata as `LogDirectory`.

Storage selection happens at program startup; restart the robot program after inserting or replacing USB storage. Monitor onboard free space and download logs regularly. This does not switch destinations during a run if USB is unplugged or fills up.

## Autonomous routines

Autonomous routines are loaded from `src/main/deploy/pathplanner/autos` through PathPlanner's `AutoBuilder` chooser. The tank drivetrain follows PathPlanner paths with its integrated NEO encoders and calculated differential-drive heading. Available named commands are `DeployIntake`, `RaiseIntakeToFeed`, `StowIntake`, `SpinIntake`, `StopIntake`, `SpinUpShooter`, `AutoSpinUp`, `StopShooter`, `FeedIndexer`, `FeedRollers`, `StopIndexer`, `IdleRollers`, `Agitate`, `Shoot`, `Shoot75Percent`, `ShootFullSpeed`, and `StopAll`; enter these exact names in PathPlanner named-command blocks. Driving and turning belong in PathPlanner path blocks. **Back Up and Shoot** resets odometry, follows **Back up and Shoot**, then runs `Shoot75Percent`. **Left trench shoot** and **Right trench shoot** start at 0 degrees with the intake facing the field, follow their matching mirrored paths, then run `ShootFullSpeed`.

`SpinIntake`, `SpinUpShooter`, and `FeedIndexer` keep running until interrupted, so use them inside a PathPlanner parallel deadline/race group or follow them with their matching stop command. `DeployIntake`, `RaiseIntakeToFeed`, `StowIntake`, and `Shoot` finish on their own.

`Shoot75Percent` and `ShootFullSpeed` hold the pivot at the agitation preset and command `/TunableNumbers/Auto/Shoot/BackupSpeed_Rps` and `/TunableNumbers/Auto/Shoot/FullSpeed_Rps`, which default to 75% and 100% geared free speed. They wait for the measured flywheel speed to enter the configured shooter tolerance before feeding the indexer. If `/TunableNumbers/Auto/Shoot/ReadyTimeoutSeconds` expires first, they report an error and do not feed. Feed duration and voltage remain tunable at `/TunableNumbers/Auto/Shoot/{FeedSeconds,IndexerVolts}`.

Path following uses `/TunableNumbers/Drive/Auto/{kS,kV,kA,kP}`. The initial values are model estimates and must be checked with the robot safely raised before running on the field. PathPlanner robot mass, moment of inertia, footprint, and maximum speed are also preliminary; the known 3-inch wheel diameter, 4:1 reduction, and 9.414-inch track width are configured.

SPARK MAX wiring: drive CAN 1/2, indexer 3, pivot 5, intake 6, shooter 7. CAN 4 is unused.

Gear ratios in `MechanismConstants` use motor rotations per mechanism rotation: shooter 26:22, pivot 171:22. Drive reduction is 4:1 in `TankDriveConstants`. Separate intake/indexer reductions remain unmeasured; their telemetry uses motor rotations/RPM.

Tune P/I/D and feedforward under `/TunableNumbers/Shooter/Gains` and `/TunableNumbers/Pivot/Gains`. Both use the rebuilt project's `LoggedTunableNumber` and `ifChanged` gain-update pattern. Real closed-loop control uses SPARK MAX onboard PID/MAXMotion; gains are not the former software voltage PID gains. Shooter control/telemetry and gains use rotations/second (RPS), matching the rebuilt IO. Shooter presets remain at `/TunableNumbers/Shooter/Presets/A_Rps` for the lower preset and autonomous `Shoot`/`SpinUpShooter` commands and `/TunableNumbers/Shooter/Presets/X_Rps` for the higher preset. Pivot P starts at `10/12` in controller output units per rotation. These are preliminary settings, not hardware tuning. Pivot output is capped at 25% duty (3 V at 12 V).

The pivot motion limits `/TunableNumbers/Pivot/Gains/kMaxVelo` and `/TunableNumbers/Pivot/Gains/kMaxAccel` and gravity compensation `/TunableNumbers/Pivot/Gains/kG` are persistent NetworkTables values. Changes made in AdvantageScope survive robot-program restarts, code deployments, roboRIO reboots, and power cycles. Their code defaults are used only when no saved value exists.

The intermediate pivot preset uses separate persistent motion limits at `/TunableNumbers/Pivot/Agitate/kMaxVelo` and `/TunableNumbers/Pivot/Agitate/kMaxAccel`, defaulting to `0.25` rotations/second and `0.5` rotations/second squared. The normal profile and agitation profile are configured in separate SPARK closed-loop slots, so changing positions selects a slot without reconfiguring the motor controller during the transition. Interruption or disable returns the command to the normal pivot profile.

Pivot angle zero is horizontal. `/TunableNumbers/Pivot/Gains/kG` is the cosine gravity compensation voltage: zero contribution at +90 degrees, maximum at 0 degrees. Positive compensation commands increasing angle toward the stowed position. The pivot motor inversion is false (reversed from its previous true configuration). `kG` starts at 0 until hardware tuning. `HorizontalRotations` is no longer used. The pivot simulation does not model physical gravity.

At robot-program startup the relative encoder is seeded to home (+90 degrees). This assumes the intake is physically at home whenever the program starts; it cannot detect movement while unpowered. Disable stops outputs rather than driving home. Reference status is diagnostic only: a controller reset does not latch a motion block. If the relative encoder loses its physical angle, place the intake at home while disabled and use the optional **Pivot/Reference home (disabled)** command. Disabled/disconnected and invalid-gain protection still apply.

Pivot presets are `/TunableNumbers/Pivot/Presets/{StowRotations,IntermediateRotations,DeployedRotations}`. All positions are absolute mechanism rotations; allowed travel is 150 degrees, from -60 to +90 degrees (-1/6 to +1/4 rotations).

Rebuilt alignment: `FlywheelIO.fromSparkMax(name, hardware)` and the configured `PositionJointIO` factory select real/simulation/replay; `RobotContainer` wires hardware records from `constants/subsystems`. Presets use the base `holdVelocity`/`holdPosition` command pattern. The implementations are single-motor adaptations: tank drive, startup home seeding, conservative output caps, and additional disable/reference checks are specific to this robot. The desktop plant is an estimate, not a full copy of the rebuilt simulation.

Simulation checks: `scripts/check-sim-networktables.py` and `scripts/check-sim-mechanisms.py`, with the simulator started using `-PntCheck`.

Use WPILib 2026 and Java 17. Run `./gradlew.bat build`, `./gradlew.bat simulateJava`, or `./gradlew.bat deploy`.
