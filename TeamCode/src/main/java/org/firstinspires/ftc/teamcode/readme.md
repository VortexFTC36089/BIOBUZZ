Team code layout. The TeleOps and shared helpers (`RobotConstants`, `RobotBlackboard`, `FieldDrawing`, ...) are in this folder. The rest is split by purpose:

- `autonomous/`: the autonomous OpModes (`MainAuto`, `Auto2TipTurret`, `CircuitAuto`)
- `subsystems/`: `IntakeSubsystem`, `OuttakeSubsystem`, `TurretSubsystem`
- `shooter/`: shooter maths, RPM table and settings, outtake controller config
- `turret/`: the turret angle table and the chassis aligner
- `tuning/`: tuning OpModes and tools
- `pedroPathing/`: Pedro files

See the repository root `README.md` for the rest.
