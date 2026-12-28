Team code layout. `MainTeleOp`, `MainAuto` and `RobotConstants` are in the teamcode folder. The rest is split by purpose:

- `autonomous/`: the autonomous OpModes (`Auto2TipTurret`, `CircuitAuto`)
- `subsystems/`: `IntakeSubsystem`, `OuttakeSubsystem`, `TurretSubsystem`, and the intake helpers (`IntakeBallCounter`, `IntakeFullDetector`)
- `outtake/`: shooter maths, RPM table and settings, outtake controller config
- `homing/`: the turret angle table and the chassis aligner
- `tuning/`: tuning OpModes and tools
- `misc/`: `SoloTeleOp`, `SoloGamepad`, `ToggleButton`, `RobotBlackboard`, `FieldDrawing` and this readme
- `pedroPathing/`: Pedro files

See the repository root `README.md` for the rest.
