# Choose a mechanism

Start with the behavior you need. The links open the tested C++ sources in the template.
Each has a matching header in `examples/include/subsystems/`.

| CLI type | Starter | Check before enabling |
| --- | --- | --- |
| `roller` | [Intake](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleIntakeSubsystem.cpp) | Check polarity and verify release stops the motor. Piece detection alone does not stop it. |
| `pivot` | [Arm](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExamplePivotSubsystem.cpp) | Match gravity, length, mass and stops in `ArmMotorIOSim`. Support the arm while setting absolute zero. |
| `sensor` | [Custom IO](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleCustomSensorIO.cpp) | Test switch polarity and distinguish disconnected from not triggered. |
| `elevator` | [Lift](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleElevatorSubsystem.cpp) | Establish zero before motion. Use meters per output turn, not per motor turn. |
| `turret` | [Turret](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleTurretSubsystem.cpp) | Check both pinion signs and offsets. Keep travel shorter than one `EasyCRT` period and compare with unwrapped motor feedback. |
| `flywheel` | [Roller base](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleIntakeSubsystem.cpp) | Generate with `--type flywheel` for `FlywheelPreset` and `SpinCommand()`. Allow for coast-down. |
| `vision` | [Limelight](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleVisionSubsystem.cpp) | Give each camera its own name, telemetry root and `VisionPoseFilter`. Preserve capture age across clocks; subtract latency only once. |
| `superstructure` | [Coordinator](https://github.com/team7174/2027-TEMPLATE/blob/main/examples/cpp/subsystems/ExampleSuperstructureSubsystem.cpp) | Reserve both roller and arm. Register PathPlanner `NamedCommands` before building the chooser; use the same interlocked requests as Teleop. |

For a **WCP ThroughBore by CANcoder**, use `chargerlib::ctre::CANcoderIO`, not duty-cycle DIO.
Apply the absolute offset once. For a turret, `Robot3DPoseLogger::ComputeChain()` composes
each local transform with the previous pose. Build measured and target chains in the same order.

Use `DutyCycleAbsoluteEncoderIO` for PWM absolute feedback on DIO. For two axes,
`DoubleJointedArm` solves reach and height; `DifferentialMechanism` mixes tilt and twist.
Zero both shafts first. `ShootOnTheMove` predicts field-relative lead (require `converged`);
`LqrController` regulates velocity or position and velocity from measured plant gains.

## Generate from the template root

```powershell
python scripts/new_subsystem.py --name Lift --type elevator --vendor talonfx --id 34 --ratio 10 --wire
python scripts/new_subsystem.py --name Lift --type elevator --vendor talonfx --id 34 --ratio 10 --wire --apply
```

The first command prints a diff. Review the example ID, bus, motor turns per output turn
and button conflicts. The second writes the files, container wiring and Catch2 entries.
Without `--wire`, the script writes the subsystem and test but only prints wiring instructions.
Motor starters share Right Bumper by default; sensors and vision update without a button.

- Add `--thermal-cutoff 80` for an optional Celsius trip. Verify the limit for your motor.
- `--open-loop-ramp 0.2` limits voltage commands; `--closed-loop-ramp 0.4` limits position
  and velocity output. Each is seconds from neutral to full output (0–5, default 0 = off).
  Disable stops immediately. Select the matching preview control to compare the response.
  For a superstructure both child motors receive the ramps.
- For pivot or elevator, `--profile exponential` uses starter voltage gains in output units.
  Replace them with measured gains. Omit it for the usual trapezoid.
- Open `tools/subsystem-generator.html` offline. Choose a motor (`--motor krakenx44`, for example)
  and vary the preview load to compare tracking, gravity and supply current. [Open in ReCalc](https://www.reca.lc/)
  opens the matching online calculator. Neither estimate replaces testing on the robot.

## Copy and wire by hand

1. Copy the matching `.hpp` and `.cpp` into `src/main/include/subsystems/` and
   `src/main/cpp/subsystems/`. Rename the class, includes and telemetry root. Keep the
   originals test-only. Review every `EDIT HERE` marker.
2. In `RobotContainer.hpp`, include the header and declare the member after `batterySim`.
   Pass the shared battery to simulated loads. Own IO before the mechanism that borrows it.
3. In `ConfigureBindings()`, guard commands with `teleop`, require the subsystem and stop
   on interruption. For shared interlocks, request a `WantedState` and let the coordinator
   decide in `Periodic()`; clear requests on disable.
4. Add a Catch2 case under `src/test/cpp/` to the test target only. Simulate interruption,
   disconnect and recovery. [Trace the resulting signals](./DEBUGGING.md).