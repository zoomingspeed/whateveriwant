# 2027-TEMPLATE — FRC Team 7174 (Charger Robotics)

Use this guide for robot changes. Paths are relative to the project root.
See `README.md` for setup, `docs/MECHANISMS.md` for starters, `docs/DEBUGGING.md`
for pit diagnostics and `docs/KICKOFF_CHECKLIST.md` for hardware and match checks.

## Project layout and starters

- Template only: `scripts/new_project.ps1` clones, sets team and tests;
  `tools/subsystem-generator.html` previews the Python CLI offline (keep snapshots in sync).
  `python scripts/make_competition_repo.py --dest ../MatchRobot` exports standalone
  ChargerLib sources without starters or generators. Never force over team work.

- Read `examples/START_HERE.md` before adding a subsystem or custom IO.
  Prefer `python scripts/new_subsystem.py`; `--wire` previews, `--wire --apply`
  writes container wiring and Catch2 entries. Review all IDs and bindings.
  Copy the `.hpp` from `examples/include/subsystems/` and matching `.cpp`
  from `examples/cpp/subsystems/`. Keep the originals intact for tests:
  - `ExampleIntakeSubsystem` — rollers; `flywheel` uses `FlywheelPreset`.
  - `ExamplePivotSubsystem` — profiled motion and limits.
  - `ExampleCustomSensorIO` — custom inputs and simulation.
  - `ExampleSuperstructureSubsystem` — coordinated requests and interlocks.
  - `ExampleVisionSubsystem` — standard `LimelightVisionIO` + `VisionPoseFilter`
    callback wiring to `CommandSwerveDrivetrain`. Preserve capture age across clocks.
    Use one filter per camera and `LimelightVisionIOSim` with field tags on desktop.
  - `ExampleElevatorSubsystem` — `ProfiledLinearMechanism` in meters; establish zero.
  - `ExampleTurretSubsystem` — EasyCRT feedback check, wrapped travel and ComputeChain.
  All originals belong only to Catch2. Never link them into robot executables.
- Put subsystem headers in `src/main/include/subsystems/` and implementations
  in `src/main/cpp/subsystems/`. Keep season-specific commands here, not in the library.
  Require separate `.hpp` declarations and `.cpp` definitions. Include CTRE/REV
  vendor adapters only in `.cpp` files; own IO via interface pointers.
- `Robot` owns lifecycle, telemetry and battery updates. `RobotContainer` owns
  composition and bindings. Bind in `ConfigureBindings()` with mode guards.
- Follow `wpi::cmd::SubsystemBase` and return `wpi::cmd::CommandPtr` from command
  factories. Declare requirements, stop on interruption and discard disabled requests.
- Run the scheduler before updating telemetry. Preserve autonomous cancellation
  on teleop entry and the existing chooser's no-motion option.
- Keep skid and collision reporting in `RobotContainer::PeriodicDiagnostics()`; match
  Tuner module order and reset jerk across disabled or stale samples. Do not edit Tuner output.
- Feed fresh IMU, radio and simulated current into `TelemetryManager`'s existing diagnostics.
  Verify the PDH port. Keep radio and USB workers real-only, off-loop and read-only on active logs.
- Keep both generator ramps in [0, 5] seconds, zero omitted. Check both preview modes and
  run `python scripts/test_new_subsystem.py -v` with Chrome or Edge after generator changes.
- Use `SwerveInputStream` once per teleop drive cycle. Preserve WPILib axis signs,
  field-relative feedback and the 10% deadband; don't apply a second deadband.

## Coordination

- When two or more subsystems interact or share interlocks, follow
  `ExampleSuperstructureSubsystem`. Bind a `WantedState` request and let
  `Superstructure` choose the safe `SystemState` in `Periodic()`.
- Reserve all involved subsystems. Don't duplicate multi-subsystem `.AlongWith(...)`
  chains or use raw override booleans in `RobotContainer`. Model overrides as states.
- Always log `WantedState`, `SystemState`, `BlockingReason` and transitions.
  Clear requests on disable. Check the measured goal belongs to the current request.

## Mandatory logging for every feature and action

- Every new subsystem, custom IO, command and action must record its inputs,
  outputs, setpoints, active state and transitions in WPILib DataLog and
  NetworkTables. Include start, completion, interruption and fault events,
  even for actions that start and finish in one loop.
- Use stable, unique telemetry roots and explicit units. Reuse mechanism
  telemetry for measured inputs and state; add any missing action context.
  Use `chargerlib::StructLogger` for snapshots shared by both sinks.
- Update a persistent `chargerlib::ConnectionAlertMonitor` every cycle with
  each device's unique name and `connected` flag, including on reconnect.
- For moving geometry, publish `wpi::Mechanism2d` via `wpi::telemetry::Log`
  after mechanism updates. Visualization does not replace recorded signals.
  Use `robot::RobotComponent` to share one `Robot3DPoseLogger` frame, measured
  and setpoint arrays in construction order. Check `/ChargerLib/System` too.
- Verify live NT4 data and saved `.wpilog` match logs in AdvantageScope:
  an operator must be able to trace a request through output to measured response.

## Real and simulated IO

- Branch at construction with `wpi::RobotBase::IsReal()`. Construct vendor
  hardware only in the real branch. Use matching models, gearing, inertia and
  configuration in simulation; share mechanism logic across both branches.
- Never create a second `chargerlib::BatterySimManager`. `RobotContainer` already
  receives `Robot`'s shared `BatterySimManager&` and stores it as `batterySim`.
  Pass it to new loads in member initializers, e.g. `intake{batterySim}`.
- Declare the battery before the container and owning IO before mechanisms.
  Retain current registrations only while their callback dependencies live.
- `MotorIOSim`, `ArmMotorIOSim` and `ElevatorMotorIOSim` self-register. Match
  gravity, mass, dimensions and hard stops. Register other live supply currents
  once; drive and steer are already counted. Never write battery voltage directly.
- Run mechanism periodic updates even while disabled. Step each simulated plant
  once per interval before the single robot-wide `batterySim.Update()`.

## Protected files and submodule

- Unless explicitly instructed, leave `build.gradle`, `vendordeps/` and all
  Phoenix Tuner X generated swerve files and drivetrain structure untouched,
  including `src/main/include/generated/TunerConstants.hpp` and
  `src/main/cpp/generated/TunerConstants.cpp`. Regenerate the pair together.
- Before changing anything in `ChargerLib/`, read and enforce `ChargerLib/AGENTS.md`.
  It is a separate Git submodule. Review its changes separately from the host pin.

## WPILib 2027 C++ conventions

- Target C++23, WPILib 2027 Alpha 8, SystemCore and Windows 11 Desktop Sim.
  Never infer signatures from earlier seasons. Verify WPILib, CTRE Phoenix 6
  and REVLib with FRC MCP `frc_search` and `frc_verify_code` for 2027 C++.
- On compiler errors, inspect the actual headers resolved by the build or VS Code
  before fixing anything. Local Alpha 8 headers take precedence over older indexes.
- Use `wpi::` where APIs migrated from `frc::`. Use `wpi::MatchState` and
  `wpi::RobotState` rather than legacy driver station calls.
- Use `SetThrottle()` and `Disable()` on WPILib motor controllers.
  Use Telemetry, Tunables and `wpi::tunables::Selectable`, not legacy dashboard APIs.
- Keep public `chargerlib::` interfaces strongly typed with `wpi::units`:
  `turn_t`, `turns_per_second_t`, `volt_t`, `ampere_t` and `meter_t`.

## Verification gate

- Add Catch2 coverage in `src/test/cpp/` for nominal behavior, limits, invalid
  data, disconnects, disable/re-enable and recovery. Simulate changed bindings.
  Replay recorded `VisionInputs` offline with `LogReplayReader` and a fresh
  filter per camera; convert record nanoseconds to seconds, never use wall time.
- Exit simulation and run `.\gradlew.bat build` from this root after each logical
  component. Require zero warnings, passing Desktop Debug and Release Catch2
  suites and successful SystemCore Debug and Release cross-compiles and links.
  Report cached tasks separately; `UP-TO-DATE` is not a fresh test run.