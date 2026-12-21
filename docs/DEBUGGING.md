# Pit crew: debug in 30 seconds

Keep the robot disabled while inspecting faults. Open a saved `.wpilog` in AdvantageScope
or connect live over NT4 (robot address on the field, `localhost` in Desktop Sim).
Use the actual subsystem and camera names in place of `<Name>` and `<camera>`.
AdvantageScope 2027 can read the `unit` metadata on scalar NT4 and WPILOG diagnostics.
Check axes before comparing a ratio (0–1) with a percentage (0–100).

1. **0–10 s: identify the run.** Check Alerts, `/ChargerLib/Build/Timestamp` and
   `/ChargerLib/Build/Commit`. If the commit is `unknown`, confirm the build separately.
2. **10–20 s: find the request.** Align `/ChargerLib/Robot/Disabled`,
   `/ChargerLib/Match/TimeSeconds` and `/Subsystems/<Name>/State` on the same time axis.
   Did the mode or goal change when the driver pressed the button?
3. **20–30 s: check the response.** Expand `/Subsystems/<Name>/MotorInputs`. Check
   `connected` first, then compare applied voltage, supply current and speed against
   `/ChargerLib/Power/BatteryVolts`. Compare that same interval in the saved log.

## Which signal explains it?

| Question | Signals |
| --- | --- |
| Which auto? | Compare `/ChargerLib/Auto/Selected` with `/ChargerLib/Auto/Options`. `None` means no motion. |
| Thermal cutoff? | Check the ChargerLib warning, `/Subsystems/<Name>/ThermalTripped` and motor temperature. Cool below cutoff minus margin (default 5 °C), then request again. |
| Slip or impact? | Compare `/ChargerLib/Swerve/SkidRatio` and `IsSkidding` with `/ChargerLib/Swerve/CollisionDetected` and `Jerk` (m/s³). Impact detection needs fresh Pigeon acceleration on enabled hardware. |
| Weak pack? | Compare `/ChargerLib/Power/EstimatedInternalResistanceOhms` after a load change with `TotalCurrent`, `MinVoltage` and `WeakBattery`. Check the PDH port and connectors; wiring resistance counts too. |
| Radio dropout? | Under `/ChargerLib/System/Radio/`, check `Available`, `Linked`, `BadLink`, `RSSI` and `SNR`. Check VH-109 power and team IP. Desktop does not poll. |
| Which bus? | Check `/ChargerLib/System/CAN/can_s0/` through `/ChargerLib/System/CAN/can_s4/`: `Available`, `Utilization`, `BusOffCount` and `TxFullCount`. A rate of −1 means unknown. |
| USB alert? | Check `/u/logs` on SystemCore. Missing means absent or unwritable; low means less than 64 MiB free. A stalled writer means no identifiable open USB log, truncation or no growth for 5 s. Check the mount and free space while disabled. Never rename an active file. |
| Did a loop run late? | `/ChargerLib/System/LoopTimeSeconds`, `/ChargerLib/System/LoopThresholdSeconds`, `/ChargerLib/System/LoopOverruns` |
| Did CAN or NT drop out? | `/ChargerLib/System/CAN/Utilization`, `/ChargerLib/System/CAN/BusOff`, `/ChargerLib/System/CAN/TxFull`, `/ChargerLib/System/NTClients` |
| Which load drew power? | `/ChargerLib/Power/ChannelAmps` requires a working, configured distribution port. |
| What happened at startup? | `/ChargerLib/Console` and `messages` contain explicitly logged messages, not all stdout. |
| Why did scoring wait? | Compare `/Subsystems/Superstructure/WantedState` with `/Subsystems/Superstructure/SystemState`, `/Subsystems/Superstructure/AtGoal` and `/Subsystems/Superstructure/BlockingReason`. |
| Why was a frame ignored? | Under `/Subsystems/Vision/<camera>/`, compare `Connected`, `TagCount`, `Accepted` and `RejectionReason`. `FilteredPose` can be the previous accepted pose. |

## Compare geometry and replay vision

In a 3D field tab, add the drivetrain pose. Use `/Subsystems/Robot3D/Measured` for the robot
and `/Subsystems/Robot3D/Setpoint` for a ghost. Both arrays are robot-relative; match the
model's component origins and construction order. A ghost ahead of the arm means the
reference has advanced, not that the arm reached it.

For offline analysis, use `LogReplayReader::ForEach<chargerlib::VisionInputs>` on the exact
`/Subsystems/Vision/<camera>/Inputs` topic. Feed records in file order to a fresh
`VisionPoseFilter` per camera. Multiply record nanoseconds by `1e-9` for evaluation time,
keep the capture timestamp and align the recorded yaw rate. Never use wall time.
This rechecks filter decisions; it does not rerun the scheduler.

## Common mistakes

| Symptom | Check first |
| --- | --- |
| Button does nothing | Confirm controller port, Teleop, command ownership and interlocks. Don't bypass a stop. |
| Motor missing or reversed | Disable, check bus and unique CAN IDs, then verify inversion and sensor signs. |
| Old goal after a fault | Restore feedback and calibration, then issue a fresh command. |
| Laptop tries to find hardware | Construct vendor devices only in the real branch of `IsReal()`. |
| Sim battery never dips | Step each plant once before the shared battery update. Motor sims register themselves. |