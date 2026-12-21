# First 10 Minutes

Open the [offline Subsystem Generator](../tools/subsystem-generator.html) in a browser
or use the Python commands below. The browser previews files; it cannot edit your checkout.

<!-- #region practice -->
## 1. Make a practice roller

Use a fresh template checkout and **simulation only**. Choose `roller` and name it `Practice`.
In PowerShell at the project root, preview the changes first. If the diff shows a
Right Bumper binding and no conflicts, run the second command to write it.

```powershell
python scripts/new_subsystem.py --name Practice --type roller --wire
python scripts/new_subsystem.py --name Practice --type roller --wire --apply
```

## 2. Build and start simulation

```powershell
.\gradlew.bat build
.\gradlew.bat simulateNative
```

Wait for a successful build before starting the simulator. Leave the simulator running.

## 3. Drive the roller

Assign your Xbox controller to **Port 0** in the simulator. Enable **Teleop**,
hold **Right Bumper** for a few seconds, then release it.

## 4. See what changed

Connect AdvantageScope to NT4 at `localhost`. Expand `/Subsystems/<Name>/MotorInputs`:
here that means `/Subsystems/Practice/MotorInputs`. Plot `appliedVolts` and `velocityTurnsPerSecond`.
Press the bumper again. Voltage should change first, then speed. Release to stop the command.
Disable the robot and exit simulation before rebuilding.
<!-- #endregion practice -->

[Choose another starter](../docs/MECHANISMS.md)

[Find a missing signal](../docs/DEBUGGING.md)

[Prepare real hardware](../docs/KICKOFF_CHECKLIST.md)
