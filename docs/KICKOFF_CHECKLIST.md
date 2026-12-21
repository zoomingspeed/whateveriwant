# Leads: kickoff and match checklist

## Choose one project setup

**Private season repository.** On [2027-TEMPLATE](https://github.com/team7174/2027-TEMPLATE),
choose **Use this template → Create a new repository**. Select the team organization,
name it `2027-ROBOT` and choose **Private**. Clone that repository, not the public template:

```powershell
git clone --recurse-submodules https://github.com/team7174/2027-ROBOT.git
cd 2027-ROBOT
git submodule status
```

Confirm `ChargerLib/include/chargerlib` is populated and matches the intended revision.
If the submodule entry is missing, resolve it before the team starts work.

**Local setup instead.** From a trusted template checkout, run
`.\scripts\new_project.ps1 -RepoName 2027-ROBOT -DestParent .. -TeamNumber 7174`.
This clones recursively, sets the team and runs tests. It does not create a private GitHub repo.
Use `-TemplateUrl` to clone an existing private remote instead of the template.

**Standalone competition export.** Finish generating subsystems first. From the template root:

```powershell
python scripts/make_competition_repo.py --dest ../MatchRobot --init-git
```

Choose a new destination. `--force` replaces the entire directory. The export includes
ChargerLib as regular source, not a submodule. It keeps this checklist and the
[pit guide](./DEBUGGING.md), but not the generator, examples or docs site.
Skip these setup steps if you already have a standalone export.

## Day 1: before enabling hardware

- [ ] Confirm team number, firmware and the CAN/DIO map. Secure the robot with wheels clear,
      support moving loads and assign someone to disable. Check current limits and sensor signs.
- [ ] Regenerate `TunerConstants.hpp` and `TunerConstants.cpp` together in Phoenix Tuner X.
      Review module order, offsets, gearing, inversion and gyro sign against the real chassis.
- [ ] Update `src/main/deploy/pathplanner/settings.json` with measured mass, moment of inertia,
      dimensions and gearing. Review `navgrid.json` and the field frame.
- [ ] Verify the PDH matches `kPowerPort` in `Robot.cpp` (default `CAN_S0`) and check
      total current under load. Confirm USB logging in `/u/logs` without storage alerts.
- [ ] Verify the VH-109 responds at `http://10.TE.AM.1/status` (`10.71.74.1` for 7174).
      Confirm `/ChargerLib/System/Radio/Available` and `Linked` on hardware.
- [ ] Match the SystemCore onboard IMU mount to `onboardImu` (default landscape).
      Check `Connected`, yaw direction and pitch/roll axes under `/ChargerLib/System/IMU/`.
      This diagnostic is separate from the drivetrain Pigeon.
- [ ] Check each Limelight's mount, transform, NT team, unique name and heartbeat.
      Set field bounds in each camera filter. Test yaw direction, capture age and rejection.
- [ ] Remove the four **View/Menu + X/Y** SysId bindings in `RobotContainer.cpp` before practice.
      Check controller port assignments, homing, soft limits, disable and fault recovery.
- [ ] Build and simulate before deploying. Verify low-power motion only after the disabled
      checks pass. Cross-compilation alone does not verify wiring.

## Before every match

- [ ] Lock `tuningEnabled = false`, rebuild and confirm the deployed build and team.
- [ ] Check the battery, connectors, alerts, mechanism zeros and heading while disabled.
- [ ] Confirm alliance, starting pose and `Auto Mode` with the drivers. Keep the no-motion
      option if uncertain. Test all events and Teleop cancellation in simulation first.