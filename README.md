# 2027-TEMPLATE · Charger Robotics

Team 7174's C++23 robot template combines SystemCore, Phoenix swerve, PathPlanner
and ChargerLib. Start in Desktop Sim. The chassis settings are robot-specific,
and no competition auto is installed.

[Open the team documentation](https://team7174.github.io/2027-TEMPLATE/)

## First checkout

Install Git, WPILib 2027 C++ (GradleRIO Alpha 8), MSVC and the Windows SDK.
Use Python 3 for subsystem generation. In PowerShell:

```powershell
git clone --recurse-submodules https://github.com/team7174/2027-TEMPLATE.git
cd 2027-TEMPLATE
.\gradlew.bat build
.\gradlew.bat simulateNative
```

Open the root in WPILib VS Code. Missing ChargerLib headers? Run
`git submodule update --init --recursive` in the template checkout.

## Where to Go Next

| Audience | Guide |
| --- | --- |
| New students | [First 10 Minutes](examples/START_HERE.md) |
| Subsystem authors | [Choose and wire a mechanism](docs/MECHANISMS.md) |
| Pit crew | [Debug with AdvantageScope](docs/DEBUGGING.md) |
| Leads | [Kickoff and match checklist](docs/KICKOFF_CHECKLIST.md) |
| Library users | [ChargerLib reference](ChargerLib/README.md) |

[MIT License](LICENSE) · [ChargerLib license](ChargerLib/LICENSE) · [WPILib notice](WPILib-License.md)
