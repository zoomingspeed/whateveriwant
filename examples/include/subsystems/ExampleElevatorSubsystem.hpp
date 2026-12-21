#pragma once

// Starter 6: a single-stage carriage. Establish physical zero before enabling.
#include <memory>
#include "RobotComponent.hpp"
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/ElevatorMotorIOSim.hpp"
#include "chargerlib/core/TunableNumber.hpp"
#include "chargerlib/mechanisms/ProfiledLinearMechanism.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"

namespace subsystems {
class ExampleElevatorSubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit ExampleElevatorSubsystem(chargerlib::BatterySimManager& battery);
    ~ExampleElevatorSubsystem() override;
    void Periodic() override;
    void SimulationPeriodic() override;
    void SetGoal(wpi::units::meter_t height);
    void Stop();
    bool AtGoal() const;
    const chargerlib::LinearState& State() const { return lift->GetState(); }
    wpi::cmd::CommandPtr GoToHeightCommand(wpi::units::meter_t height);
    wpi::cmd::CommandPtr StopCommand();

private:
    static constexpr bool tuningEnabled = false;
    chargerlib::TunableNumber kp{"Elevator/kP", 6.0, tuningEnabled};
    chargerlib::ConnectionAlertMonitor alerts;
    robot::RobotComponent component;
    wpi::Mechanism2d canvas{1, 1.5};
    std::unique_ptr<chargerlib::MotorIO> motor;
    chargerlib::ElevatorMotorIOSim* sim = nullptr;
    std::unique_ptr<chargerlib::ProfiledLinearMechanism> lift;
};
}  // namespace subsystems