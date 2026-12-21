#pragma once

// Starter 1: hold a button to spin a roller. Release it to cut power.
#include <memory>

#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/core/TunableNumber.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/SubsystemBase.hpp"

namespace subsystems {
class IntakeRollerSubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit IntakeRollerSubsystem(chargerlib::BatterySimManager& battery);
    ~IntakeRollerSubsystem() override;
    void Periodic() override;
    void SimulationPeriodic() override;

    void RunIntake();
    void Stop();
    wpi::cmd::CommandPtr IntakeCommand();
    wpi::cmd::CommandPtr StopCommand();
    const chargerlib::RollerState& State() const { return roller->GetState(); }
    const chargerlib::MotorInputs& Inputs() const { return roller->GetInputs(); }

private:
    // EDIT HERE: start at 2 turns/sec. Enable live tuning only during practice.
    static constexpr bool tuningEnabled = false;
    chargerlib::TunableNumber speed{"IntakeRoller/TurnsPerSecond", 2.0, tuningEnabled};
    chargerlib::ConnectionAlertMonitor alerts;
    // Declare the owner first so it outlives the roller that borrows it.
    std::unique_ptr<chargerlib::MotorIO> motor;
    chargerlib::MotorIOSim* sim = nullptr; // Same motor, not a second one.
    std::unique_ptr<chargerlib::RollerMechanism> roller;
};
}  // namespace subsystems
