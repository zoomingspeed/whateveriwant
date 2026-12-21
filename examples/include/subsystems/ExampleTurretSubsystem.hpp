#pragma once

#include <memory>
#include "RobotComponent.hpp"
#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/EasyCRT.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/mechanisms/TurretMechanism.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"

namespace subsystems {
// Starter 7: a rotating platform with a cable travel limit and two absolute pinions.
class ExampleTurretSubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit ExampleTurretSubsystem(chargerlib::BatterySimManager& battery);
    ~ExampleTurretSubsystem() override;
    void Periodic() override;
    void SimulationPeriodic() override;
    void SetSimConnected(bool connected);
    bool IsCalibrated() const { return calibrated; }
    const chargerlib::TurretState& State() const { return turret->GetState(); }
    wpi::cmd::CommandPtr GoToAngleCommand(wpi::units::turn_t heading);

private:
    // EDIT HERE: configure both pinions to increase with positive output rotation.
    static constexpr int common = 100, teethA = 19, teethB = 20;
    static constexpr wpi::units::turn_t limit{0.75};
    chargerlib::EasyCRT crt{common, teethA, teethB};
    bool calibrated = false;
    chargerlib::ConnectionAlertMonitor alerts;
    chargerlib::StructLogger<chargerlib::AbsoluteEncoderInputs> logA{"/Subsystems/Turret/EncoderA"};
    chargerlib::StructLogger<chargerlib::AbsoluteEncoderInputs> logB{"/Subsystems/Turret/EncoderB"};
    robot::RobotComponent platform, tip;
    wpi::Mechanism2d canvas{1, 1};
    wpi::MechanismLigament2d* pointer;
    std::unique_ptr<chargerlib::MotorIO> motor;
    std::unique_ptr<chargerlib::AbsoluteEncoderIO> encoderA, encoderB;
    chargerlib::MotorIOSim* sim = nullptr;
    chargerlib::AbsoluteEncoderIOSim* simA = nullptr;
    chargerlib::AbsoluteEncoderIOSim* simB = nullptr;
    std::unique_ptr<chargerlib::TurretMechanism> turret;
};
}  // namespace subsystems