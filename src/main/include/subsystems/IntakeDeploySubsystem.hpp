#pragma once

// Starter 2: a wrist that speeds up and slows down instead of jumping to a target.
#include <memory>

#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/ArmMotorIOSim.hpp"
#include "chargerlib/core/TunableNumber.hpp"
#include "RobotComponent.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"
#include "wpi/util/Alert.hpp"

namespace subsystems {
class IntakeDeploySubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit IntakeDeploySubsystem(chargerlib::BatterySimManager& battery);
    ~IntakeDeploySubsystem() override;
    void Periodic() override;
    void SimulationPeriodic() override;

    static constexpr wpi::units::turn_t stowAngle{0.02}; // EDIT HERE: parked angle
    bool TuningEnabled() const { return kp.IsEnabled(); }
    void SetGoal(wpi::units::turn_t angle);
    void Stop();
    bool IsCalibrated() const { return pivot->IsCalibrated(); }
    wpi::cmd::CommandPtr GoToAngleCommand(wpi::units::turn_t angle);
    wpi::cmd::CommandPtr StowCommand();
    const chargerlib::PivotState& State() const { return pivot->GetState(); }

private:
    // EDIT HERE: CANcoder reading at mechanical zero, in turns. The pivot
    // subtracts this once; don't also subtract it in the CANcoder settings.
    static constexpr wpi::units::turn_t zeroReading{0.125};
    static constexpr bool tuningEnabled = false;
    chargerlib::TunableNumber kp{"IntakeDeploy/kP", 60.0, tuningEnabled};
    chargerlib::TunableNumber ki{"IntakeDeploy/kI", 0.0, tuningEnabled};
    chargerlib::TunableNumber kd{"IntakeDeploy/kD", 0.0, tuningEnabled};
    robot::RobotComponent component;
    chargerlib::ConnectionAlertMonitor alerts;
    wpi::util::Alert calibrationAlert{"ChargerLib", "IntakeDeployCalibration",
                                      "IntakeDeploy angle not calibrated", wpi::util::Alert::Level::MEDIUM};
    wpi::Mechanism2d canvas{2, 2};
    std::unique_ptr<chargerlib::MotorIO> motor;
    std::unique_ptr<chargerlib::AbsoluteEncoderIO> encoder;
    // These point into the owners above only in simulation.
    chargerlib::ArmMotorIOSim* simMotor = nullptr;
    chargerlib::AbsoluteEncoderIOSim* simEncoder = nullptr;
    // Keep this last: it borrows the sensors, motor and drawing above.
    std::unique_ptr<chargerlib::ProfiledPivotMechanism> pivot;
};
}  // namespace subsystems
