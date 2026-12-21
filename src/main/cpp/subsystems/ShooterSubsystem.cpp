#include "subsystems/ShooterSubsystem.hpp"

#include <algorithm>
#include "chargerlib/mechanisms/MechanismPresets.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include <vector>
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"

namespace subsystems {
ShooterSubsystem::ShooterSubsystem(chargerlib::BatterySimManager& battery) {
    using namespace wpi::units::literals;
    // EDIT HERE: match the CAN ID, bus, direction and motor turns per roller turn.
    chargerlib::MotorConfig config{};
    config.gearRatio = 1.0;
    config.inverted = false;

    // Speed is measured at the roller. Estimate the voltage needed for 1 turn/sec.
    const auto model = wpi::math::DCMotor::KrakenX60(1);
    config.velocity.kV = model.Voltage({}, config.gearRatio * 1_tps) / 1_tps;
    const auto preset = chargerlib::FlywheelPreset(config);
    config = preset.motor;
    if (wpi::RobotBase::IsReal()) {
        const ::ctre::phoenix6::CANBus bus{"canivore"};
        motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(31, bus, config);
    } else {
        // SIM: the last argument registers live current. Robot updates the shared
        // battery once per loop; don't register this motor a second time!
        motor = std::make_unique<chargerlib::MotorIOSim>(model, 0.01_kg_sq_m, config, battery);
        sim = static_cast<chargerlib::MotorIOSim*>(motor.get());
    }
    // Both paths now speak the same language. ChargerLib logs speed and target
    // under this folder; the preset tolerance is how close counts as on speed.
    roller = std::make_unique<chargerlib::RollerMechanism>(
        *motor, preset.Roller("/Subsystems/Shooter"));
}

ShooterSubsystem::~ShooterSubsystem() = default;

// WPILib calls this every loop, even when no button is pressed.
void ShooterSubsystem::Periodic() {
    roller->Periodic();
    alerts.Update("Shooter motor", Inputs().connected);
}

void ShooterSubsystem::SimulationPeriodic() {
    using namespace wpi::units::literals;
    if (sim) sim->Step(20_ms); // Advance the pretend motor by one robot loop.
}

// Read the knob every loop so practice changes take effect while spinning.
void ShooterSubsystem::Spin() {
    if (wpi::RobotState::IsDisabled()) return Stop();
    roller->SetVelocity(wpi::units::turns_per_second_t{std::clamp(speed.Get(), 0.0, 5.0)});
}

void ShooterSubsystem::Stop() { roller->Stop(); }

// RunEnd reserves this subsystem and stops it on release OR interruption.
wpi::cmd::CommandPtr ShooterSubsystem::SpinCommand() {
    return RunEnd([this] { Spin(); }, [this] { Stop(); });
}

wpi::cmd::CommandPtr ShooterSubsystem::StopCommand() {
    return RunOnce([this] { Stop(); });
}
}  // namespace subsystems
