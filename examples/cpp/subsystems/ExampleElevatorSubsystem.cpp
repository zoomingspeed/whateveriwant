#include "subsystems/ExampleElevatorSubsystem.hpp"

#include <cmath>
#include <numbers>
#include "SubsystemTelemetry.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"

namespace subsystems {
using namespace wpi::units::literals;
using wpi::telemetry::Log;

ExampleElevatorSubsystem::ExampleElevatorSubsystem(chargerlib::BatterySimManager& battery) {
    robot::RegisterSubsystemTelemetry("/Subsystems/Elevator");
    // EDIT HERE: drum radius, carriage mass, hard stops, safe travel and gearing.
    constexpr auto radius = 0.025_m;
    const chargerlib::LinearConfig limits{
        .telemetryRoot = "/Subsystems/Elevator", .minPosition = 0_m, .maxPosition = 1_m,
        .metersPerTurn = 2 * std::numbers::pi * radius,
        .constraints = {0.6_mps, 1_mps_sq}, .positionTolerance = 0.01_m};
    chargerlib::MotorConfig config{};
    config.gearRatio = 10.0;
    config.position.kP = kp.Get() * 1_V / 1_tr;
    if (wpi::RobotBase::IsReal()) {
        // EDIT HERE: boot at bottom with a zeroed sensor; add homing if not guaranteed.
        const ::ctre::phoenix6::CANBus bus{"canivore"};
        motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(34, bus, config);
        // Follower: append std::vector<chargerlib::MotorFollower>{{35, false}} after config
        // and use KrakenX60(2) below. Verify direction before loading the carriage.
    } else {
        const chargerlib::ElevatorSimConfig carriage{4_kg, radius, 0_m, 1.05_m, 0_m};
        motor = std::make_unique<chargerlib::ElevatorMotorIOSim>(
            wpi::math::DCMotor::KrakenX60(), carriage, config, battery);
        sim = static_cast<chargerlib::ElevatorMotorIOSim*>(motor.get());
    }
    auto* rail = canvas.GetRoot("Base", 0.5, 0.1)->Append<wpi::MechanismLigament2d>("Carriage", 0, 90_deg);
    lift = std::make_unique<chargerlib::ProfiledLinearMechanism>(*motor, limits, rail);
}

ExampleElevatorSubsystem::~ExampleElevatorSubsystem() = default;

void ExampleElevatorSubsystem::Periodic() {
    if (kp.HasChanged()) {
        chargerlib::PositionGains gains{};
        gains.kP = kp.Get() * 1_V / 1_tr;
        motor->UpdateGains(gains, {});
    }
    lift->Periodic(20_ms);
    alerts.Update("Elevator motor", lift->GetInputs().connected);
    Log("/Subsystems/Elevator/Disconnected", !lift->GetInputs().connected);
    Log("ExampleElevator", canvas);
    component.Log({0_m, 0_m, State().measuredPosition, {}}, {0_m, 0_m, State().setpointPosition, {}});
}

void ExampleElevatorSubsystem::SimulationPeriodic() {
    if (sim) sim->Step(20_ms);
}

void ExampleElevatorSubsystem::SetGoal(wpi::units::meter_t height) {
    Log("/Subsystems/Elevator/RequestedMeters", height.value());
    if (wpi::RobotState::IsDisabled() || !std::isfinite(height.value())) {
        Stop();
        Log("/Subsystems/Elevator/Action", std::string_view{"Rejected"});
        return;
    }
    Log("/Subsystems/Elevator/Action", std::string_view{"Start"});
    lift->SetGoal(height);
}

void ExampleElevatorSubsystem::Stop() {
    lift->Stop();
    Log("/Subsystems/Elevator/Action", std::string_view{"Stop"});
}

bool ExampleElevatorSubsystem::AtGoal() const { return lift->AtGoal(0.01_m); }

wpi::cmd::CommandPtr ExampleElevatorSubsystem::GoToHeightCommand(wpi::units::meter_t height) {
    return StartEnd([this, height] { SetGoal(height); }, [this] { Stop(); }).FinallyDo([](bool interrupted) {
        Log("/Subsystems/Elevator/Action", std::string_view{interrupted ? "Interrupted" : "Completed"});
    });
}

wpi::cmd::CommandPtr ExampleElevatorSubsystem::StopCommand() {
    return RunOnce([this] { Stop(); });
}
}  // namespace subsystems