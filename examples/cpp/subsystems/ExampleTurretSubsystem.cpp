#include "subsystems/ExampleTurretSubsystem.hpp"

#include <array>
#include <cmath>
#include "SubsystemTelemetry.hpp"
#include "chargerlib/vendors/ctre/CANcoderIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"

namespace subsystems {
using namespace wpi::units::literals;

ExampleTurretSubsystem::ExampleTurretSubsystem(chargerlib::BatterySimManager& battery) {
    robot::RegisterSubsystemTelemetry("/Subsystems/Turret");
    chargerlib::MotorConfig config{};
    config.gearRatio = 20.0;
    config.position.kP = 24_V / 1_tr;
    if (wpi::RobotBase::IsReal()) {
        // EDIT HERE: establish a common mechanical zero before enabling.
        const ::ctre::phoenix6::CANBus bus{"canivore"};
        motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(31, bus, config);
        encoderA = std::make_unique<chargerlib::ctre::CANcoderIO>(33, bus);
        encoderB = std::make_unique<chargerlib::ctre::CANcoderIO>(34, bus);
    } else {
        motor = std::make_unique<chargerlib::MotorIOSim>(
            wpi::math::DCMotor::KrakenX60(), 0.05_kg_sq_m, config, battery);
        sim = static_cast<chargerlib::MotorIOSim*>(motor.get());
        encoderA = std::make_unique<chargerlib::AbsoluteEncoderIOSim>();
        encoderB = std::make_unique<chargerlib::AbsoluteEncoderIOSim>();
        simA = static_cast<chargerlib::AbsoluteEncoderIOSim*>(encoderA.get());
        simB = static_cast<chargerlib::AbsoluteEncoderIOSim*>(encoderB.get());
        SetSimConnected(true);
    }
    turret = std::make_unique<chargerlib::TurretMechanism>(
        *motor, chargerlib::TurretConfig{"/Subsystems/Turret", -limit, limit});
    pointer = canvas.GetRoot("Axis", 0.5, 0.5)->Append<wpi::MechanismLigament2d>("Heading", 0.4, 0_deg);
}

ExampleTurretSubsystem::~ExampleTurretSubsystem() = default;

void ExampleTurretSubsystem::Periodic() {
    chargerlib::AbsoluteEncoderInputs a{}, b{};
    encoderA->UpdateInputs(a);
    encoderB->UpdateInputs(b);
    logA.Log(a);
    logB.Log(b);
    alerts.Update("Turret encoder A", a.connected);
    alerts.Update("Turret encoder B", b.connected);
    // CRT verifies the unwrapped shaft; SetPosition is a motion request, NOT a zero setter.
    chargerlib::MotorInputs shaft{};
    motor->UpdateInputs(shaft);
    const auto absolute = crt.Solve(a.absolutePosition, b.absolutePosition, -limit, limit);
    const bool valid = a.connected && b.connected && shaft.connected && absolute &&
        std::abs((*absolute - shaft.position).value()) <= 0.02 && std::isfinite(shaft.velocity.value());
    if (valid != calibrated) {
        wpi::telemetry::Log("/Subsystems/Turret/Action", std::string_view{valid ? "Ready" : "Fault"});
        calibrated = valid;
    }
    if (!calibrated) turret->Stop();
    turret->Periodic();
    wpi::telemetry::Log("/Subsystems/Turret/Calibrated", calibrated);
    if (absolute) wpi::telemetry::Log("/Subsystems/Turret/AbsoluteTurns", absolute->value());
    const auto chain = [](wpi::units::turn_t yaw) {
        using wpi::math::Transform3d;
        const std::array links{
            Transform3d{0_m, 0_m, 0.4_m, wpi::math::Rotation3d{0_rad, 0_rad, yaw}},
            Transform3d{0.3_m, 0_m, 0_m, wpi::math::Rotation3d{}}};
        return chargerlib::Robot3DPoseLogger::ComputeChain(links);
    };
    const auto measured = chain(shaft.position);
    const auto target = chain(State().mode == chargerlib::TurretMode::Wrapped ? State().setpoint : shaft.position);
    platform.Log(measured[0], target[0]);
    tip.Log(measured[1], target[1]);
    pointer->SetAngle(shaft.position);
    wpi::telemetry::Log("ExampleTurret", canvas);
}

void ExampleTurretSubsystem::SetSimConnected(bool connected) {
    if (!sim) return;
    simA->SetConnected(connected);
    simB->SetConnected(connected);
}

void ExampleTurretSubsystem::SimulationPeriodic() {
    if (!sim) return;
    sim->Step(20_ms);
    chargerlib::MotorInputs shaft{};
    sim->UpdateInputs(shaft);
    simA->SetPosition(shaft.position * common / teethA);
    simB->SetPosition(shaft.position * common / teethB);
    simA->SetVelocity(shaft.velocity * common / teethA);
    simB->SetVelocity(shaft.velocity * common / teethB);
}

wpi::cmd::CommandPtr ExampleTurretSubsystem::GoToAngleCommand(wpi::units::turn_t heading) {
    return StartEnd([this, heading] {
        const bool ready = calibrated && !wpi::RobotState::IsDisabled() && std::isfinite(heading.value());
        wpi::telemetry::Log("/Subsystems/Turret/RequestedTurns", heading.value());
        wpi::telemetry::Log("/Subsystems/Turret/Action", std::string_view{ready ? "Start" : "Rejected"});
        if (ready) turret->SetWrappedPosition(heading);
        else turret->Stop();
    }, [this] { turret->Stop(); }).FinallyDo([](bool interrupted) {
        wpi::telemetry::Log("/Subsystems/Turret/Action", std::string_view{interrupted ? "Interrupted" : "Completed"});
    });
}
}  // namespace subsystems