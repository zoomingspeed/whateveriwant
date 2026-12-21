#include "subsystems/ExamplePivotSubsystem.hpp"

#include "SubsystemTelemetry.hpp"
#include "chargerlib/vendors/ctre/CANcoderIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"
#include "wpi/telemetry/Telemetry.hpp"

namespace subsystems {
ExamplePivotSubsystem::ExamplePivotSubsystem(chargerlib::BatterySimManager& battery) {
    using namespace wpi::units::literals;
    robot::RegisterSubsystemTelemetry("/Subsystems/Pivot");
    // EDIT HERE: measure the safe range INSIDE the physical stops. One turn
    // is 360 degrees. Soft limits restrict requests, not momentum or gravity.
    chargerlib::PivotConfig limits{
        .telemetryRoot = "/Subsystems/Pivot",
        .minPosition = 0_tr,
        .maxPosition = 0.25_tr, // 90 degrees
        .constraints = {0.2_tps, 0.5_tr_per_s_sq}, // speed, then acceleration
        .positionTolerance = 0.005_tr,
        .absoluteZeroOffset = zeroReading};

    // EDIT HERE: motor turns per arm turn. Check that both sensors increase
    // when the arm goes up. Tune the position gain before using a loaded arm.
    chargerlib::MotorConfig config{};
    config.gearRatio = 20.0;
    config.inverted = false;
    config.position.kP = kp.Get() * 1_V / 1_tr;
    if (wpi::RobotBase::IsReal()) {
        // REAL: the CANcoder on the arm tells us where we started at power-up.
        // EDIT HERE: actual bus name, Talon ID, then CANcoder ID.
        const ::ctre::phoenix6::CANBus bus{"canivore"};
        motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(32, bus, config);
        encoder = std::make_unique<chargerlib::ctre::CANcoderIO>(33, bus);
    } else {
        // SIM: passing the shared battery automatically registers current.
        const chargerlib::ArmSimConfig arm{1_kg, 0.5_m, 0_tr, 0.25_tr, 0_tr};
        motor = std::make_unique<chargerlib::ArmMotorIOSim>(
            wpi::math::DCMotor::KrakenX60(), arm, config, battery);
        simMotor = static_cast<chargerlib::ArmMotorIOSim*>(motor.get());
        encoder = std::make_unique<chargerlib::AbsoluteEncoderIOSim>();
        simEncoder = static_cast<chargerlib::AbsoluteEncoderIOSim*>(encoder.get());
        simEncoder->SetConnected(true);
        simEncoder->SetPosition(zeroReading); // Arm starts horizontal, not at raw zero.
    }

    // The root is the hinge. The pivot rotates the drawn line using the
    // measured angle, so a stalled arm doesn't look like it reached its goal.
    auto* arm = canvas.GetRoot("Hinge", 0.5, 0.5)->Append<wpi::MechanismLigament2d>("Arm", 0.5, 0_deg);
    pivot = std::make_unique<chargerlib::ProfiledPivotMechanism>(*motor, limits, encoder.get(), arm);
}

ExamplePivotSubsystem::~ExamplePivotSubsystem() = default;

void ExamplePivotSubsystem::Periodic() {
    using namespace wpi::units::literals;
    if constexpr (tuningEnabled) {
        const bool p = kp.HasChanged(), i = ki.HasChanged(), d = kd.HasChanged();
        if (p || i || d) {
            chargerlib::PositionGains gains{};
            gains.kP = decltype(gains.kP){kp.Get()};
            gains.kI = decltype(gains.kI){ki.Get()};
            gains.kD = decltype(gains.kD){kd.Get()};
            motor->UpdateGains(gains, {});
        }
    }
    pivot->Periodic(20_ms); // Reads both sensors and moves the target one step.
    wpi::telemetry::Log("/Subsystems/Pivot/TuningEnabled", TuningEnabled());
    wpi::telemetry::Log("/Subsystems/Pivot/kP", kp.Get());
    wpi::telemetry::Log("/Subsystems/Pivot/kI", ki.Get());
    wpi::telemetry::Log("/Subsystems/Pivot/kD", kd.Get());
    alerts.Update("Pivot motor", pivot->GetInputs().connected);
    chargerlib::AbsoluteEncoderInputs absolute{};
    encoder->UpdateInputs(absolute);
    alerts.Update("Pivot encoder", absolute.connected);
    const auto pose = [](wpi::units::turn_t angle) {
        return wpi::math::Pose3d{0_m, 0_m, 0.5_m, wpi::math::Rotation3d{0_rad, -angle, 0_rad}};
    };
    component.Log(pose(State().measuredPosition), pose(State().setpointPosition));
    calibrationAlert.Set(!IsCalibrated());
    wpi::telemetry::Log("ExamplePivot", canvas);
}

void ExamplePivotSubsystem::SimulationPeriodic() {
    using namespace wpi::units::literals;
    if (!simMotor) return;
    simMotor->Step(20_ms);
    // Both pretend sensors must see the same shaft, not the requested goal.
    chargerlib::MotorInputs shaft;
    simMotor->UpdateInputs(shaft);
    simEncoder->SetPosition(shaft.position + zeroReading);
    simEncoder->SetVelocity(shaft.velocity);
}

void ExamplePivotSubsystem::SetGoal(wpi::units::turn_t angle) {
    if (!IsCalibrated() || wpi::RobotState::IsDisabled()) return Stop();
    pivot->SetGoal(angle);
}

void ExamplePivotSubsystem::Stop() { pivot->Stop(); }

// Hold the button to move and hold position. Release cuts motor power!
// Support a real arm before testing. A missing startup angle requires a
// fresh button press after calibration; never replay an old goal.
wpi::cmd::CommandPtr ExamplePivotSubsystem::GoToAngleCommand(wpi::units::turn_t angle) {
    return StartEnd([this, angle] {
        wpi::telemetry::Log("/Subsystems/Pivot/RequestedTurns", angle.value());
        wpi::telemetry::Log("/Subsystems/Pivot/Action", std::string_view{
            IsCalibrated() && !wpi::RobotState::IsDisabled() ? "Start" : "Rejected"});
        SetGoal(angle);
    }, [this] { Stop(); }).FinallyDo([](bool interrupted) {
        wpi::telemetry::Log("/Subsystems/Pivot/Action", std::string_view{interrupted ? "Interrupted" : "Completed"});
    });
}

wpi::cmd::CommandPtr ExamplePivotSubsystem::StowCommand() {
    return GoToAngleCommand(stowAngle);
}
}  // namespace subsystems
