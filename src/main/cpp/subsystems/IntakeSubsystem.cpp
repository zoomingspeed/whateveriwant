#include "subsystems/IntakeSubsystem.hpp"

#include <format>
#include "SubsystemTelemetry.hpp"
#include "wpi/commands2/Commands.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace subsystems {
using wpi::telemetry::Log;

IntakeSubsystem::IntakeSubsystem(
        IntakeRollerSubsystem& roller, IntakeDeploySubsystem& arm) : intake{roller}, pivot{arm} {
    robot::RegisterSubsystemTelemetry("/Subsystems/Intake");
}

std::string_view IntakeSubsystem::ToString(WantedState value) {
    switch (value) {
        case WantedState::kIdle: return "Idle";
        case WantedState::kIntake: return "Intake";
        case WantedState::kScore: return "Score";
        case WantedState::kManualFeed: return "ManualFeed";
    }
    return "Unknown";
}

std::string_view IntakeSubsystem::ToString(SystemState value) {
    switch (value) {
        case SystemState::kIdle: return "Idle";
        case SystemState::kIntaking: return "Intaking";
        case SystemState::kPreparingToScore: return "PreparingToScore";
        case SystemState::kScoring: return "Scoring";
        case SystemState::kManualFeeding: return "ManualFeeding";
    }
    return "Unknown";
}

void IntakeSubsystem::Request(WantedState request) {
    if (wpi::RobotState::IsDisabled()) request = WantedState::kIdle;
    if (request == wantedState) return;
    Log("/Subsystems/Intake/WantedTransition",
        std::format("{} -> {}", ToString(wantedState), ToString(request)));
    wantedState = request;
}

void IntakeSubsystem::Transition(SystemState next, std::string_view reason) {
    if (next != systemState) {
        Log("/Subsystems/Intake/SystemTransition",
            std::format("{} -> {}", ToString(systemState), ToString(next)));
    }
    systemState = next;
    blockingReason = reason;
}

void IntakeSubsystem::Periodic() {
    constexpr wpi::units::turn_t scoreAngle{0.15}; // EDIT HERE: inside the pivot's limits.
    const bool disabled = wpi::RobotState::IsDisabled();
    if (disabled) Request(WantedState::kIdle); // Never resume an old auto request.
    switch (wantedState) {
        case WantedState::kIdle:
            intake.Stop();
            pivot.Stop();
            Transition(SystemState::kIdle, disabled ? "Disabled" : "None");
            break;
        case WantedState::kIntake:
            pivot.SetGoal(IntakeDeploySubsystem::stowAngle);
            intake.RunIntake();
            Transition(SystemState::kIntaking);
            break;
        case WantedState::kScore:
            if (!pivot.IsCalibrated()) {
                intake.Stop();
                pivot.Stop();
                Transition(SystemState::kPreparingToScore, "PivotNotCalibrated");
                break;
            }
            pivot.SetGoal(scoreAngle);
            // The last sample might still say 'at goal' for the parked angle.
            if (pivot.State().goalPosition == scoreAngle && pivot.State().atGoal) {
                intake.RunIntake();
                Transition(SystemState::kScoring);
            } else {
                intake.Stop();
                Transition(SystemState::kPreparingToScore, "WaitingForPivot");
            }
            break;
        case WantedState::kManualFeed:
            // Explicit override: feed without moving the arm or waiting for it.
            pivot.Stop();
            intake.RunIntake();
            Transition(SystemState::kManualFeeding);
            break;
    }
    Log("/Subsystems/Intake/WantedState", ToString(wantedState));
    Log("/Subsystems/Intake/SystemState", ToString(systemState));
    Log("/Subsystems/Intake/AtGoal", pivot.State().atGoal);
    Log("/Subsystems/Intake/BlockingReason", blockingReason);
}

// Reserve all three together. Release or interrupt cuts power immediately.
wpi::cmd::CommandPtr IntakeSubsystem::RequestStateCommand(WantedState request) {
    return wpi::cmd::StartEnd([this, request] {
        Log("/Subsystems/Intake/Action", std::format("Start {}", ToString(request)));
        Request(request);
    }, [this] {
        Request(WantedState::kIdle);
        Periodic();
    }, {this, &intake, &pivot}).FinallyDo([](bool interrupted) {
        Log("/Subsystems/Intake/Action", std::string_view{interrupted ? "Interrupted" : "Completed"});
    });
}

wpi::cmd::CommandPtr IntakeSubsystem::ScoreWhenReadyCommand() {
    return RequestStateCommand(WantedState::kScore);
}
}  // namespace subsystems