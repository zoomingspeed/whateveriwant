#include "subsystems/ExampleSuperstructureSubsystem.hpp"

#include <format>
#include "SubsystemTelemetry.hpp"
#include "wpi/commands2/Commands.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace subsystems {
using wpi::telemetry::Log;

ExampleSuperstructureSubsystem::ExampleSuperstructureSubsystem(
        ExampleIntakeSubsystem& roller, ExamplePivotSubsystem& arm) : intake{roller}, pivot{arm} {
    robot::RegisterSubsystemTelemetry("/Subsystems/Superstructure");
}

std::string_view ExampleSuperstructureSubsystem::ToString(WantedState value) {
    switch (value) {
        case WantedState::kIdle: return "Idle";
        case WantedState::kIntake: return "Intake";
        case WantedState::kScore: return "Score";
        case WantedState::kManualFeed: return "ManualFeed";
    }
    return "Unknown";
}

std::string_view ExampleSuperstructureSubsystem::ToString(SystemState value) {
    switch (value) {
        case SystemState::kIdle: return "Idle";
        case SystemState::kIntaking: return "Intaking";
        case SystemState::kPreparingToScore: return "PreparingToScore";
        case SystemState::kScoring: return "Scoring";
        case SystemState::kManualFeeding: return "ManualFeeding";
    }
    return "Unknown";
}

void ExampleSuperstructureSubsystem::Request(WantedState request) {
    if (wpi::RobotState::IsDisabled()) request = WantedState::kIdle;
    if (request == wantedState) return;
    Log("/Subsystems/Superstructure/WantedTransition",
        std::format("{} -> {}", ToString(wantedState), ToString(request)));
    wantedState = request;
}

void ExampleSuperstructureSubsystem::Transition(SystemState next, std::string_view reason) {
    if (next != systemState) {
        Log("/Subsystems/Superstructure/SystemTransition",
            std::format("{} -> {}", ToString(systemState), ToString(next)));
    }
    systemState = next;
    blockingReason = reason;
}

void ExampleSuperstructureSubsystem::Periodic() {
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
            pivot.SetGoal(ExamplePivotSubsystem::stowAngle);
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
    Log("/Subsystems/Superstructure/WantedState", ToString(wantedState));
    Log("/Subsystems/Superstructure/SystemState", ToString(systemState));
    Log("/Subsystems/Superstructure/AtGoal", pivot.State().atGoal);
    Log("/Subsystems/Superstructure/BlockingReason", blockingReason);
}

// Reserve all three together. Release or interrupt cuts power immediately.
wpi::cmd::CommandPtr ExampleSuperstructureSubsystem::RequestStateCommand(WantedState request) {
    return wpi::cmd::StartEnd([this, request] {
        Log("/Subsystems/Superstructure/Action", std::format("Start {}", ToString(request)));
        Request(request);
    }, [this] {
        Request(WantedState::kIdle);
        Periodic();
    }, {this, &intake, &pivot}).FinallyDo([](bool interrupted) {
        Log("/Subsystems/Superstructure/Action", std::string_view{interrupted ? "Interrupted" : "Completed"});
    });
}

wpi::cmd::CommandPtr ExampleSuperstructureSubsystem::ScoreWhenReadyCommand() {
    return RequestStateCommand(WantedState::kScore);
}
}  // namespace subsystems