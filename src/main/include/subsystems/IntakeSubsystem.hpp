#pragma once

// Starter 4: buttons ask for an outcome. Only this class decides when it's safe.
#include <string_view>
#include "subsystems/IntakeRollerSubsystem.hpp"
#include "subsystems/IntakeDeploySubsystem.hpp"

namespace subsystems {
class IntakeSubsystem final : public wpi::cmd::SubsystemBase {
public:
    // EDIT HERE: add a request, then the steps needed to carry it out.
    enum class WantedState { kIdle, kIntake, kScore, kManualFeed };
    enum class SystemState { kIdle, kIntaking, kPreparingToScore, kScoring, kManualFeeding };
    static std::string_view ToString(WantedState value);
    static std::string_view ToString(SystemState value);

    IntakeSubsystem(IntakeRollerSubsystem& roller, IntakeDeploySubsystem& arm);
    void Periodic() override;
    wpi::cmd::CommandPtr RequestStateCommand(WantedState request);
    wpi::cmd::CommandPtr ScoreWhenReadyCommand();

    WantedState Wanted() const { return wantedState; }
    SystemState State() const { return systemState; }
    std::string_view BlockingReason() const { return blockingReason; }

private:
    void Request(WantedState request);
    void Transition(SystemState next, std::string_view reason = "None");
    IntakeRollerSubsystem& intake;
    IntakeDeploySubsystem& pivot;
    WantedState wantedState = WantedState::kIdle;
    SystemState systemState = SystemState::kIdle;
    std::string_view blockingReason = "None";
};
}  // namespace subsystems