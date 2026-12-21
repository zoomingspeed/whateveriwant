// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.hpp"
#include "RobotSupport.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include "wpi/framework/RobotBase.hpp"
#include "wpi/driverstation/RobotState.hpp"

#include "wpi/commands2/button/RobotModeTriggers.hpp"
#include "wpi/commands2/Commands.hpp"
#include "wpi/tunables/Tunables.hpp"
#include "pathplanner/lib/auto/AutoBuilder.h"
#include "pathplanner/lib/commands/PathPlannerAuto.h"

std::vector<std::string> RobotContainer::LoadAutos()
{
    // Construct once after drivetrain configuration. The scheduler borrows these commands.
    std::vector<std::string> names{"None"};
    for (const auto& name : pathplanner::AutoBuilder::getAllAutoNames()) {
        if (name.empty() || name == names.front() || autos.contains(name)) continue;
        autos.emplace(name, std::make_unique<pathplanner::PathPlannerAuto>(name));
        names.push_back(name);
    }
    return names;
}

namespace {
wpi::math::Translation2d Offset(const auto& module) {
    return wpi::math::Translation2d{module.LocationX, module.LocationY};
}
}  // namespace

RobotContainer::RobotContainer(chargerlib::BatterySimManager& battery)
    : batterySim{battery},
      skid{{Offset(TunerConstants::FrontLeft), Offset(TunerConstants::FrontRight),
            Offset(TunerConstants::BackLeft), Offset(TunerConstants::BackRight)}},
      autoChooser{LoadAutos()}
{
    if (autos.contains(robot::kDefaultAuto)) autoChooser.SetDefault(robot::kDefaultAuto);
    wpi::tunables::Publish("Auto Mode", autoChooser.Tunable());

    ConfigureBindings();
}

void RobotContainer::PeriodicDiagnostics() {
    const auto state = drivetrain.GetState();
    std::array<wpi::math::SwerveModuleVelocity, 4> wheels{};
    if (state.ModuleVelocities.size() == wheels.size())
        std::ranges::copy(state.ModuleVelocities, wheels.begin());
    diagnostics.Log(skid.Update(wheels, state.Velocity.omega));

    if (wpi::RobotBase::IsReal() && !wpi::RobotState::IsDisabled()) {
        auto& pigeon = drivetrain.GetPigeon2();
        auto& x = pigeon.GetAccelerationX(false);
        auto& y = pigeon.GetAccelerationY(false);
        using Signals = ctre::phoenix6::BaseStatusSignal;
        const auto fresh = [](const auto& signal) {
            const auto& stamp = signal.GetTimestamp();
            const auto age = stamp.GetLatency();
            return stamp.IsValid() && age >= 0_s && age <= 100_ms &&
                   std::isfinite(signal.GetValue().value());
        };
        if (Signals::RefreshAll(false, x, y).IsOK() && Signals::IsAllGood(x, y) && fresh(x) && fresh(y)) {
            const auto time = std::min(x.GetTimestamp().GetTime(), y.GetTimestamp().GetTime());
            const auto dt = time - lastAcceleration;
            if (dt == 0_s) return; // No new frame; retain the previous published sample.
            if (dt < 0_s || dt > 100_ms) impact.Reset();
            lastAcceleration = time;
            diagnostics.Log(impact.Update(x.GetValue(), y.GetValue(), dt > 0_s ? dt : 0.02_s));
            return;
        }
    }
    lastAcceleration = 0_s;
    impact.Reset();
    diagnostics.Log(chargerlib::CollisionResult{});
}

void RobotContainer::ConfigureBindings()
{
    // Note that X is defined as forward according to WPILib convention,
    // and Y is defined as to the left according to WPILib convention.
    driveInput.Deadband(0.10).Scale(MaxSpeed, MaxAngularRate);
    drivetrain.SetDefaultCommand(
        // Drivetrain will execute this command periodically
        drivetrain.ApplyRequest([this]() -> auto&& {
            if (!wpi::RobotState::IsTeleop()) {
                return drive.WithVelocityX(0_mps).WithVelocityY(0_mps).WithRotationalRate(0_tps);
            }
            const auto state = drivetrain.GetState();
            const auto command = robot::DriverVelocity(driveInput, joystick.GetLeftY(), joystick.GetLeftX(),
                joystick.GetRightX(), state.Pose, state.Velocity);
            return drive.WithVelocityX(command.vx).WithVelocityY(command.vy).WithRotationalRate(command.omega);
        })
    );

    // Idle while the robot is disabled. This ensures the configured
    // neutral mode is applied to the drive motors while disabled.
    wpi::cmd::RobotModeTriggers::Disabled().WhileTrue(
        drivetrain.ApplyRequest([] {
            return swerve::requests::Idle{};
        }).IgnoringDisable(true)
    );

    auto teleop = wpi::cmd::RobotModeTriggers::Teleop();
    // Optional target lock while held (leave the default drive command scheduled):
    // (teleop && joystick.RightBumper()).WhileTrue(wpi::cmd::StartEnd([this] { driveInput.AimAt(wpi::math::Translation2d{5_m, 2_m}); }, [this] { driveInput.AimAt(std::nullopt); }));
    (teleop && joystick.A()).WhileTrue(drivetrain.ApplyRequest([this]() -> auto&& { return brake; }));
    (teleop && joystick.B()).WhileTrue(drivetrain.ApplyRequest([this]() -> auto&& {
        return point.WithModuleDirection(wpi::math::Rotation2d{-joystick.GetLeftY(), -joystick.GetLeftX()});
    }));

    (teleop && joystick.DpadUp()).WhileTrue(
        drivetrain.ApplyRequest([this]() -> auto&& {
            return forwardStraight.WithVelocityX(0.5_mps).WithVelocityY(0_mps);
        })
    );
    (teleop && joystick.DpadDown()).WhileTrue(
        drivetrain.ApplyRequest([this]() -> auto&& {
            return forwardStraight.WithVelocityX(-0.5_mps).WithVelocityY(0_mps);
        })
    );

    (teleop && joystick.RightBumper()).WhileTrue(intakeSubsystem.ScoreWhenReadyCommand());

    // Run SysId routines when holding back (view)/start (menu) and X/Y.
    // Note that each routine should be run exactly once in a single log.
    (teleop && joystick.View() && joystick.Y()).WhileTrue(drivetrain.SysIdDynamic(wpi::cmd::sysid::Direction::FORWARD));
    (teleop && joystick.View() && joystick.X()).WhileTrue(drivetrain.SysIdDynamic(wpi::cmd::sysid::Direction::REVERSE));
    (teleop && joystick.Menu() && joystick.Y()).WhileTrue(drivetrain.SysIdQuasistatic(wpi::cmd::sysid::Direction::FORWARD));
    (teleop && joystick.Menu() && joystick.X()).WhileTrue(drivetrain.SysIdQuasistatic(wpi::cmd::sysid::Direction::REVERSE));

    // reset the field-centric heading on left bumper press
    (teleop && joystick.LeftBumper()).OnTrue(drivetrain.RunOnce([this] { drivetrain.SeedFieldCentric(); }));

    drivetrain.RegisterTelemetry([this](auto const &state) { logger.Telemeterize(state); });
}

wpi::cmd::Command *RobotContainer::GetAutonomousCommand()
{
    const auto selected = autos.find(autoChooser.GetSelected());
    return selected == autos.end() ? nullptr : selected->second.get();
}
