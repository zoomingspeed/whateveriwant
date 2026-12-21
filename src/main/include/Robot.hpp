// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <optional>
#include <thread>

#include "RobotContainer.hpp"

#include "chargerlib/core/BatterySimManager.hpp"
#include "chargerlib/core/RadioStatusPoller.hpp"
#include "chargerlib/core/SystemCoreGyroIO.hpp"
#include "chargerlib/core/TelemetryManager.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/framework/TimedRobot.hpp"

class Robot : public wpi::TimedRobot {
public:
    Robot();
    void RobotPeriodic() override;
    void SimulationPeriodic() override;
    void DisabledInit() override;
    void DisabledPeriodic() override;
    void DisabledExit() override;
    void AutonomousInit() override;
    void AutonomousPeriodic() override;
    void AutonomousExit() override;
    void TeleopInit() override;
    void TeleopPeriodic() override;
    void TeleopExit() override;
    void UtilityInit() override;
    void UtilityPeriodic() override;
    void UtilityExit() override;

private:
    wpi::cmd::Command *autonomousCommand = nullptr;
    chargerlib::BatterySimManager batterySim; // Outlives all loads in the container.
    chargerlib::TelemetryManager telemetry;
    chargerlib::SystemCoreGyroIO onboardImu;
    RobotContainer container;

    // Destroy the callback before its borrowed drivetrain.
    std::optional<chargerlib::BatterySimManager::Registration> driveLoad;
    std::optional<chargerlib::RadioStatusPoller> radio;
    std::jthread logWorker;
};
