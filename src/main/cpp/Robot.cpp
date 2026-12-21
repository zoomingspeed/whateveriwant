// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.hpp"
#include "RobotSupport.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>

#include "chargerlib/core/LogHealthMonitor.hpp"
#include "wpi/commands2/CommandScheduler.hpp"
#include "wpi/hardware/bus/CANPort.hpp"
#include "wpi/system/RobotController.hpp"

namespace {
constexpr auto kPowerPort = wpi::CANPort::CAN_S0;
constexpr bool kMonitorRadio = true;
constexpr auto kUsbLogs = "/u/logs";

// Alpha 8 exposes the log directory but not the current filename. Follow the
// SystemCore process's open file across DS renames; never select by timestamp.
std::filesystem::path OpenUsbLog() {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path found;
    for (fs::directory_iterator fd{"/proc/self/fd", ec}; !ec && fd != fs::directory_iterator{};
         fd.increment(ec)) {
        std::error_code readError;
        const auto file = fs::read_symlink(fd->path(), readError);
        if (readError || file.extension() != ".wpilog" ||
            !fs::equivalent(file.parent_path(), kUsbLogs, readError)) continue;
        if (!found.empty() && found != file.filename()) return {};
        found = file.filename();
    }
    return found;
}

void MonitorUsb(std::stop_token stop) {
    chargerlib::LogHealthMonitor health{kUsbLogs};
    while (!stop.stop_requested()) {
        health.Update(OpenUsbLog());
        std::this_thread::sleep_for(std::chrono::seconds{1});
    }
}
}  // namespace

Robot::Robot() : container{batterySim} {
    if (IsSimulation()) {
        driveLoad.emplace(batterySim.Register([this] {
            return robot::DriveSupplyCurrent(container.drivetrain.GetModules());
        }));
    }
    // TelemetryManager owns the PDH and the single BatteryHealthMonitor.
    telemetry.Start(kPowerPort);
    if (IsReal()) {
        if (kMonitorRadio) radio.emplace().Start();
        logWorker = std::jthread{MonitorUsb};
    }
    telemetry.LogConsole(IsSimulation() ? "Team 7174: Desktop Sim started" : "Team 7174: SystemCore started");
}

void Robot::RobotPeriodic() {
    wpi::cmd::CommandScheduler::GetInstance().Run();
    container.PeriodicDiagnostics();
    chargerlib::TelemetryManager::SystemInputs inputs;
    onboardImu.Feed(inputs);
    if (radio) inputs.radio = radio->Latest();
    if (IsSimulation()) {
        // BatterySimManager writes only the loaded voltage. Invert Alpha 8's
        // default BatterySim model, including every registered load exactly once.
        const double volts = wpi::RobotController::GetBatteryVoltage().value();
        if (std::isfinite(volts) && volts > 0 && volts <= 12)
            inputs.totalCurrent = wpi::units::ampere_t{(12 - volts) / 0.020};
    }
    telemetry.Update(inputs);
}

void Robot::SimulationPeriodic() {
    batterySim.Update();
}

void Robot::DisabledInit() {}

void Robot::DisabledPeriodic() {}

void Robot::DisabledExit() {}

void Robot::AutonomousInit() {
    autonomousCommand = container.GetAutonomousCommand();

    if (autonomousCommand) {
        wpi::cmd::CommandScheduler::GetInstance().Schedule(autonomousCommand);
    }
}

void Robot::AutonomousPeriodic() {}

void Robot::AutonomousExit() {}

void Robot::TeleopInit() {
    robot::CancelAuto(autonomousCommand, wpi::cmd::CommandScheduler::GetInstance());
}

void Robot::TeleopPeriodic() {}

void Robot::TeleopExit() {}

void Robot::UtilityInit() {
    wpi::cmd::CommandScheduler::GetInstance().CancelAll();
}

void Robot::UtilityPeriodic() {}

void Robot::UtilityExit() {}

#ifndef RUNNING_WPILIB_TESTS
int main() {
    return wpi::StartRobot<Robot>();
}
#endif
