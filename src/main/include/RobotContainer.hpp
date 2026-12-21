// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>
#include "chargerlib/core/BatterySimManager.hpp"
#include "chargerlib/core/LoggedAutoChooser.hpp"
#include "chargerlib/core/SwerveInputStream.hpp"
#include "chargerlib/swerve/SwerveDiagnostics.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/button/CommandXboxController.hpp"
#include "subsystems/CommandSwerveDrivetrain.hpp"
#include "SwerveTelemetry.hpp"
#include "subsystems/ShooterSubsystem.hpp"
#include "subsystems/IntakeSubsystem.hpp"

class RobotContainer {
private:
    wpi::units::meters_per_second_t MaxSpeed = 1.0 * TunerConstants::kSpeedAt12Volts; // kSpeedAt12Volts desired top speed
    wpi::units::radians_per_second_t MaxAngularRate = 0.75_tps; // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    chargerlib::SwerveInputStream driveInput;
    swerve::requests::FieldCentric drive = swerve::requests::FieldCentric{}
        .WithDriveRequestType(swerve::DriveRequestType::OpenLoopVoltage); // Use open-loop control for drive motors
    swerve::requests::SwerveDriveBrake brake{};
    swerve::requests::PointWheelsAt point{};
    swerve::requests::RobotCentric forwardStraight = swerve::requests::RobotCentric{}
        .WithDriveRequestType(swerve::DriveRequestType::OpenLoopVoltage);

    /* Note: This must be constructed before the drivetrain, otherwise we need to
     *       define a destructor to un-register the telemetry from the drivetrain */
    SwerveTelemetry logger{MaxSpeed};

    wpi::cmd::CommandXboxController joystick{0};

public:
    subsystems::CommandSwerveDrivetrain drivetrain{TunerConstants::CreateDrivetrain()};
    

private:
    chargerlib::BatterySimManager& batterySim;
    chargerlib::SwerveSkidDetector skid;
    chargerlib::CollisionDetector impact{chargerlib::HorizontalJerk{250}, 100_ms};
    chargerlib::SwerveDiagnosticsLogger diagnostics;
    wpi::units::second_t lastAcceleration{};
    // Declare subsystems here, e.g. subsystems::ExampleIntakeSubsystem intake{batterySim};
    subsystems::IntakeRollerSubsystem intakeSubsystemRoller{batterySim}; 
    subsystems::IntakeDeploySubsystem intakeSubsystemArm{batterySim}; 
    subsystems::IntakeSubsystem intakeSubsystem{intakeSubsystemRoller, intakeSubsystemArm};
    subsystems::ShooterSubsystem shooterSubsystem{batterySim};

    /* Path follower */
    std::map<std::string, std::unique_ptr<wpi::cmd::Command>> autos;
    chargerlib::LoggedAutoChooser autoChooser;
    std::vector<std::string> LoadAutos();

public:
    explicit RobotContainer(chargerlib::BatterySimManager& batterySim);
    void PeriodicDiagnostics();

    wpi::cmd::Command *GetAutonomousCommand();

private:
    void ConfigureBindings();
};
