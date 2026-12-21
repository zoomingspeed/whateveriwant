#pragma once

// Starter 5: one independent filter per camera. No drivetrain hardware belongs here.
#include <array>
#include <vector>
#include "chargerlib/core/LimelightVisionIOSim.hpp"
#include <functional>
#include <memory>
#include <string>
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/core/VisionPoseFilter.hpp"
#include "wpi/commands2/SubsystemBase.hpp"

namespace subsystems {
class ExampleVisionSubsystem final : public wpi::cmd::SubsystemBase {
public:
    struct Motion {
        wpi::math::Pose2d pose;
        wpi::units::turns_per_second_t yawRate;
    };
    using Supplier = std::function<Motion()>;
    using Consumer = std::function<void(const wpi::math::Pose2d&, wpi::units::second_t,
                                        const std::array<double, 3>&)>;
    using Clock = std::function<wpi::units::second_t()>;
    static wpi::units::second_t NtNow();
    static constexpr auto cameraName = "limelight-front"; // EDIT HERE: match the NT table.

    struct CameraConfig {
        std::string name;
        chargerlib::CameraSimConfig simulation{};
    };
    ExampleVisionSubsystem(Supplier motion, Consumer accept, std::vector<CameraConfig> configs,
                           Clock now = NtNow);
    ~ExampleVisionSubsystem() override;

    // RobotContainer: declare after drivetrain. Preserve image age in Phoenix time.
    // using Vision = subsystems::ExampleVisionSubsystem;
    // Vision vision{[this] { auto s = drivetrain.GetState(); return Vision::Motion{s.Pose, s.Velocity.omega}; },
    //     [this](auto pose, auto time, auto noise) {
    //         auto age = Vision::NtNow() - time;
    //         drivetrain.AddVisionMeasurement(pose, ctre::phoenix6::utils::GetCurrentTime() - age, noise); }};
    ExampleVisionSubsystem(Supplier motion, Consumer accept, std::string name = cameraName);
    ExampleVisionSubsystem(std::unique_ptr<chargerlib::VisionIO> camera, Supplier motion,
                           Consumer accept, Clock now = NtNow, std::string name = cameraName);
    void Periodic() override;
    bool DisconnectAlert(std::size_t index = 0) const;

private:
    struct Camera;
    void AddCamera(std::string name, std::unique_ptr<chargerlib::VisionIO> io,
                   chargerlib::LimelightVisionIOSim* sim = nullptr);
    Supplier readMotion;
    Consumer addPose;
    Clock clockNow;
    chargerlib::ConnectionAlertMonitor alerts;
    std::vector<std::unique_ptr<Camera>> cameras;
};
}  // namespace subsystems
