#include "subsystems/ExampleVisionSubsystem.hpp"

#include <stdexcept>
#include <utility>
#include "wpi/framework/RobotBase.hpp"
#include "SubsystemTelemetry.hpp"
#include "wpi/nt/ntcore_cpp.hpp"

namespace subsystems {
namespace {
using namespace wpi::units::literals;
// EDIT HERE: example bounds only. Use the season's blue-origin field dimensions.
const chargerlib::VisionPoseFilterConfig field{
    .maxX = 17_m, .maxY = 9_m, .allowMegaTag1Fallback = false};

std::string_view ReasonName(chargerlib::VisionRejectReason reason) {
    using enum chargerlib::VisionRejectReason;
    switch (reason) {
        case None: return "None";
        case Disconnected: return "Disconnected";
        case NoTags: return "NoTags";
        case NonFinite: return "NonFinite";
        case InvalidTimestamp: return "InvalidTimestamp";
        case FutureTimestamp: return "FutureTimestamp";
        case StaleTimestamp: return "StaleTimestamp";
        case DuplicateTimestamp: return "DuplicateTimestamp";
        case OutOfOrderTimestamp: return "OutOfOrderTimestamp";
        case OutOfBounds: return "OutOfBounds";
        case ExcessiveYawRate: return "ExcessiveYawRate";
        case InvalidDistance: return "InvalidDistance";
        case TooFarSingleTag: return "TooFarSingleTag";
        case TooFarMultiTag: return "TooFarMultiTag";
        case TagAreaTooSmall: return "TagAreaTooSmall";
        case MissingAmbiguity: return "MissingAmbiguity";
        case HighAmbiguity: return "HighAmbiguity";
        case InsufficientTagsForHeading: return "InsufficientTagsForHeading";
        case MalformedMegaTag2: return "MalformedMegaTag2";
    }
    return "Unknown";
}
}  // namespace

wpi::units::second_t ExampleVisionSubsystem::NtNow() {
    // Alpha 8 NT timestamps are nanoseconds, just like LimelightVisionIO's clock.
    return wpi::units::second_t{static_cast<double>(wpi::nt::Now()) * 1e-9};
}

struct ExampleVisionSubsystem::Camera {
    std::string name, root;
    std::unique_ptr<chargerlib::VisionIO> io;
    chargerlib::LimelightVisionIOSim* sim;
    chargerlib::VisionPoseFilter filter{field};
    chargerlib::StructLogger<chargerlib::VisionInputs> inputsLog{root + "/Inputs"};
    chargerlib::StructLogger<wpi::math::Pose2d> poseLog{root + "/FilteredPose"};

    Camera(std::string label, std::unique_ptr<chargerlib::VisionIO> device,
           chargerlib::LimelightVisionIOSim* model)
        : name{std::move(label)}, root{"/Subsystems/Vision/" + name}, io{std::move(device)}, sim{model} {}
};

ExampleVisionSubsystem::~ExampleVisionSubsystem() = default;

ExampleVisionSubsystem::ExampleVisionSubsystem(Supplier motion, Consumer accept, std::string name)
    : ExampleVisionSubsystem{std::move(motion), std::move(accept), std::vector<CameraConfig>{{name}}} {}

ExampleVisionSubsystem::ExampleVisionSubsystem(Supplier motion, Consumer accept,
        std::vector<CameraConfig> configs, Clock now)
    : readMotion{std::move(motion)}, addPose{std::move(accept)}, clockNow{std::move(now)} {
    if (configs.empty()) throw std::invalid_argument{"Vision requires at least one camera"};
    for (const auto& config : configs) {
        if (wpi::RobotBase::IsReal()) {
            AddCamera(config.name, std::make_unique<chargerlib::LimelightVisionIO>(config.name));
        } else {
            // EDIT HERE: sample blue-origin targets visible from the starting pose.
            const std::vector<chargerlib::VisionTag> tags{
                {1, {2_m, 0.25_m, 0.4_m, {}}}, {2, {2_m, 1_m, 0.4_m, {}}},
                {3, {5_m, 2_m, 0.4_m, {}}}, {4, {5_m, 3_m, 0.4_m, {}}}};
            auto model = std::make_unique<chargerlib::LimelightVisionIOSim>(tags, config.simulation);
            auto* sim = model.get();
            AddCamera(config.name, std::move(model), sim);
        }
    }
}

ExampleVisionSubsystem::ExampleVisionSubsystem(std::unique_ptr<chargerlib::VisionIO> camera,
        Supplier motion, Consumer accept, Clock now, std::string name)
    : readMotion{std::move(motion)}, addPose{std::move(accept)}, clockNow{std::move(now)} {
    AddCamera(std::move(name), std::move(camera));
}

void ExampleVisionSubsystem::AddCamera(std::string name, std::unique_ptr<chargerlib::VisionIO> io,
                                       chargerlib::LimelightVisionIOSim* sim) {
    if (!io || !readMotion || !addPose || !clockNow || name.empty() || name.contains('/')) {
        throw std::invalid_argument{"Vision needs a named camera, motion, pose consumer and clock"};
    }
    for (const auto& camera : cameras) {
        if (camera->name == name) throw std::invalid_argument{"Duplicate camera"};
    }
    cameras.push_back(std::make_unique<Camera>(std::move(name), std::move(io), sim));
    robot::RegisterSubsystemTelemetry(cameras.back()->root);
}

bool ExampleVisionSubsystem::DisconnectAlert(std::size_t index) const {
    return alerts.IsActive(cameras.at(index)->name);
}

void ExampleVisionSubsystem::Periodic() {
    using wpi::telemetry::Log;
    const auto motion = readMotion();
    const auto now = clockNow();
    const wpi::units::turn_t yaw{motion.pose.Rotation().Radians()};
    for (const auto& camera : cameras) {
        if (camera->sim) camera->sim->Update(motion.pose, now);
        camera->io->SetRobotOrientation(yaw, motion.yawRate);
        chargerlib::VisionInputs inputs;
        camera->io->UpdateInputs(inputs);
        alerts.Update(camera->name, inputs.connected);
        const auto result = camera->filter.Evaluate(inputs, motion.yawRate,
            chargerlib::VisionFilterMode::EnabledTracking, now);
        camera->inputsLog.Log(inputs);
        Log(camera->root + "/YawTurns", yaw.value());
        Log(camera->root + "/YawTurnsPerSecond", motion.yawRate.value());
        Log(camera->root + "/Connected", inputs.connected);
        Log(camera->root + "/TagCount", inputs.megaTag2.tagCount);
        Log(camera->root + "/Accepted", result.measurement.has_value());
        Log(camera->root + "/RejectionReason", ReasonName(result.reason));
        // Leave the last good pose on the field rather than drawing a fake origin.
        if (!result.measurement) continue;
        const auto& m = *result.measurement;
        camera->poseLog.Log(m.pose);
        Log(camera->root + "/CaptureSeconds", m.timestamp.value());
        Log(camera->root + "/XYStdDevMeters", m.xyStdDev);
        Log(camera->root + "/ThetaStdDevRadians", m.thetaStdDev);
        addPose(m.pose, m.timestamp, {m.xyStdDev, m.xyStdDev, m.thetaStdDev});
    }
}
}  // namespace subsystems
