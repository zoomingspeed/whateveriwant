#pragma once

#include <cmath>
#include <utility>

#include "wpi/units/current.hpp"
#include "chargerlib/core/SwerveInputStream.hpp"

namespace robot {
// PathPlanner uses a no-op when the default name is empty.
inline constexpr char kDefaultAuto[] = "";

// Convert Phoenix's robot-relative measured velocity to the stream's field frame.
inline auto DriverVelocity(chargerlib::SwerveInputStream& stream, double leftY, double leftX,
                           double rightX, const wpi::math::Pose2d& pose,
                           const wpi::math::ChassisVelocities& v) {
    const auto yaw = pose.Rotation();
    return stream.Evaluate(-leftY, -leftX, -rightX, pose,
        {v.vx * yaw.Cos() - v.vy * yaw.Sin(), v.vx * yaw.Sin() + v.vy * yaw.Cos(), v.omega},
        wpi::units::second_t{0.02});
}

template <typename Command, typename Scheduler>
void CancelAuto(Command*& active, Scheduler& scheduler) {
    if (auto* previous = std::exchange(active, nullptr)) scheduler.Cancel(previous);
}

// Read Phoenix's simulation API on the battery thread. Never share a mutable
// status signal or write the battery registry from the swerve notifier.
template <typename Modules>
wpi::units::ampere_t DriveSupplyCurrent(const Modules& modules) {
    wpi::units::ampere_t sum{};
    for (const auto& module : modules) {
        for (auto load : {module->GetDriveMotor().GetSimState().GetSupplyCurrent(),
                          module->GetSteerMotor().GetSimState().GetSupplyCurrent()}) {
            if (std::isfinite(load.value()) && load.value() > 0) sum += load;
        }
    }
    return sum;
}
}  // namespace robot