#pragma once

#include <memory>
#include <vector>
#include "chargerlib/core/Robot3DPoseLogger.hpp"

namespace robot {
// Scheduler thread only. The two array topics have one publisher; component
// indices follow subsystem construction order. Publish after all have sampled.
class RobotComponent {
    using Pose = wpi::math::Pose3d;
    struct Frame {
        chargerlib::Robot3DPoseLogger logger;
        std::vector<RobotComponent*> members;
        std::vector<Pose> measured, targets;
    };
    inline static std::weak_ptr<Frame> current;
    std::shared_ptr<Frame> frame = current.lock();
    Pose measured{}, target{};
    bool ready = false;
public:
    RobotComponent() {
        if (!frame) current = frame = std::make_shared<Frame>();
        frame->members.push_back(this);
    }
    RobotComponent(const RobotComponent&) = delete;
    RobotComponent& operator=(const RobotComponent&) = delete;
    ~RobotComponent() { std::erase(frame->members, this); }

    void Log(Pose actual, Pose reference) {
        measured = actual;
        target = reference;
        ready = true;
        for (auto* part : frame->members) if (!part->ready) return;
        frame->measured.clear();
        frame->targets.clear();
        for (auto* part : frame->members) {
            frame->measured.push_back(part->measured);
            frame->targets.push_back(part->target);
            part->ready = false;
        }
        frame->logger.Log(frame->measured, frame->targets);
    }
};
}  // namespace robot