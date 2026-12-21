#pragma once

#include <memory>
#include <string_view>
#include <vector>

#include "wpi/backend/DataLogTelemetryBackend.hpp"
#include "wpi/backend/NetworkTablesTelemetryBackend.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/telemetry/MultiTelemetryBackend.hpp"
#include "wpi/telemetry/Telemetry.hpp"
#include "wpi/telemetry/TelemetryRegistry.hpp"

namespace robot {
// Keep the same absolute paths live and in the saved log, without a /Telemetry prefix.
inline void RegisterSubsystemTelemetry(std::string_view root) {
    using namespace wpi::telemetry;
    std::vector<std::shared_ptr<TelemetryBackend>> sinks{
        std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(
            wpi::nt::NetworkTableInstance::GetDefault(), ""),
        std::make_shared<wpi::backend::DataLogTelemetryBackend>(wpi::DataLogManager::GetLog(), "")};
    TelemetryRegistry::RegisterBackend(root, std::make_shared<MultiTelemetryBackend>(std::move(sinks)));
}
}  // namespace robot