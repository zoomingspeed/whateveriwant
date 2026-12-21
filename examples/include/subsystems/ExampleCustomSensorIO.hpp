#pragma once

// Starter 3: IO means input/output. This example reads a two-switch part
// detector. Only Real needs to know how the device is wired.
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

#include "chargerlib/core/StructLogger.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace example_sensor {
// EDIT HERE: one snapshot of everything the robot needs from your device.
struct Inputs {
    bool entryBlocked = false;
    bool exitBlocked = false;
};
}  // namespace example_sensor

// WPILib needs a recipe to turn the snapshot into bytes and back. Keep this
// outside the namespace and BEFORE the first StructLogger<Inputs> below.
template <>
struct wpi::util::Struct<example_sensor::Inputs> {
    // EDIT HERE: give each new format a unique name. Match the field order in
    // the schema, Pack and Unpack. Each bool takes one byte on the wire.
    static constexpr std::string_view GetTypeName() { return "ExampleGateInputs"; }
    static constexpr std::size_t GetSize() { return 2; }
    static constexpr std::string_view GetSchema() { return "bool entryBlocked;bool exitBlocked"; }
    static void Pack(std::span<std::uint8_t> bytes, const example_sensor::Inputs& value) {
        wpi::util::PackStruct(bytes.subspan<0, 1>(), value.entryBlocked);
        wpi::util::PackStruct(bytes.subspan<1, 1>(), value.exitBlocked);
    }
    static example_sensor::Inputs Unpack(std::span<const std::uint8_t> bytes) {
        return {wpi::util::UnpackStruct<bool>(bytes.subspan<0, 1>()),
                wpi::util::UnpackStruct<bool>(bytes.subspan<1, 1>())};
    }
};

namespace example_sensor {
// Both devices promise to fill the same snapshot, so the robot code below
// doesn't need separate versions for practice on a laptop and on the robot.
struct IO {
    virtual ~IO() = default;
    virtual void UpdateInputs(Inputs& out) const = 0;
};

class ExampleCustomSensorIO final : public wpi::cmd::SubsystemBase {
public:
    ExampleCustomSensorIO();
    void SetSimInputs(Inputs value);
    void Periodic() override;
    const Inputs& GetInputs() const { return inputs; }
private:
    std::unique_ptr<IO> device;
    Inputs inputs;
    // EDIT HERE: choose a different folder for each device. Keep the leading /.
    chargerlib::StructLogger<Inputs> logger{"/Subsystems/Gate/Inputs"};
};
}  // namespace example_sensor
