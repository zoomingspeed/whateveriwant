#include "subsystems/ExampleCustomSensorIO.hpp"

#include "wpi/framework/RobotBase.hpp"
#include "wpi/hardware/discrete/DigitalInput.hpp"

namespace example_sensor {
class Real final : public IO {
public:
    void UpdateInputs(Inputs& out) const override {
        // EDIT HERE: replace with your device reads. These switches read false
        // when blocked, so ! turns each reading into a positive answer.
        out = {!entry.Get(), !exitSwitch.Get()};
    }
private:
    wpi::DigitalInput entry{0}, exitSwitch{1}; // EDIT HERE: digital ports, not CAN IDs
};

class Sim final : public IO {
public:
    // Tests control the pretend switches without opening any hardware ports.
    void Set(Inputs value) { sample = value; }
    void UpdateInputs(Inputs& out) const override { out = sample; }
private:
    Inputs sample;
};

ExampleCustomSensorIO::ExampleCustomSensorIO() {
    if (wpi::RobotBase::IsReal()) device = std::make_unique<Real>();
    else device = std::make_unique<Sim>();
}

void ExampleCustomSensorIO::SetSimInputs(Inputs value) {
    if (!wpi::RobotBase::IsReal()) static_cast<Sim&>(*device).Set(value);
}

void ExampleCustomSensorIO::Periodic() {
    device->UpdateInputs(inputs); // Read once so decisions and logs agree.
    logger.Log(inputs); // Sends this snapshot to NetworkTables and the log file.
}
}  // namespace example_sensor
