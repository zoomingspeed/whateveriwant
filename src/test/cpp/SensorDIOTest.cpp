#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/DigitalSensorIO.hpp"
#include "wpi/simulation/DIOSim.hpp"
#include "wpi/simulation/DutyCycleEncoderSim.hpp"
#include "wpi/simulation/SimHooks.hpp"

using namespace wpi::units::literals;

TEST_CASE("Digital DIO reports logical polarity", "[chargerlib][dio]") {
    for (bool inverted : {false, true}) {
        chargerlib::DigitalSensorIODIO sensor{0, inverted};
        wpi::sim::DIOSim pin{0};
        chargerlib::DigitalSensorInputs sample;
        for (bool raw : {false, true}) {
            pin.SetValue(raw);
            sensor.UpdateInputs(sample);
            CHECK(sample.connected);
            CHECK(sample.triggered == (raw != inverted));
        }
    }
}

TEST_CASE("Duty cycle velocity follows shortest displacement and resets after gaps", "[chargerlib][dio]") {
    struct PausedTime {
        PausedTime() { wpi::sim::PauseTiming(); }
        ~PausedTime() { wpi::sim::ResumeTiming(); }
    } time;
    chargerlib::DutyCycleAbsoluteEncoderIO sensor{1, 0.25_tr, true};
    wpi::sim::DutyCycleEncoderSim pin{1};
    chargerlib::AbsoluteEncoderInputs sample;
    pin.SetConnected(true);
    pin.Set(0.27);
    sensor.UpdateInputs(sample);
    CHECK(sample.connected);
    CHECK(sample.absolutePosition.value() == Catch::Approx(0.98));
    CHECK(sample.velocity == 0_tps);
    wpi::sim::StepTiming(20_ms);
    pin.Set(0.23);
    sensor.UpdateInputs(sample);
    CHECK(sample.absolutePosition.value() == Catch::Approx(0.02));
    CHECK(sample.velocity.value() == Catch::Approx(2));
    wpi::sim::StepTiming(20_ms);
    pin.Set(0.27);
    sensor.UpdateInputs(sample);
    CHECK(sample.velocity.value() == Catch::Approx(-2));
    wpi::sim::StepTiming(20_ms);
    sensor.UpdateInputs(sample);
    CHECK(sample.velocity == 0_tps);
    pin.Set(0.5);
    sensor.UpdateInputs(sample);
    CHECK(sample.velocity == 0_tps);
    wpi::sim::StepTiming(101_ms);
    pin.Set(0.75);
    sensor.UpdateInputs(sample);
    CHECK(sample.velocity == 0_tps);
    pin.SetConnected(false);
    sensor.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
    CHECK(sample.absolutePosition == 0.5_tr);
    pin.SetConnected(true);
    pin.Set(0.8);
    wpi::sim::StepTiming(20_ms);
    sensor.UpdateInputs(sample);
    CHECK(sample.connected);
    CHECK(sample.velocity == 0_tps);
}