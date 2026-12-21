#include <array>
#include <limits>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/GyroIOSim.hpp"
#include "chargerlib/core/MotorIO.hpp"

using namespace wpi::units::literals;

TEST_CASE("Motor inputs serialize in mechanism units", "[chargerlib][struct]") {
    using Schema = wpi::util::Struct<chargerlib::MotorInputs>;
    STATIC_REQUIRE(Schema::GetSize() == 41);
    CHECK(Schema::GetTypeName() == "ChargerLibMotorInputsV2");
    CHECK(Schema::GetSchema() == "double positionTurns;double velocityTurnsPerSecond;double appliedVolts;double currentAmps;double temperatureCelsius;bool connected");
    std::array<uint8_t, Schema::GetSize()> bytes{};
    Schema::Pack(bytes, {-1.25_tr, 2.5_tps, -3.75_V, 4.5_A, wpi::units::celsius_t{-12.5}, true});
    auto raw = std::span{bytes};
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(0, 8)) == -1.25);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(8, 8)) == 2.5);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(16, 8)) == -3.75);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(24, 8)) == 4.5);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(32, 8)) == -12.5);
    CHECK(raw[40] == 1);
    const auto value = Schema::Unpack(bytes);
    CHECK(value.position == -1.25_tr);
    CHECK(value.velocity == 2.5_tps);
    CHECK(value.appliedVoltage == -3.75_V);
    CHECK(value.currentDraw == 4.5_A);
    CHECK(value.temperature.value() == -12.5);
    CHECK(value.connected);
    Schema::Pack(bytes, {});
    CHECK(raw[40] == 0);
    CHECK_FALSE(Schema::Unpack(bytes).connected);
}

TEST_CASE("Gyro inputs serialize in turns", "[chargerlib][struct]") {
    using Schema = wpi::util::Struct<chargerlib::GyroInputs>;
    STATIC_REQUIRE(Schema::GetSize() == 33);
    CHECK(Schema::GetTypeName() == "ChargerLibGyroInputsV2");
    CHECK(Schema::GetSchema() == "double yawTurns;double pitchTurns;double rollTurns;double yawTurnsPerSecond;bool connected");
    std::array<uint8_t, Schema::GetSize()> bytes{};
    Schema::Pack(bytes, {1.5_tr, -0.25_tr, 0.125_tr, -0.5_tps, true});
    CHECK(bytes[32] == 1);
    CHECK(Schema::Unpack(bytes).connected);
    bytes[32] = 0;
    CHECK_FALSE(Schema::Unpack(bytes).connected);
    auto raw = std::span{bytes};
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(0, 8)) == 1.5);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(8, 8)) == -0.25);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(16, 8)) == 0.125);
    CHECK(wpi::util::UnpackStruct<double>(raw.subspan(24, 8)) == -0.5);
    const auto value = Schema::Unpack(bytes);
    CHECK(value.yaw == 1.5_tr);
    CHECK(value.pitch == -0.25_tr);
    CHECK(value.roll == 0.125_tr);
    CHECK(value.yawRate == -0.5_tps);
}

TEST_CASE("Gyro integrates unwrapped yaw and resets yaw only", "[chargerlib][gyro]") {
    chargerlib::GyroIOSim gyro;
    chargerlib::GyroInputs inputs;
    gyro.SetTilt(0.125_tr, -0.25_tr);
    gyro.SetYawRate(3_tps);
    gyro.Step(0.5_s);
    gyro.UpdateInputs(inputs);
    CHECK(inputs.yaw.value() == Catch::Approx(1.5));
    gyro.SetYawRate(-2_tps);
    gyro.Step(0.25_s);
    gyro.UpdateInputs(inputs);
    CHECK(inputs.yaw.value() == Catch::Approx(1.0));
    gyro.ResetYaw(-2_tr);
    CHECK_THROWS_AS(gyro.Step(-1_s), std::invalid_argument);
    CHECK_THROWS_AS(gyro.Step(wpi::units::second_t{std::numeric_limits<double>::quiet_NaN()}),
                    std::invalid_argument);
    gyro.UpdateInputs(inputs);
    CHECK(inputs.yaw == -2_tr);
    CHECK(inputs.pitch == 0.125_tr);
    CHECK(inputs.roll == -0.25_tr);
    CHECK(inputs.yawRate == -2_tps);
    REQUIRE(inputs.connected);
    gyro.SetConnected(false);
    gyro.Step(0.5_s);
    gyro.UpdateInputs(inputs);
    CHECK_FALSE(inputs.connected);
    CHECK(inputs.yaw == -2_tr);
    gyro.SetConnected(true);
    gyro.UpdateInputs(inputs);
    CHECK(inputs.connected);
    CHECK(inputs.yaw == -3_tr);
}