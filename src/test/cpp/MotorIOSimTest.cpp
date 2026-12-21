#include <limits>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/core/ArmMotorIOSim.hpp"
#include "chargerlib/core/ElevatorMotorIOSim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"

using namespace wpi::units::literals;

namespace {
struct FixedSupply {
    wpi::units::volt_t previous = wpi::sim::RoboRioSim::GetVInVoltage();
    explicit FixedSupply(wpi::units::volt_t voltage) { wpi::sim::RoboRioSim::SetVInVoltage(voltage); }
    ~FixedSupply() { wpi::sim::RoboRioSim::SetVInVoltage(previous); }
};

chargerlib::MotorInputs Read(const chargerlib::MotorIO& motor) {
    chargerlib::MotorInputs inputs;
    motor.UpdateInputs(inputs);
    return inputs;
}

void Advance(chargerlib::MotorIOSim& motor, int ticks) {
    for (int i = 0; i < ticks; ++i) {
        motor.Step(20_ms);
    }
}
}  // namespace

TEST_CASE("Gravity plants fall, saturate at both stops and register live battery loads") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    auto model = wpi::math::DCMotor::KrakenX60();
    chargerlib::MotorConfig config{.gearRatio = 8};
    auto exercise = [&](auto& plant) {
        const auto start = Read(plant).position;
        plant.Step(20_ms);
        CHECK(Read(plant).position < start);
        for (int i = 0; i < 500 && !plant.AtMinLimit(); ++i) plant.Step(20_ms);
        REQUIRE(plant.AtMinLimit());
        plant.SetVoltage(12_V);
        plant.Step(20_ms);
        CHECK(Read(plant).currentDraw > 0_A);
        battery.Update();
        CHECK(wpi::sim::RoboRioSim::GetVInVoltage() < 12_V);
        for (int i = 0; i < 300 && !plant.AtMaxLimit(); ++i) plant.Step(20_ms);
        REQUIRE(plant.AtMaxLimit());
        plant.SetPosition(Read(plant).position + 0.1_tr);
        plant.Step(20_ms);
        const auto before = Read(plant).appliedVoltage;
        config.position.kP *= 5;
        plant.UpdateGains(config.position, config.velocity);
        plant.Step(20_ms);
        CHECK(Read(plant).appliedVoltage > before);
        plant.SetVelocity(-1_tps);
        plant.Step(20_ms);
        CHECK(Read(plant).velocity < 0_tps);
        config.velocity.kS = wpi::units::volt_t{NAN};
        CHECK_THROWS(plant.UpdateGains(config.position, config.velocity));
        CHECK(Read(plant).appliedVoltage == 0_V);
        CHECK_THROWS(plant.SetVoltage(wpi::units::volt_t{INFINITY}));
        CHECK_THROWS(plant.Step(0_s));
        plant.Step(20_ms);
        CHECK(Read(plant).currentDraw == 0_A);
    };
    SECTION("arm") {
        chargerlib::ArmMotorIOSim arm{model, {1_kg, 0.4_m, -0.1_tr, 0.1_tr, 0_tr}, config, battery};
        exercise(arm);
    }
    SECTION("elevator") {
        chargerlib::ElevatorMotorIOSim lift{model, {4_kg, 0.04_m, 0_m, 1_m, 0.5_m}, config, battery};
        exercise(lift);
    }
    SECTION("no gravity and invalid dimensions") {
        chargerlib::ArmMotorIOSim arm{model, {1_kg, 0.4_m, -0.1_tr, 0.1_tr, 0_tr, false}, config, battery};
        arm.Step(20_ms);
        CHECK(Read(arm).position == 0_tr);
        CHECK_THROWS((chargerlib::ElevatorMotorIOSim{model, {1_kg, 0_m, 0_m, 1_m, 0_m}, config, battery}));
        CHECK_THROWS((chargerlib::ArmMotorIOSim{model, {1_kg, 1_m, 0_tr, 1_tr, 2_tr}, config, battery}));
    }
}

TEST_CASE("Motor closes position and velocity loops in mechanism units", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    const auto model = wpi::math::DCMotor::KrakenX60();
    chargerlib::MotorConfig config{.gearRatio = 10.0};
    config.velocity.kV = model.Voltage({}, 10_tps) / 1_tps;
    chargerlib::MotorIOSim motor{model, 0.01_kg_sq_m, config, battery};
    CHECK(Read(motor).position == 0_tr);
    CHECK(Read(motor).velocity == 0_tps);
    motor.SetPosition(2_tr);
    Advance(motor, 250);
    CHECK(Read(motor).position.value() == Catch::Approx(2.0).margin(0.02));
    CHECK(Read(motor).velocity.value() == Catch::Approx(0.0).margin(0.02));
    motor.SetVelocity(3_tps);
    Advance(motor, 100);
    CHECK(Read(motor).velocity.value() == Catch::Approx(3.0).margin(0.05));
    motor.SetVelocity(-2_tps);
    Advance(motor, 100);
    CHECK(Read(motor).velocity.value() == Catch::Approx(-2.0).margin(0.05));
    const auto snapshot = Read(motor);
    CHECK(Read(motor).position == snapshot.position);
    CHECK(Read(motor).velocity == snapshot.velocity);
}

TEST_CASE("Motor clamps voltage and disables output", "[chargerlib][motor]") {
    FixedSupply supply{5_V};
    chargerlib::BatterySimManager battery;
    chargerlib::MotorIOSim motor{wpi::math::DCMotor::Falcon500(), 0.01_kg_sq_m,
        {.gearRatio = 8.0, .supplyCurrentLimit = 200_A, .statorCurrentLimit = 200_A}, battery};
    motor.SetVoltage(12_V);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage == 5_V);
    CHECK(Read(motor).velocity > 0_tps);
    motor.SetVoltage(-12_V);
    Advance(motor, 20);
    CHECK(Read(motor).appliedVoltage == -5_V);
    CHECK(Read(motor).velocity < 0_tps);
    motor.Disable();
    CHECK(Read(motor).appliedVoltage == 0_V);
    motor.Step(20_ms);
    CHECK(Read(motor).currentDraw == 0_A);
    CHECK_THROWS_AS(motor.Step(0_s), std::invalid_argument);
    motor.SetVoltage(3_V);
    motor.Step(20_ms);
    CHECK_THROWS_AS(motor.SetVelocity(wpi::units::turns_per_second_t{
        std::numeric_limits<double>::infinity()}), std::invalid_argument);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage == 0_V);
    CHECK_THROWS_AS((chargerlib::MotorIOSim{wpi::math::DCMotor::Falcon500(),
        0.01_kg_sq_m, {.gearRatio = 0.0}, battery}), std::invalid_argument);
}

TEST_CASE("Motor models and gearing affect physics and live motor loads sag the battery", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    auto response = [&](wpi::math::DCMotor model, double ratio) {
        chargerlib::MotorIOSim motor{model, 0.01_kg_sq_m, {.gearRatio = ratio}, battery};
        motor.SetVoltage(6_V);
        Advance(motor, 100);
        return Read(motor).velocity.value();
    };
    using wpi::math::DCMotor;
    const double kraken = response(DCMotor::KrakenX60(), 8.0);
    const double falcon = response(DCMotor::Falcon500(), 8.0);
    const double vortex = response(DCMotor::NeoVortex(), 8.0);
    CHECK(kraken > 0.0);
    CHECK(falcon > 0.0);
    CHECK(vortex > 0.0);
    CHECK(kraken != Catch::Approx(falcon));
    CHECK(kraken != Catch::Approx(vortex));
    CHECK(falcon != Catch::Approx(vortex));
    CHECK(response(DCMotor::KrakenX60(), 16.0) == Catch::Approx(kraken / 2.0).epsilon(0.02));
    {
        chargerlib::MotorIOSim motor{DCMotor::KrakenX60(), 0.01_kg_sq_m, {.gearRatio = 8.0}, battery};
        motor.SetVoltage(12_V);
        motor.Step(20_ms);
        const auto load = Read(motor).currentDraw.value();
        REQUIRE(load > 0.0);
        battery.Update();
        CHECK(wpi::sim::RoboRioSim::GetVInVoltage().value() == Catch::Approx(12.0 - 0.02 * load));
    }
    battery.Update();
    CHECK(wpi::sim::RoboRioSim::GetVInVoltage().value() == Catch::Approx(12.0));
}

TEST_CASE("Motor limits change torque and battery draw", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    auto sample = [&](chargerlib::MotorConfig config) {
        chargerlib::MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m, config, battery};
        motor.SetVoltage(12_V);
        motor.Step(20_ms);
        return Read(motor);
    };
    const auto baseline = sample({});
    const auto statorLimited = sample({.statorCurrentLimit = 10_A});
    const auto supplyLimited = sample({.supplyCurrentLimit = 2_A});
    CHECK(statorLimited.velocity < baseline.velocity);
    CHECK(supplyLimited.velocity < baseline.velocity);
    CHECK(supplyLimited.currentDraw.value() == Catch::Approx(2.0));
    CHECK(baseline.connected);
    CHECK(baseline.temperature.value() == 25.0);
    wpi::sim::RoboRioSim::SetVInVoltage(0_V);
    const auto unpowered = sample({});
    CHECK(unpowered.currentDraw == 0_A);
    CHECK(unpowered.appliedVoltage == 0_V);
    CHECK_THROWS_AS(chargerlib::MotorConfig{.supplyCurrentLimit = 0_A}.Validate(), std::invalid_argument);
}

TEST_CASE("Motor inversion preserves feedback and neutral mode controls rundown", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    auto run = [&](bool brake) {
        chargerlib::MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m,
            {.gearRatio = 10.0, .inverted = true, .brakeMode = brake}, battery};
        motor.SetPosition(2_tr);
        motor.Step(20_ms);
        CHECK(Read(motor).appliedVoltage < 0_V);
        CHECK(Read(motor).velocity > 0_tps);
        Advance(motor, 250);
        CHECK(Read(motor).position.value() == Catch::Approx(2.0).margin(0.02));
        motor.SetVoltage(6_V);
        Advance(motor, 20);
        const auto initialVelocity = Read(motor).velocity;
        motor.Disable();
        Advance(motor, 5);
        CHECK(Read(motor).connected);
        CHECK(Read(motor).currentDraw == 0_A);
        return Read(motor).velocity / initialVelocity;
    };
    CHECK(run(false).value() == Catch::Approx(1.0));
    CHECK(run(true).value() < 0.9);
}

TEST_CASE("Sim uses configured gains and retains state only in the active control mode", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    chargerlib::MotorConfig config;
    config.velocity.kP = {};
    config.velocity.kI = decltype(config.velocity.kI){0.5};
    config.velocity.kD = decltype(config.velocity.kD){0.1};
    chargerlib::MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m, config, battery};
    motor.SetVelocity(2_tps);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage.value() == Catch::Approx(0.02));
    motor.SetVelocity(2_tps);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage > 0.02_V);
    motor.Disable();
    const double error = (2_tps - Read(motor).velocity).value();
    motor.SetVelocity(2_tps);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage.value() == Catch::Approx(0.5 * error * 0.02));
}

TEST_CASE("Sim does not accumulate integral error against a saturated output", "[chargerlib][motor]") {
    FixedSupply supply{0_V};
    chargerlib::BatterySimManager battery;
    chargerlib::MotorConfig config;
    config.velocity.kI = decltype(config.velocity.kI){1.0};
    chargerlib::MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m, config, battery};
    motor.SetVelocity(8_tps);
    Advance(motor, 100);
    CHECK(Read(motor).velocity == 0_tps);
    wpi::sim::RoboRioSim::SetVInVoltage(12_V);
    motor.SetVelocity(1_tps);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage.value() == Catch::Approx(0.22));
}