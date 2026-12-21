#include <concepts>
#include "chargerlib/vendors/rev/SparkAbsoluteEncoderIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXSMotorIO.hpp"
#include "chargerlib/vendors/ctre/CANdiDigitalIO.hpp"
#include <limits>
#include <stdexcept>
#include <type_traits>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/vendors/rev/SparkMotorIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"

namespace {

using chargerlib::MotorConfig;
using chargerlib::MotorInputs;
using chargerlib::MotorIO;
using chargerlib::rev::SparkFlexMotorIO;
using chargerlib::rev::SparkMaxMotorIO;
namespace detail = chargerlib::rev::detail;
using namespace wpi::units::literals;
using Catch::Approx;

template <typename Adapter>
constexpr bool kAdapterContract = std::derived_from<Adapter, MotorIO> &&
    std::constructible_from<Adapter, wpi::CANPort, int, MotorConfig> &&
    !std::is_constructible_v<Adapter, int, MotorConfig> && !std::is_default_constructible_v<Adapter> &&
    !std::is_copy_constructible_v<Adapter> && !std::is_copy_assignable_v<Adapter> &&
    !std::is_move_constructible_v<Adapter> && !std::is_move_assignable_v<Adapter>;

static_assert(kAdapterContract<SparkFlexMotorIO>);
static_assert(kAdapterContract<SparkMaxMotorIO>);
static_assert(std::derived_from<chargerlib::ctre::TalonFXMotorIO, MotorIO>);

TEST_CASE("SPARK maps mechanism PID and feedforward onto independent native slots", "[chargerlib][rev]") {
    MotorConfig config{.gearRatio = 7.5, .inverted = true, .brakeMode = false,
                       .supplyCurrentLimit = 30_A, .statorCurrentLimit = 65.9_A};
    config.position.kP = decltype(config.position.kP){9};
    config.position.kI = decltype(config.position.kI){18};
    config.position.kD = decltype(config.position.kD){0.27};
    config.position.kS = 0.25_V;
    config.position.kV = decltype(config.position.kV){0.9};
    config.position.kA = decltype(config.position.kA){0.45};
    config.velocity.kP = decltype(config.velocity.kP){5.4};
    config.velocity.kI = decltype(config.velocity.kI){10.8};
    config.velocity.kD = decltype(config.velocity.kD){0.54};
    config.velocity.kS = 0.5_V;
    config.velocity.kV = decltype(config.velocity.kV){1.8};
    config.velocity.kA = decltype(config.velocity.kA){0.9};
    auto settings = detail::BuildConfiguration(config);
    CHECK(settings.inverted);
    CHECK_FALSE(settings.brake);
    CHECK(settings.smartAmps == 65);
    CHECK(settings.position.p == Approx(0.1));
    CHECK(settings.position.i == Approx(0.0002));
    CHECK(settings.position.d == Approx(3));
    CHECK(settings.position.s == Approx(0.25));
    CHECK(settings.position.v == Approx(0.002));
    CHECK(settings.position.a == Approx(0.001));
    CHECK(settings.velocity.p == Approx(0.001));
    CHECK(settings.velocity.i == Approx(0.000002));
    CHECK(settings.velocity.d == Approx(0.1));
    CHECK(settings.velocity.s == Approx(0.5));
    CHECK(settings.velocity.v == Approx(0.004));
    CHECK(settings.velocity.a == Approx(0.002));

    const auto checkConfig = [&]<typename Config>() {
        using namespace ::rev::spark;
        Config actual;
        detail::PopulateConfig(actual, settings);
        Config expected;
        expected.Inverted(true).SetIdleMode(SparkBaseConfig::IdleMode::kCoast)
            .SmartCurrentLimit(65, 65).VoltageCompensation(12);
        expected.closedLoop.SetFeedbackSensor(FeedbackSensor::kPrimaryEncoder);
        expected.closedLoop.Pid(settings.position.p, settings.position.i, settings.position.d, ClosedLoopSlot::kSlot0)
            .Pid(settings.velocity.p, settings.velocity.i, settings.velocity.d, ClosedLoopSlot::kSlot1);
        expected.closedLoop.feedForward.sva(settings.position.s, settings.position.v, settings.position.a, ClosedLoopSlot::kSlot0)
            .sva(settings.velocity.s, settings.velocity.v, settings.velocity.a, ClosedLoopSlot::kSlot1);
        CHECK(actual.closedLoop.Flatten() == expected.closedLoop.Flatten());
        expected.signals.PrimaryEncoderPositionAlwaysOn(true).PrimaryEncoderVelocityAlwaysOn(true)
            .PrimaryEncoderPositionPeriodMs(20).PrimaryEncoderVelocityPeriodMs(20)
            .AppliedOutputPeriodMs(20).BusVoltagePeriodMs(20).OutputCurrentPeriodMs(20)
            .MotorTemperaturePeriodMs(20);
        CHECK(actual.Flatten() == expected.Flatten());
        const auto coast = actual.Flatten();
        auto brake = settings;
        brake.brake = true;
        detail::PopulateConfig(actual, brake);
        expected.SetIdleMode(SparkBaseConfig::IdleMode::kBrake);
        CHECK(actual.Flatten() == expected.Flatten());
        CHECK(actual.Flatten() != coast);
    };
    checkConfig.operator()<::rev::spark::SparkFlexConfig>();
    checkConfig.operator()<::rev::spark::SparkMaxConfig>();
    config.supplyCurrentLimit = 35_A;
    CHECK(detail::BuildConfiguration(config).smartAmps == 65);
}

TEST_CASE("SPARK validates gear, gains, current limits, and native setpoints", "[chargerlib][rev]") {
    constexpr auto inf = std::numeric_limits<double>::infinity();
    constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
    for (const double ratio : {0.0, -1.0, nan, inf, std::numeric_limits<double>::max()}) {
        CHECK_THROWS_AS(detail::BuildConfiguration(MotorConfig{.gearRatio = ratio}), std::invalid_argument);
    }
    MotorConfig config;
    constexpr double maxAmps = std::numeric_limits<int>::max();
    for (const double amps : {0.0, -1.0, 0.99, maxAmps + 0.5, 1e20, inf, nan}) {
        config.statorCurrentLimit = wpi::units::ampere_t{amps};
        CHECK_THROWS_AS(detail::BuildConfiguration(config), std::invalid_argument);
    }
    for (const double amps : {1.0, 1.99}) {
        config.statorCurrentLimit = wpi::units::ampere_t{amps};
        CHECK(detail::BuildConfiguration(config).smartAmps == 1);
    }
    config.statorCurrentLimit = wpi::units::ampere_t{maxAmps};
    CHECK(detail::BuildConfiguration(config).smartAmps == std::numeric_limits<int>::max());
    config = {};
    config.supplyCurrentLimit = 0_A;
    CHECK_THROWS_AS(detail::BuildConfiguration(config), std::invalid_argument);
    config = {};
    config.velocity.kS = -1_V;
    CHECK_THROWS_AS(detail::BuildConfiguration(config), std::invalid_argument);
    config.velocity.kS = wpi::units::volt_t{nan};
    CHECK_THROWS_AS(detail::BuildConfiguration(config), std::invalid_argument);
    config = {};
    config.gearRatio = 1e-300;
    config.position.kD = decltype(config.position.kD){1e300};
    CHECK_THROWS_AS(detail::BuildConfiguration(config), std::invalid_argument);

    CHECK(detail::RotorTurns(2_tr, 7.5) == Approx(15));
    CHECK(detail::RotorTurns(-1_tr, 100) == Approx(-100));
    CHECK(detail::RotorTurns(1_tr, 1) == Approx(1));
    CHECK(detail::RotorRPM(-3_tps, 7.5) == Approx(-1350));
    CHECK(detail::RotorRPM(2_tps, 0.5) == Approx(60));
    CHECK(detail::RotorRPM(0_tps, 7.5) == 0);
    CHECK_THROWS_AS(detail::RotorRPM(wpi::units::turns_per_second_t{1e308}, 7.5), std::invalid_argument);
}

detail::Sample SampleAt(std::uint64_t stamp, double turns = 15) {
    constexpr auto ok = ::rev::REVLibError::kOk;
    return {{turns, ok, stamp}, {1350, ok, stamp}, {-0.4, ok, stamp}, {10, ok, stamp},
            {60, ok, stamp}, {30, ok, stamp}};
}

TEST_CASE("SPARK estimates supply current and atomically preserves last good telemetry", "[chargerlib][rev]") {
    using namespace std::chrono_literals;
    CHECK(detail::EstimateSupply(80, 1) == 80_A);
    CHECK(detail::EstimateSupply(80, -0.5) == 40_A);
    CHECK(detail::EstimateSupply(80, 0.5) == 40_A);
    CHECK(detail::EstimateSupply(80, 0) == 0_A);
    CHECK(detail::EstimateSupply(0, 1) == 0_A);
    CHECK(detail::EstimateSupply(60, -0.4).value() == Approx(24));

    detail::Freshness freshness;
    MotorInputs cache;
    const detail::Freshness::Time t{};
    const auto update = [&](const detail::Sample& sample, std::chrono::milliseconds elapsed) {
        return detail::UpdateSnapshot(cache, freshness, sample, 7.5, t + elapsed);
    };
    auto bad = SampleAt(1);
    bad.tempC = {30, ::rev::REVLibError::kTimeout, 1};
    CHECK_FALSE(update(bad, 0ms).connected);
    CHECK_FALSE(update(SampleAt(1), 10ms).connected);
    const auto good = update(SampleAt(2), 20ms);
    REQUIRE(good.connected);
    CHECK(good.position == 2_tr);
    CHECK(good.velocity == 3_tps);
    CHECK(good.appliedVoltage == -4_V);
    CHECK(good.currentDraw.value() == Approx(24));
    CHECK(good.temperature.value() == 30);
    const auto checkDisconnected = [&](const MotorInputs& out) {
        CHECK_FALSE(out.connected);
        CHECK(out.position == good.position);
        CHECK(out.velocity == good.velocity);
        CHECK(out.appliedVoltage == good.appliedVoltage);
        CHECK(out.currentDraw == good.currentDraw);
        CHECK(out.temperature == good.temperature);
    };
    auto frozen = SampleAt(3);
    frozen.tempC = SampleAt(2).tempC;
    CHECK(update(frozen, 90ms).connected);
    checkDisconnected(update(frozen, 120ms));
    checkDisconnected(update(SampleAt(1), 130ms));
    checkDisconnected(update(bad, 140ms));
    checkDisconnected(update(SampleAt(4), 150ms));
    checkDisconnected(update(SampleAt(5, std::numeric_limits<double>::quiet_NaN()), 160ms));
    checkDisconnected(update(SampleAt(6, std::numeric_limits<double>::infinity()), 170ms));
    const auto recovered = update(SampleAt(7, 30), 180ms);
    CHECK(recovered.connected);
    CHECK(recovered.position == 4_tr);
    CHECK_FALSE(update(SampleAt(8), 300ms).connected);
}

struct FakeSpark {
    using Type = ::rev::spark::SparkLowLevel::MotorType;
    using Control = ::rev::spark::SparkLowLevel::ControlType;
    using Slot = ::rev::spark::ClosedLoopSlot;
    using Error = ::rev::REVLibError;
    inline static int constructions, configurations, disables, commands;
    inline static bool throws;
    inline static Error result;
    inline static double lastTarget;
    inline static Control lastControl;
    inline static Slot lastSlot;
    inline static ::rev::PersistMode lastPersistMode;

    inline static std::uint64_t stamp = 1;
    inline static int offline = -1;
    int id;
    FakeSpark(wpi::CANPort, int device, Type) : id{device} { ++constructions; }
    Error SetCANTimeout(int) { return Error::kOk; }
    Error Configure(::rev::spark::SparkMaxConfig&, ::rev::ResetMode, ::rev::PersistMode persistMode) {
        ++configurations;
        lastPersistMode = persistMode;
        if (throws) {
            throw std::runtime_error{"configuration exception"};
        }
        return result;
    }
    void Disable() { ++disables; }
    FakeSpark& GetClosedLoopController() { return *this; }
    Error SetSetpoint(double target, Control control, Slot slot) {
        ++commands;
        lastTarget = target;
        lastControl = control;
        lastSlot = slot;
        return Error::kOk;
    }
    FakeSpark& GetEncoder() { return *this; }
    ::rev::util::Signal<double> GetPosition() const { return SampleAt(stamp).turns; }
    ::rev::util::Signal<double> GetVelocity() const { return SampleAt(stamp).rpm; }
    ::rev::util::Signal<double> GetAppliedOutput() const { return SampleAt(stamp).duty; }
    ::rev::util::Signal<double> GetBusVoltage() const { return SampleAt(stamp).busVolts; }
    ::rev::util::Signal<double> GetOutputCurrent() const { return SampleAt(stamp, 0).outputAmps; }
    ::rev::util::Signal<double> GetMotorTemperature() const { return id == offline ? ::rev::util::Signal<double>{0, Error::kTimeout, stamp} : SampleAt(stamp).tempC; }
};

TEST_CASE("SPARK initialization is single-shot and fails closed", "[chargerlib][rev]") {
    using Adapter = detail::SparkMotorIO<FakeSpark, ::rev::spark::SparkMaxConfig>;
    constexpr auto port = wpi::CANPort::CAN_S0;
    FakeSpark::constructions = FakeSpark::configurations = FakeSpark::disables = FakeSpark::commands = 0;
    FakeSpark::throws = false;
    FakeSpark::result = FakeSpark::Error::kTimeout;
    CHECK_THROWS_AS((Adapter{port, 1, MotorConfig{.gearRatio = 0}}), std::invalid_argument);
    CHECK(FakeSpark::constructions == 0);
    SECTION("error status") {}
    SECTION("vendor exception") { FakeSpark::throws = true; }
    Adapter motor{port, 1, {}};
    CHECK(FakeSpark::configurations == 1);
    CHECK(FakeSpark::lastPersistMode == ::rev::PersistMode::kPersistParameters);
    CHECK(FakeSpark::disables == 1);
    MotorInputs inputs;
    motor.UpdateInputs(inputs);
    motor.UpdateInputs(inputs);
    CHECK_FALSE(inputs.connected);
    motor.SetVoltage(1_V);
    motor.SetPosition(1_tr);
    motor.SetVelocity(1_tps);
    CHECK(FakeSpark::commands == 0);
    CHECK(FakeSpark::configurations == 1);
    CHECK_NOTHROW(motor.Disable());
}

TEST_CASE("SPARK issues native setpoints in the correct control modes", "[chargerlib][rev]") {
    using Adapter = detail::SparkMotorIO<FakeSpark, ::rev::spark::SparkMaxConfig>;
    FakeSpark::result = FakeSpark::Error::kOk;
    FakeSpark::throws = false;
    Adapter motor{wpi::CANPort::CAN_S0, 1, MotorConfig{.gearRatio = 7.5, .inverted = true}};
    motor.SetVoltage(-2_V);
    CHECK(FakeSpark::lastTarget == -2);
    CHECK(FakeSpark::lastControl == FakeSpark::Control::kVoltage);
    motor.SetPosition(2_tr);
    CHECK(FakeSpark::lastTarget == 15);
    CHECK(FakeSpark::lastControl == FakeSpark::Control::kPosition);
    CHECK(FakeSpark::lastSlot == FakeSpark::Slot::kSlot0);
    motor.SetVelocity(-3_tps);
    CHECK(FakeSpark::lastTarget == -1350);
    CHECK(FakeSpark::lastControl == FakeSpark::Control::kVelocity);
    CHECK(FakeSpark::lastSlot == FakeSpark::Slot::kSlot1);
    const auto before = FakeSpark::disables;
    CHECK_THROWS_AS(motor.SetPosition(wpi::units::turn_t{1e308}), std::invalid_argument);
    CHECK(FakeSpark::disables == before + 1);
}

template <typename Adapter>
void SimSmokeTest(int id) {
    Adapter motor{wpi::CANPort::CAN_S0, id, {}};
    chargerlib::rev::SparkAbsoluteEncoderIO absolute{motor.GetAbsoluteEncoder()};
    chargerlib::AbsoluteEncoderInputs reading;
    absolute.UpdateInputs(reading);
    CHECK(std::isfinite(reading.absolutePosition.value()));
    CHECK(std::isfinite(reading.velocity.value()));
    MotorInputs inputs;
    motor.UpdateInputs(inputs);
    motor.SetVoltage(0_V);
    motor.SetPosition(0_tr);
    motor.SetVelocity(0_tps);
    motor.Disable();
    for (const auto value : {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        CHECK_THROWS_AS(motor.SetVoltage(wpi::units::volt_t{value}), std::invalid_argument);
        CHECK_THROWS_AS(motor.SetPosition(wpi::units::turn_t{value}), std::invalid_argument);
        CHECK_THROWS_AS(motor.SetVelocity(wpi::units::turns_per_second_t{value}), std::invalid_argument);
    }
}

TEST_CASE("SPARK Flex and MAX instantiate on an explicit desktop CAN port", "[chargerlib][rev][rev-smoke]") {
    SimSmokeTest<SparkFlexMotorIO>(50);
    SimSmokeTest<SparkMaxMotorIO>(51);
}

}  // namespace
TEST_CASE("SPARK group current, stale child, recovery and volatile tuning") {
    using Adapter = chargerlib::rev::detail::SparkMotorIO<FakeSpark, ::rev::spark::SparkMaxConfig>;
    FakeSpark::result = FakeSpark::Error::kOk;
    FakeSpark::throws = false;
    FakeSpark::configurations = 0;
    Adapter adapter{wpi::CANPort::CAN_S0, 1, {}, {{2, true}, {3}}};
    MotorInputs inputs;
    adapter.UpdateInputs(inputs);
    CHECK_FALSE(inputs.connected);
    ++FakeSpark::stamp;
    adapter.UpdateInputs(inputs);
    CHECK(inputs.connected);
    CHECK(inputs.currentDraw == 72_A);
    FakeSpark::offline = 2;
    adapter.UpdateInputs(inputs);
    CHECK_FALSE(inputs.connected);
    FakeSpark::offline = -1;
    adapter.UpdateInputs(inputs);
    ++FakeSpark::stamp;
    adapter.UpdateInputs(inputs);
    CHECK(inputs.connected);
    MotorConfig config;
    config.velocity.kS = 1_V;
    adapter.UpdateGains(config.position, config.velocity);
    adapter.UpdateGains(config.position, config.velocity);
    CHECK(FakeSpark::configurations == 4);
    CHECK(FakeSpark::lastPersistMode == ::rev::PersistMode::kNoPersistParameters);
    config.position.kS = wpi::units::volt_t{NAN};
    CHECK_THROWS(adapter.UpdateGains(config.position, config.velocity));
    CHECK_THROWS(chargerlib::ValidateFollowers(1, {{2}, {2}}, 62));
    CHECK_THROWS(chargerlib::ValidateFollowers(1, {{1}}, 62));
}

TEST_CASE("SPARK absolute signals use rotations per second; FXS requires commutation") {
    using Absolute = chargerlib::rev::SparkAbsoluteEncoderIO;
    auto data = SampleAt(4, 1.25);
    auto sample = Absolute::Decode(data.turns, data.rpm);
    CHECK(sample.connected);
    CHECK(sample.absolutePosition == 0.25_tr);
    CHECK(sample.velocity == 1350_tps);
    CHECK_FALSE(Absolute::Decode(SampleAt(1, NAN).turns, data.rpm).connected);
    CHECK_FALSE(Absolute::Decode(data.turns, {0, FakeSpark::Error::kTimeout, 2}).connected);
    using FXS = chargerlib::ctre::TalonFXSMotorIO;
    CHECK_THROWS(FXS::BuildConfiguration({}));
    const auto cfg = FXS::BuildConfiguration({.gearRatio = 8}, ::ctre::phoenix6::signals::MotorArrangementValue::NEO_JST);
    CHECK(cfg.ExternalFeedback.SensorToMechanismRatio.value() == 8);
    static_assert(std::derived_from<chargerlib::ctre::CANdiDigitalIO, chargerlib::DigitalSensorIO>);
}
