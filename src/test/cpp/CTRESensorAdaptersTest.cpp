#include <concepts>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/vendors/ctre/CANcoderIO.hpp"
#include "chargerlib/vendors/ctre/CANrangeDistanceIO.hpp"
#include "chargerlib/vendors/ctre/detail/ConnectedSample.hpp"

using namespace wpi::units::literals;
using chargerlib::ctre::CANcoderIO;
using chargerlib::ctre::CANrangeDistanceIO;
using ::ctre::phoenix6::CANBus;

static_assert(std::derived_from<CANcoderIO, chargerlib::AbsoluteEncoderIO>);
static_assert(std::derived_from<CANrangeDistanceIO, chargerlib::DistanceSensorIO>);
static_assert(std::constructible_from<CANcoderIO, int, CANBus>);
static_assert(std::constructible_from<CANrangeDistanceIO, int, CANBus>);
static_assert(!std::constructible_from<CANcoderIO, int> && !std::constructible_from<CANrangeDistanceIO, int>);
static_assert(!std::is_copy_constructible_v<CANcoderIO> && !std::is_move_constructible_v<CANcoderIO>);
static_assert(!std::is_copy_constructible_v<CANrangeDistanceIO> && !std::is_move_constructible_v<CANrangeDistanceIO>);

TEST_CASE("CTRE sensors map calibration to the relevant Phoenix configuration group", "[chargerlib][ctre]") {
    using ::ctre::phoenix6::signals::SensorDirectionValue;
    const auto rangeDefaults = CANrangeDistanceIO::BuildConfiguration({});
    CHECK(rangeDefaults.ProximityThreshold == 0.4_m);
    CHECK(rangeDefaults.ProximityHysteresis == 0.01_m);
    const auto range = CANrangeDistanceIO::BuildConfiguration({4_m, 1_m});
    CHECK(range.ProximityThreshold == 4_m);
    CHECK(range.ProximityHysteresis == 1_m);
    CHECK(CANrangeDistanceIO::BuildConfiguration({0_m, 0_m}).ProximityThreshold == 0_m);
    CHECK_THROWS_AS(CANrangeDistanceIO::BuildConfiguration({-1_m, 0_m}), std::invalid_argument);
    CHECK_THROWS_AS(CANrangeDistanceIO::BuildConfiguration({4.1_m, 0_m}), std::invalid_argument);
    CHECK_THROWS_AS(CANrangeDistanceIO::BuildConfiguration({0_m, 1.1_m}), std::invalid_argument);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS(CANrangeDistanceIO::BuildConfiguration({wpi::units::meter_t{nan}, 0_m}), std::invalid_argument);

    const auto encoderDefaults = CANcoderIO::BuildConfiguration({});
    CHECK(encoderDefaults.MagnetOffset == 0_tr);
    CHECK(encoderDefaults.SensorDirection == SensorDirectionValue::CounterClockwise_Positive);
    const auto encoder = CANcoderIO::BuildConfiguration({-1_tr, true});
    CHECK(encoder.MagnetOffset == -1_tr);
    CHECK(encoder.SensorDirection == SensorDirectionValue::Clockwise_Positive);
    CHECK(encoder.AbsoluteSensorDiscontinuityPoint == 1_tr);
    CHECK(CANcoderIO::BuildConfiguration({1_tr, false}).MagnetOffset == 1_tr);
    CHECK_THROWS_AS(CANcoderIO::BuildConfiguration({1.1_tr, false}), std::invalid_argument);
    CHECK_THROWS_AS(CANcoderIO::BuildConfiguration({wpi::units::turn_t{nan}, false}), std::invalid_argument);
}

TEST_CASE("CTRE sensors initialize and poll on an explicit simulated bus", "[chargerlib][ctre]") {
    const CANBus bus{"sim"};
    const CANrangeDistanceIO range{56, bus};
    const CANcoderIO encoder{57, bus};
    chargerlib::DistanceSensorInputs d{-1_m, false, -1, true};
    chargerlib::AbsoluteEncoderInputs a{-1_tr, -1_tps, true};
    for (int i = 0; i < 3; ++i) {
        range.UpdateInputs(d);
        encoder.UpdateInputs(a);
        CHECK(d.distance >= 0_m);
        CHECK(d.signalStrength >= 0.0);
        CHECK(a.absolutePosition >= 0_tr);
        CHECK(a.absolutePosition < 1_tr);
    }
}

TEST_CASE("CTRE sensor snapshots fail closed and never mix partial batches", "[chargerlib][ctre]") {
    const auto verify = []<typename Inputs>(Inputs next, auto checkFields) {
        chargerlib::ctre::detail::ConnectedSample<Inputs> state;
        int polls = 0;
        int reads = 0;
        bool healthy = false;
        const auto refresh = [&] { ++polls; return healthy; };
        const auto read = [&] { ++reads; return next; };
        auto result = state.Poll(false, refresh, read);
        CHECK_FALSE(result.connected);
        checkFields(result, Inputs{});
        CHECK(polls == 0);
        result = state.Poll(true, refresh, read);
        CHECK_FALSE(result.connected);
        checkFields(result, Inputs{});
        CHECK(reads == 0);
        healthy = true;
        const auto good = state.Poll(true, refresh, read);
        CHECK(good.connected);
        checkFields(good, next);
        next = Inputs{};
        healthy = false;
        for (int i = 0; i < 2; ++i) {
            result = state.Poll(true, refresh, read);
            CHECK_FALSE(result.connected);
            checkFields(result, good);
        }
        CHECK(reads == 1);
        healthy = true;
        result = state.Poll(true, refresh, read);
        CHECK(result.connected);
        checkFields(result, next);
        CHECK(reads == 2);
    };
    verify(chargerlib::DistanceSensorInputs{3_m, true, 50}, [](auto a, auto b) {
        CHECK(a.distance == b.distance);
        CHECK(a.isDetected == b.isDetected);
        CHECK(a.signalStrength == b.signalStrength);
    });
    verify(chargerlib::AbsoluteEncoderInputs{0.75_tr, -2_tps}, [](auto a, auto b) {
        CHECK(a.absolutePosition == b.absolutePosition);
        CHECK(a.velocity == b.velocity);
    });
}