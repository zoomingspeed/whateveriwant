#include <array>
#include <limits>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/core/DistanceSensorIO.hpp"
#include "chargerlib/core/VisionIO.hpp"

using namespace wpi::units::literals;
using namespace chargerlib;

TEST_CASE("Passive sensor sims overwrite snapshots independently", "[chargerlib][sensor]") {
    DigitalSensorIOSim digital, other;
    const DigitalSensorIO& input = digital;
    DigitalSensorInputs di{true, true};
    input.UpdateInputs(di);
    CHECK_FALSE(di.connected);
    CHECK_FALSE(di.triggered);
    digital.SetConnected(true);
    digital.SetTriggered(true);
    input.UpdateInputs(di);
    CHECK(di.connected);
    CHECK(di.triggered);
    digital.SetConnected(false);
    input.UpdateInputs(di);
    CHECK_FALSE(di.connected);
    CHECK(di.triggered);
    other.UpdateInputs(di);
    CHECK_FALSE(di.triggered);

    DistanceSensorIOSim distance;
    DistanceSensorInputs ds{4_m, true, 5, true};
    distance.UpdateInputs(ds);
    CHECK(ds.distance == 0_m);
    CHECK_FALSE(ds.connected);
    CHECK_FALSE(ds.isDetected);
    distance.SetDistance(2_m);
    distance.SetDetectionThreshold(2_m);
    distance.SetSignalStrength(30);
    distance.SetConnected(true);
    distance.UpdateInputs(ds);
    CHECK(ds.distance == 2_m);
    CHECK(ds.isDetected);
    CHECK(ds.signalStrength == 30);
    CHECK(ds.connected);
    distance.SetDetectionThreshold(1_m);
    distance.SetDetected(true);
    distance.UpdateInputs(ds);
    CHECK_FALSE(ds.isDetected);
    distance.SetDetectionThreshold(std::nullopt);
    distance.SetConnected(false);
    distance.UpdateInputs(ds);
    CHECK(ds.isDetected);
    CHECK_FALSE(ds.connected);
    CHECK(ds.distance == 2_m);
    CHECK_THROWS_AS(distance.SetDistance(-1_m), std::invalid_argument);
    CHECK_THROWS_AS(distance.SetDetectionThreshold(-1_m), std::invalid_argument);
    CHECK_THROWS_AS(distance.SetSignalStrength(std::numeric_limits<double>::infinity()), std::invalid_argument);

    AbsoluteEncoderIOSim encoder;
    AbsoluteEncoderInputs en{0.5_tr, 5_tps, true};
    encoder.UpdateInputs(en);
    CHECK(en.absolutePosition == 0_tr);
    CHECK(en.velocity == 0_tps);
    CHECK_FALSE(en.connected);
    encoder.SetPosition(-0.25_tr);
    encoder.SetVelocity(-4_tps);
    encoder.SetConnected(true);
    encoder.UpdateInputs(en);
    CHECK(en.absolutePosition == 0.75_tr);
    CHECK(en.velocity == -4_tps);
    CHECK(en.connected);
    encoder.SetConnected(false);
    encoder.SetVelocity(2_tps);
    encoder.UpdateInputs(en);
    CHECK(en.absolutePosition == 0.75_tr);
    CHECK(en.velocity == 2_tps);
    CHECK_FALSE(en.connected);
    CHECK_THROWS_AS(encoder.SetPosition(wpi::units::turn_t{std::numeric_limits<double>::infinity()}),
                    std::invalid_argument);
}

TEST_CASE("Vision simulation stores both poses separately from control history", "[chargerlib][vision]") {
    VisionIOSim sim, other;
    VisionIO& io = sim;
    VisionInputs out;
    io.UpdateInputs(out);
    CHECK_FALSE(out.connected);
    CHECK(out.megaTag1.maxTagAmbiguity == -1);
    CHECK_FALSE(sim.GetLastPipeline());
    CHECK_FALSE(sim.GetLastValidTagIds());
    sim.SetTarget(true, -5_deg, 2_deg, 0.5);
    sim.SetMegaTag1({.timestamp = 5_s, .tagCount = 3, .maxTagAmbiguity = 0.2});
    sim.SetMegaTag2({.timestamp = 6_s, .tagCount = 2});
    sim.SetConnected(true);
    io.SetRobotOrientation(0.5_tr, -1_tps);
    io.SetIMUMode(1);
    io.SetIMUMode(4);
    io.SetIMUAssistAlpha(0.001);
    std::array ids{5, 9};
    io.SetValidTagIds(ids);
    ids[0] = 0;
    io.SetPipeline(0);
    REQUIRE(sim.GetLastRobotOrientation());
    CHECK(sim.GetLastRobotOrientation()->yaw == 0.5_tr);
    CHECK(sim.GetLastRobotOrientation()->yawRate == -1_tps);
    CHECK(sim.GetLastIMUMode() == 4);
    CHECK(sim.GetLastIMUAssistAlpha() == 0.001);
    CHECK(sim.GetLastValidTagIds() == std::vector<int>{5, 9});
    CHECK(sim.GetLastPipeline() == 0);
    io.SetValidTagIds({});
    REQUIRE(sim.GetLastValidTagIds());
    CHECK(sim.GetLastValidTagIds()->empty());
    sim.ClearControlHistory();
    CHECK_FALSE(sim.GetLastRobotOrientation());
    CHECK_FALSE(sim.GetLastIMUMode());
    CHECK_FALSE(sim.GetLastIMUAssistAlpha());
    CHECK_FALSE(sim.GetLastValidTagIds());
    CHECK_FALSE(sim.GetLastPipeline());
    io.UpdateInputs(out);
    CHECK(out.connected);
    CHECK(out.hasTarget);
    CHECK(out.tx == -5_deg);
    CHECK(out.ty == 2_deg);
    CHECK(out.ta == 0.5);
    CHECK(out.megaTag1.timestamp == 5_s);
    CHECK(out.megaTag1.maxTagAmbiguity == 0.2);
    CHECK(out.megaTag2.timestamp == 6_s);
    other.UpdateInputs(out);
    CHECK_FALSE(out.connected);
    CHECK(out.megaTag1.tagCount == 0);
    CHECK(out.megaTag2.tagCount == 0);
}