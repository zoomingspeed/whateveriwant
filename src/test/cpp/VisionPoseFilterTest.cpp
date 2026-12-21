#include <limits>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/VisionPoseFilter.hpp"

using namespace chargerlib;
using namespace wpi::units::literals;
using Reason = VisionRejectReason;
using Mode = VisionFilterMode;

namespace {
const wpi::math::Pose2d kPose{4_m, 2_m, wpi::math::Rotation2d{30_deg}};

VisionInputs Sample() {
    return {.megaTag1 = {kPose, 9.8_s, 2, 2_m, 0.5, 0.1},
            .megaTag2 = {kPose, 9.9_s, 2, 2_m, 0.5}, .connected = true};
}

VisionPoseFilterConfig Config() { return {.maxX = 16_m, .maxY = 8_m}; }

void CheckRejected(VisionFilterResult result, Reason reason) {
    CHECK_FALSE(result.measurement);
    CHECK(result.reason == reason);
}
}  // namespace

TEST_CASE("Vision filter selects the right pose and estimator uncertainty", "[chargerlib][vision]") {
    auto frame = Sample();
    VisionPoseFilter filter{Config()};
    SECTION("Both valid: track with MT2 and ignore heading") {
        auto result = filter.Evaluate(frame, 2_tps, Mode::EnabledTracking, 10_s);
        REQUIRE(result.measurement);
        CHECK(result.reason == Reason::None);
        CHECK(result.measurement->source == VisionSource::MegaTag2);
        CHECK(result.measurement->pose == kPose);
        CHECK(result.measurement->timestamp == 9.9_s);
        CHECK(result.measurement->xyStdDev == Catch::Approx(0.2));
        CHECK(result.measurement->thetaStdDev == 1e7);
        CheckRejected(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s), Reason::DuplicateTimestamp);
        CheckRejected(filter.Evaluate(frame, 0_tps, Mode::DisabledHeadingSeed, 10_s), Reason::OutOfOrderTimestamp);
        filter.Reset();
        CHECK_FALSE(filter.GetLastAcceptedTimestamp());
        CHECK(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s).measurement);
    }
    SECTION("Absent or stale MT2 permits eligible MT1 fallback") {
        for (auto mt2 : {MegaTag2Estimate{}, MegaTag2Estimate{kPose, 9_s, 2, 2_m, 0.5}}) {
            frame.megaTag2 = mt2;
            filter.Reset();
            auto result = filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s);
            REQUIRE(result.measurement);
            CHECK(result.measurement->source == VisionSource::MegaTag1);
            CHECK(result.measurement->thetaStdDev == 1e7);
        }
        auto config = Config();
        config.allowMegaTag1Fallback = false;
        CheckRejected(VisionPoseFilter{config}.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s),
                      Reason::StaleTimestamp);
    }
    SECTION("Fast spin never bypasses the MT2 guard through fallback") {
        for (auto rate : {-2.01_tps, 2.01_tps}) {
            CheckRejected(filter.Evaluate(frame, rate, Mode::EnabledTracking, 10_s), Reason::ExcessiveYawRate);
        }
        CHECK_FALSE(filter.GetLastAcceptedTimestamp());
        CHECK(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s).measurement);
    }
    SECTION("Disabled seeding needs independent multi-tag heading") {
        auto result = filter.Evaluate(frame, 0_tps, Mode::DisabledHeadingSeed, 10_s);
        REQUIRE(result.measurement);
        CHECK(result.measurement->source == VisionSource::MegaTag1);
        CHECK(result.measurement->thetaStdDev == Catch::Approx(0.30));
        frame.megaTag1.tagCount = 1;
        CheckRejected(filter.Evaluate(frame, 0_tps, Mode::DisabledHeadingSeed, 10_s), Reason::InsufficientTagsForHeading);
        frame.megaTag1 = {};
        CheckRejected(filter.Evaluate(frame, 0_tps, Mode::DisabledHeadingSeed, 10_s), Reason::NoTags);
    }
    SECTION("XY uncertainty scales by distance squared and inverse tag count") {
        auto config = Config();
        config.rejectNonIncreasingTimestamps = false;
        VisionPoseFilter unboundedHistory{config};
        const auto check = [&](wpi::units::meter_t distance, int tags, double expected) {
            frame.megaTag2.avgTagDistance = distance;
            frame.megaTag2.tagCount = tags;
            auto result = unboundedHistory.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s);
            REQUIRE(result.measurement);
            CHECK(result.measurement->xyStdDev == Catch::Approx(expected));
        };
        check(1_m, 1, 0.1);
        check(2_m, 1, 0.4);
        check(2_m, 2, 0.2);
        check(0_m, 2, 0.02);
        CHECK_FALSE(filter.GetLastAcceptedTimestamp());
    }
}

TEST_CASE("Vision filter reports rejected frame diagnostics", "[chargerlib][vision]") {
    auto frame = Sample();
    auto config = Config();
    config.allowMegaTag1Fallback = false;
    VisionPoseFilter filter{config};
    const auto check = [&](Reason reason) {
        CheckRejected(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s), reason);
        CHECK_FALSE(filter.GetLastAcceptedTimestamp());
    };
    SECTION("Disconnected") { frame.connected = false; check(Reason::Disconnected); }
    SECTION("Empty") { frame.megaTag2 = {}; check(Reason::NoTags); }
    SECTION("Invalid time") {
        frame.megaTag2.timestamp = 0_s;
        check(Reason::InvalidTimestamp);
        frame.megaTag2.timestamp = -1_s;
        check(Reason::InvalidTimestamp);
    }
    SECTION("Stale and future") {
        frame.megaTag2.timestamp = 9_s;
        check(Reason::StaleTimestamp);
        frame.megaTag2.timestamp = 10.03_s;
        check(Reason::FutureTimestamp);
    }
    SECTION("Nonfinite inputs") {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        CheckRejected(filter.Evaluate(frame, wpi::units::turns_per_second_t{nan}, Mode::EnabledTracking, 10_s),
                      Reason::NonFinite);
        frame.megaTag2.timestamp = wpi::units::second_t{nan};
        check(Reason::NonFinite);
        frame.megaTag2.timestamp = 9.9_s;
        frame.megaTag2.avgTagArea = std::numeric_limits<double>::infinity();
        check(Reason::NonFinite);
        frame.megaTag2.avgTagArea = 0.5;
        frame.megaTag2.pose = wpi::math::Pose2d{wpi::units::meter_t{nan}, 2_m, {}};
        check(Reason::NonFinite);
        frame.megaTag2.pose = wpi::math::Pose2d{2_m, wpi::units::meter_t{nan}, {}};
        check(Reason::NonFinite);
        frame.megaTag2.pose = wpi::math::Pose2d{2_m, 2_m, wpi::math::Rotation2d{wpi::units::radian_t{nan}}};
        check(Reason::NonFinite);
    }
    SECTION("Inclusive field bounds") {
        for (auto pose : {wpi::math::Pose2d{-0.01_m, 1_m, {}}, wpi::math::Pose2d{16.01_m, 1_m, {}},
                          wpi::math::Pose2d{1_m, -0.01_m, {}}, wpi::math::Pose2d{1_m, 8.01_m, {}}}) {
            frame.megaTag2.pose = pose;
            check(Reason::OutOfBounds);
        }
        frame.megaTag2.pose = wpi::math::Pose2d{16_m, 0_m, {}};
        CHECK(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s).measurement);
    }
    SECTION("Distance and area") {
        frame.megaTag2.avgTagDistance = -1_m;
        check(Reason::InvalidDistance);
        frame.megaTag2.avgTagDistance = 6.01_m;
        check(Reason::TooFarMultiTag);
        frame.megaTag2.tagCount = 1;
        check(Reason::TooFarSingleTag);
        frame.megaTag2.avgTagDistance = 3_m;
        frame.megaTag2.avgTagArea = 0.049;
        check(Reason::TagAreaTooSmall);
        frame.megaTag2.avgTagArea = 0.05;
        CHECK(filter.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s).measurement);
    }
    SECTION("Single tag ambiguity") {
        VisionPoseFilter fallback{Config()};
        frame.megaTag2 = {};
        frame.megaTag1.tagCount = 1;
        frame.megaTag1.maxTagAmbiguity = -1;
        CheckRejected(fallback.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s), Reason::MissingAmbiguity);
        frame.megaTag1.maxTagAmbiguity = 0.201;
        CheckRejected(fallback.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s), Reason::HighAmbiguity);
        frame.megaTag1.maxTagAmbiguity = 0.2;
        CHECK(fallback.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s).measurement);
        frame.megaTag2 = {kPose, frame.megaTag1.timestamp, 2, 1_m, 0.5};
        CheckRejected(fallback.Evaluate(frame, 0_tps, Mode::EnabledTracking, 10_s), Reason::DuplicateTimestamp);
    }
    SECTION("Invalid filter configuration") {
        CHECK_THROWS_AS(VisionPoseFilter{VisionPoseFilterConfig{}}, std::invalid_argument);
        config.baseXYStdDev = 0_m;
        CHECK_THROWS_AS(VisionPoseFilter{config}, std::invalid_argument);
    }
}