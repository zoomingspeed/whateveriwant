#include <catch2/catch_approx.hpp>
#include <numbers>
#include <catch2/catch_test_macros.hpp>
#include "chargerlib/core/SwerveInputStream.hpp"
#include "chargerlib/core/LimelightVisionIOSim.hpp"

using namespace wpi::units::literals;
using Catch::Approx;

TEST_CASE("Camera culls both axes and range, averages visible tags, gates heartbeat") {
    const std::vector<chargerlib::VisionTag> layout{
        {1, {2_m, 0_m, 0_m, {}}}, {2, {4_m, 0_m, 0_m, {}}},
        {3, {-1_m, 0_m, 0_m, {}}}, {4, {1_m, 3_m, 0_m, {}}},
        {5, {1_m, 0_m, 3_m, {}}}, {6, {9_m, 0_m, 0_m, {}}}};
    chargerlib::LimelightVisionIOSim camera{layout};
    chargerlib::VisionInputs sample;
    camera.Update({}, 1_s);
    camera.UpdateInputs(sample);
    REQUIRE(sample.hasTarget);
    CHECK(sample.megaTag1.tagCount == 2);
    CHECK(sample.megaTag2.avgTagDistance == 3_m);
    CHECK(sample.megaTag2.timestamp == 970_ms);
    CHECK(sample.ta > 0);
    CHECK(sample.megaTag1.avgTagArea == Approx(sample.ta * 0.625));
    camera.SetConnected(false);
    camera.Update({}, 2_s);
    camera.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
    CHECK(camera.Heartbeat() == 1);
    camera.SetConnected(true);
    camera.SetValidTagIds(std::array{3});
    camera.Update({}, 3_s);
    camera.UpdateInputs(sample);
    CHECK(sample.connected);
    CHECK_FALSE(sample.hasTarget);
    CHECK(camera.Heartbeat() == 2);
    chargerlib::CameraSimConfig config{.cameraToRobot = {0_m, 0.2_m, 0.1_m, {}}, .xyNoise = 0.1_m};
    chargerlib::LimelightVisionIOSim a{layout, config}, b{layout, config};
    chargerlib::VisionInputs other;
    a.Update({}, 1_s); b.Update({}, 1_s);
    a.UpdateInputs(sample); b.UpdateInputs(other);
    CHECK(sample.tx < 0_deg);
    CHECK(sample.ty > 0_deg);
    CHECK(sample.megaTag2.pose == other.megaTag2.pose);
    CHECK(sample.megaTag2.pose.X() != 0_m);
    CHECK_THROWS((chargerlib::LimelightVisionIOSim{layout, {.horizontal = 180_deg}}));
}

TEST_CASE("Driver stream shapes radial input and tracks wrapped heading, lead and measured jerk") {
    chargerlib::SwerveInputStream stream;
    stream.Deadband(0.1).Exponent(2).Scale(4_mps, 6_rad_per_s).AllianceFlip(true)
          .HeadingLock(1, 0, 0, 10_deg).CollisionThreshold(50);
    CHECK(stream.Evaluate(0.05, 0, 0, {}, {}, 20_ms).vx == 0_mps);
    auto out = stream.Evaluate(0.55, 0, 0, {0_m, 0_m, 15_deg}, {}, 20_ms);
    CHECK(out.vx.value() == Approx(-1));
    CHECK(out.omega.value() == Approx(-std::numbers::pi / 12));
    CHECK_FALSE(stream.Collision());
    stream.AimAt(wpi::math::Translation2d{2_m, 0_m}, 1_s);
    out = stream.Evaluate(0, 0, 0, {}, {0_mps, 2_mps, {}}, 20_ms);
    CHECK(out.omega.value() == Approx(-std::numbers::pi / 4));
    CHECK(stream.Collision());
    stream.AimAt(wpi::math::Translation2d{0_m, 2_m});
    CHECK(stream.Evaluate(0, 0, 0, {}, {}, 20_ms).omega.value() == Approx(std::numbers::pi / 2));
    stream.AimAt(std::nullopt).HeadingLock(0, 1, 0, 10_deg);
    stream.Evaluate(0, 0, 0, {0_m, 0_m, 179_deg}, {}, 20_ms);
    CHECK(stream.Evaluate(0, 0, 0, {0_m, 0_m, -179_deg}, {}, 20_ms).omega < 0_rad_per_s);
    CHECK(stream.Evaluate(0, 0, 0, {}, {}, 20_ms).omega == 0_rad_per_s);
    CHECK(stream.Evaluate(0, 0, -0.55, {}, {}, 20_ms).omega.value() == Approx(-1.5));
    CHECK(stream.Evaluate(1, 1, 1, {}, {}, 0_s).vx == 0_mps);
    CHECK_FALSE(stream.Collision());
    CHECK_THROWS(stream.Deadband(1));
}