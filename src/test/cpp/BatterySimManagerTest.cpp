#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/BatterySimManager.hpp"
#include "wpi/simulation/RoboRioSim.hpp"
#include "wpi/system/RobotController.hpp"

using namespace wpi::units::literals;

namespace {
struct RestoreVoltage {
    wpi::units::volt_t previous = wpi::sim::RoboRioSim::GetVInVoltage();
    ~RestoreVoltage() { wpi::sim::RoboRioSim::SetVInVoltage(previous); }
};
}  // namespace

TEST_CASE("Battery aggregates live current once per update", "[chargerlib][battery]") {
    RestoreVoltage restore;
    chargerlib::BatterySimManager battery;
    auto voltage = [&] {
        battery.Update();
        return wpi::RobotController::GetBatteryVoltage().value();
    };
    CHECK(voltage() == Catch::Approx(12.0));
    auto current = 10_A;
    int calls = 0;
    auto first = battery.Register([&] { ++calls; return current; });
    CHECK(voltage() == Catch::Approx(11.8));
    CHECK(calls == 1);
    {
        auto second = battery.Register([] { return 40_A; });
        auto moved = std::move(second);
        CHECK(voltage() == Catch::Approx(11.0));
        CHECK(calls == 2);
        moved = std::move(first);
        CHECK(voltage() == Catch::Approx(11.8));
    }
    CHECK(voltage() == Catch::Approx(12.0));
    auto live = battery.Register([&] { return current; });
    current = 100_A;
    CHECK(voltage() == Catch::Approx(10.0));
    current = 600_A;
    CHECK(voltage() == Catch::Approx(0.0).margin(1e-9));
    current = 800_A;
    CHECK(voltage() == 0.0);
}

TEST_CASE("Battery filters invalid loads and tolerates expired registrations", "[chargerlib][battery]") {
    RestoreVoltage restore;
    std::optional<chargerlib::BatterySimManager::Registration> handle;
    {
        chargerlib::BatterySimManager battery;
        CHECK_THROWS_AS(battery.Register({}), std::invalid_argument);
        handle.emplace(battery.Register([] { return -10_A; }));
        auto nan = battery.Register([] {
            return wpi::units::ampere_t{std::numeric_limits<double>::quiet_NaN()};
        });
        battery.Update();
        CHECK(wpi::RobotController::GetBatteryVoltage().value() == Catch::Approx(12.0));
    }
    handle.reset();
}