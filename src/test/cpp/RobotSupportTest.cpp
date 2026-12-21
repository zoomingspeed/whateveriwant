#include <array>
#include <limits>
#include <string_view>
#include <catch2/catch_test_macros.hpp>
#include "../../main/include/RobotSupport.hpp"
#include "chargerlib/core/BatterySimManager.hpp"
#include "wpi/simulation/RoboRioSim.hpp"

using namespace wpi::units::literals;

TEST_CASE("Default drive maps Xbox signs and rejects stick drift", "[template]") {
    chargerlib::SwerveInputStream stream;
    stream.Deadband(0.10).Scale(4_mps, 6_rad_per_s);
    const auto idle = robot::DriverVelocity(stream, 0.06, -0.06, 0.10, {}, {});
    CHECK(idle.vx == 0_mps);
    CHECK(idle.vy == 0_mps);
    CHECK(idle.omega == 0_rad_per_s);
    const auto straight = robot::DriverVelocity(stream, -1, 0, -1, {}, {});
    CHECK(straight.vx == 4_mps);
    CHECK(straight.omega == 6_rad_per_s);
    CHECK(robot::DriverVelocity(stream, 0, 1, 0, {}, {}).vy == -4_mps);
}

TEST_CASE("Direct teleop and repeated cancellation leave no active auto", "[template]") {
    CHECK(std::string_view{robot::kDefaultAuto}.empty());
    struct Scheduler {
        int calls = 0;
        void Cancel(int*) { ++calls; }
    } scheduler;
    int* active = nullptr;
    robot::CancelAuto(active, scheduler);
    CHECK(scheduler.calls == 0);
    int cmd = 1;
    active = &cmd;
    robot::CancelAuto(active, scheduler);
    CHECK(active == nullptr);
    robot::CancelAuto(active, scheduler);
    CHECK(scheduler.calls == 1);
}

TEST_CASE("Drivetrain snapshot sums both motors once and releases load", "[template]") {
    struct Motor {
        wpi::units::ampere_t current;
        Motor& GetSimState() { return *this; }
        auto GetSupplyCurrent() const { return current; }
    };
    struct Module {
        Motor drive, steer;
        Motor& GetDriveMotor() { return drive; }
        Motor& GetSteerMotor() { return steer; }
    } first{{10_A},{5_A}}, second{{-2_A},{5_A}};
    std::array modules{&first, &second};
    using Rio = wpi::sim::RoboRioSim;
    const auto previous = Rio::GetVInVoltage();
    chargerlib::BatterySimManager battery;
    {
        auto token = battery.Register([&] { return robot::DriveSupplyCurrent(modules); });
        battery.Update();
        CHECK(Rio::GetVInVoltage() == 11.6_V);
        first.drive.current = wpi::units::ampere_t{std::numeric_limits<double>::quiet_NaN()};
        CHECK(robot::DriveSupplyCurrent(modules) == 10_A);
    }
    battery.Update();
    CHECK(Rio::GetVInVoltage() == 12_V);
    Rio::SetVInVoltage(previous);
}