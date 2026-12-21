#include "subsystems/ExampleIntakeSubsystem.hpp"
#include "subsystems/ExampleTurretSubsystem.hpp"
#include "chargerlib/mechanisms/MechanismPresets.hpp"
#include "subsystems/ExampleElevatorSubsystem.hpp"
#include "chargerlib/core/LogReplayReader.hpp"
#include "chargerlib/core/LoggedAutoChooser.hpp"
#include "chargerlib/core/BatteryHealthMonitor.hpp"
#include "chargerlib/core/DutyCycleAbsoluteEncoderIO.hpp"
#include "chargerlib/core/LqrController.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/core/ShootOnTheMove.hpp"
#include "chargerlib/mechanisms/DifferentialMechanism.hpp"
#include "chargerlib/mechanisms/DoubleJointedArm.hpp"
#include "chargerlib/swerve/TiltScaledOdometry.hpp"
#include "wpi/simulation/DutyCycleEncoderSim.hpp"
#include <catch2/catch_approx.hpp>
#include "chargerlib/swerve/SwerveDiagnostics.hpp"
#include "wpi/tunables/MockTunableBackend.hpp"
#include "wpi/tunables/TunableRegistry.hpp"
#include "wpi/tunables/Tunables.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/util/raw_ostream.hpp"
#include <filesystem>
#include <fstream>
#include <limits>
#include "subsystems/ExamplePivotSubsystem.hpp"
#include "subsystems/ExampleCustomSensorIO.hpp"
#include "subsystems/ExampleSuperstructureSubsystem.hpp"
#include "subsystems/ExampleVisionSubsystem.hpp"
#include "wpi/nt/BooleanTopic.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/framework/RobotBase.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <catch2/catch_test_macros.hpp>
#include "wpi/backend/NetworkTablesTelemetryBackend.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"
#include "wpi/telemetry/TelemetryRegistry.hpp"

namespace {
using namespace wpi::units::literals;
using DS = wpi::sim::DriverStationSim;
using Power = wpi::sim::RoboRioSim;

// Catch2 starts HAL but not RobotBase, so supply the normal drawing backend.
struct PivotDisplay {
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault();
    PivotDisplay() {
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExampleTurret",
            std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(nt, "/Telemetry"));
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExamplePivot",
            std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(nt, "/Telemetry"));
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExampleElevator",
            std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(nt, "/Telemetry"));
    }
    ~PivotDisplay() {
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExampleTurret", nullptr);
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExamplePivot", nullptr);
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExampleElevator", nullptr);
    }
};

struct Desktop {
    bool attached = DS::GetDsAttached();
    bool enabled = DS::GetEnabled();
    wpi::units::volt_t supply = Power::GetVInVoltage();
    chargerlib::BatterySimManager battery;

    Desktop() {
        DS::SetDsAttached(true);
        DS::SetEnabled(true);
        DS::NotifyNewData();
        battery.Update();
    }
    ~Desktop() {
        DS::SetDsAttached(attached);
        DS::SetEnabled(enabled);
        DS::NotifyNewData();
        Power::SetVInVoltage(supply);
    }
    void Tick(wpi::cmd::Subsystem& subsystem) {
        subsystem.Periodic();
        subsystem.SimulationPeriodic();
        battery.Update();
    }
};
}  // namespace

TEST_CASE("Examples: battery load steps and absolute DIO recovery", "[examples]") {
    Desktop desktop;
    chargerlib::BatteryHealthMonitor health;
    health.Update(Power::GetVInVoltage(), 0_A);
    auto load = desktop.battery.Register([] { return 50_A; });
    desktop.battery.Update();
    CHECK(health.Update(Power::GetVInVoltage(), 50_A).estimatedInternalResistanceOhms == Catch::Approx(.02));
    CHECK(health.Update(8_V, 60_A).weakBattery);
    CHECK(health.AlertActive());

    chargerlib::DutyCycleAbsoluteEncoderIO encoder{1, 0.25_tr, true};
    wpi::sim::DutyCycleEncoderSim pin{1};
    chargerlib::AbsoluteEncoderInputs feedback;
    pin.SetConnected(false);
    encoder.UpdateInputs(feedback);
    CHECK_FALSE(feedback.connected);
    pin.Set(.5);
    pin.SetConnected(true);
    encoder.UpdateInputs(feedback);
    REQUIRE(feedback.connected);
    CHECK(feedback.absolutePosition.value() == Catch::Approx(.75));
    CHECK(feedback.velocity == 0_tps);
}

TEST_CASE("Examples: paired axes share battery and discard disabled requests", "[examples]") {
    using namespace wpi::units;
    Desktop desktop;
    const auto model = wpi::math::DCMotor::KrakenX60();
    chargerlib::MotorIOSim a{model, kilogram_square_meter_t{.1}, {}, desktop.battery};
    chargerlib::MotorIOSim b{model, kilogram_square_meter_t{.1}, {}, desktop.battery};
    auto tick = [&](auto& pair) {
        pair.Periodic();
        a.Step(20_ms);
        b.Step(20_ms);
        desktop.battery.Update();
    };
    SECTION("Elbow branch and reach") {
        chargerlib::DoubleJointedArm arm{a, b, {1_m, 1_m}};
        const auto xy = arm.ForwardKinematics(.25_tr, -.25_tr);
        REQUIRE(arm.SetTarget(xy, true));
        tick(arm);
        CHECK(Power::GetVInVoltage() < 12_V);
        CHECK_FALSE(arm.SetTarget(wpi::math::Translation2d{3_m, 0_m}, false));
        tick(arm);
        CHECK_FALSE(arm.AtGoal());
        CHECK(Power::GetVInVoltage() == 12_V);
    }
    SECTION("Differential wrist") {
        chargerlib::DifferentialMechanism wrist{a, b, {}};
        const auto shafts = wrist.InverseKinematics({.25_tr, .125_tr});
        CHECK(shafts.left == .375_tr);
        CHECK(shafts.right == .125_tr);
        REQUIRE(wrist.SetGoal(wrist.ForwardKinematics(shafts)));
        tick(wrist);
        CHECK(Power::GetVInVoltage() < 12_V);
        for (bool enabled : {false, true}) {
            DS::SetEnabled(enabled);
            DS::NotifyNewData();
            tick(wrist);
            CHECK_FALSE(wrist.AtGoal());
            CHECK(Power::GetVInVoltage() == 12_V);
        }
    }
}

TEST_CASE("Examples: project ramp travel, lead a shot and regulate wheel speed", "[examples]") {
    using namespace wpi::units;
    chargerlib::TiltScaledOdometry wheel;
    REQUIRE(wheel.Update({1_m, {}}, {}, {}));
    const auto travel = wheel.Update({3_m, {}}, 30_deg, {});
    REQUIRE(travel);
    CHECK(travel->distance.value() == Catch::Approx(1 + std::sqrt(3.)));
    wheel.Reset();
    CHECK_FALSE(wheel.Update({1_m, {}}, radian_t{std::numeric_limits<double>::quiet_NaN()}, {}));
    const auto shot = chargerlib::ShootOnTheMove::Solve(
        wpi::math::Pose2d{travel->distance, 0_m, {}}, 0_mps, 1_mps,
        wpi::math::Translation2d{6_m, 0_m}, [](meter_t) { return 0.5_s; });
    REQUIRE(shot.converged);
    CHECK(shot.virtualTarget.Y() == -0.5_m);
    auto loop = chargerlib::LqrController::Velocity(2, .5, .25, 2, 20_ms, 6_V);
    double speed = 0;
    for (int i = 0; i < 150; ++i) {
        const auto voltage = loop.Calculate(speed, 2);
        REQUIRE(std::abs(voltage.value()) <= 6);
        speed += .02 * (voltage.value() - 2 * speed) / .5;
    }
    CHECK(speed == Catch::Approx(2).margin(.001));
}

TEST_CASE("Examples: wheel slip and impact diagnostics", "[examples]") {
    using namespace wpi::units;
    using wpi::math::Translation2d;
    chargerlib::SwerveSkidDetector skid{{Translation2d{0_m, 0.5_m}, Translation2d{0_m, -0.5_m},
                                         Translation2d{0_m, 0.25_m}, Translation2d{0_m, -0.25_m}}};
    std::array<wpi::math::SwerveModuleVelocity, 4> wheels{};
    wheels[0].velocity = 0.02_mps;
    CHECK(skid.Update(wheels, {}).skidRatio == 1);
    wheels[0].velocity = 1_mps;
    wheels[1].velocity = 3_mps;
    wheels[2].velocity = 1.5_mps;
    wheels[3].velocity = 2.5_mps;
    const radians_per_second_t omega{2};
    CHECK_FALSE(skid.Update(wheels, omega).isSkidding);
    wheels[1].velocity = 5_mps;
    CHECK(skid.Update(wheels, omega).isSkidding);
    CHECK(skid.Update(wheels, omega).skidRatio == 2);

    chargerlib::CollisionDetector impact{chargerlib::HorizontalJerk{45}, 100_ms};
    CHECK_FALSE(impact.Update({}, {}, 100_ms).collisionDetected);
    const auto hit = impact.Update(3_mps_sq, 4_mps_sq, 100_ms);
    CHECK(hit.jerk.value() == 50);
    CHECK(hit.collisionDetected);
    CHECK(impact.Update(hit.ax, hit.ay, 50_ms).collisionDetected);
    CHECK_FALSE(impact.Update(hit.ax, hit.ay, 50_ms).collisionDetected);
    CHECK_FALSE(impact.Update({}, {}, 0_ms).collisionDetected);
    CHECK(impact.Update(hit.ax, hit.ay, 20_ms).jerk.value() == 0);
}

TEST_CASE("Examples: dashboard auto selection reaches both sinks", "[examples]") {
    using namespace wpi::tunables;
    auto backend = std::make_shared<MockTunableBackend>();
    const auto prefix = GetTable().GetPath() + "ExampleAuto/";
    TunableRegistry::RegisterBackend(prefix, backend);
    auto nt = wpi::nt::NetworkTableInstance::GetDefault();
    std::string bytes;
    wpi::log::DataLogWriter log{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
    auto selected = nt.GetStringTopic("/ChargerLib/Auto/Selected").Subscribe("");
    auto options = nt.GetStringArrayTopic("/ChargerLib/Auto/Options").Subscribe({});
    const std::vector<std::string> names{"None", "Taxi"};
    chargerlib::LoggedAutoChooser chooser{names, log, nt};
    Publish("ExampleAuto", chooser.Tunable());
    TunableRegistry::Update();
    CHECK(selected.Get() == "None");
    CHECK(options.Get() == names);
    log.Flush();
    const auto initial = bytes.size();
    backend->SetString(prefix + "selected", "Taxi");
    TunableRegistry::Update();
    CHECK(chooser.GetSelected() == "Taxi");
    CHECK(selected.Get() == "Taxi");
    log.Flush();
    CHECK(bytes.find("Taxi", initial) != std::string::npos);
    CHECK(bytes.find("None", initial) != std::string::npos);
}

TEST_CASE("Examples: turret wraps within travel and drops stale requests", "[examples]") {
    using Mode = chargerlib::TurretMode;
    Desktop desktop;
    PivotDisplay display;
    subsystems::ExampleTurretSubsystem turret{desktop.battery};
    auto poses = display.nt.GetStructArrayTopic<wpi::math::Pose3d>("/Subsystems/Robot3D/Setpoint").Subscribe({});
    desktop.Tick(turret);
    REQUIRE(turret.IsCalibrated());
    auto command = turret.GoToAngleCommand(0.875_tr);
    command.get()->Initialize();
    desktop.Tick(turret);
    REQUIRE(turret.State().mode == Mode::Wrapped);
    CHECK(turret.State().setpoint == -0.125_tr);
    const auto links = poses.Get();
    REQUIRE(links.size() == 2);
    CHECK(links[1].Y() < -0.2_m);
    SECTION("measured pinions follow through wrap") {
        for (int i = 0; i < 200 && !turret.State().atGoal; ++i) desktop.Tick(turret);
        CHECK(turret.State().atGoal);
    }
    SECTION("disconnect requires a new request") {
        turret.SetSimConnected(false);
        desktop.Tick(turret);
        CHECK_FALSE(turret.IsCalibrated());
        CHECK(turret.State().mode == Mode::Disabled);
        turret.SetSimConnected(true);
        desktop.Tick(turret);
        CHECK(turret.IsCalibrated());
        CHECK(turret.State().mode == Mode::Disabled);
    }
    SECTION("disable and re-enable") {
        DS::SetEnabled(false);
        DS::NotifyNewData();
        desktop.Tick(turret);
        DS::SetEnabled(true);
        DS::NotifyNewData();
        desktop.Tick(turret);
        CHECK(turret.State().mode == Mode::Disabled);
    }
    command.get()->End(true);
    CHECK(turret.State().mode == Mode::Disabled);
    auto invalid = turret.GoToAngleCommand(wpi::units::turn_t{std::numeric_limits<double>::quiet_NaN()});
    invalid.get()->Initialize();
    desktop.Tick(turret);
    CHECK(turret.State().mode == Mode::Disabled);
    invalid.get()->End(false);
}

TEST_CASE("Examples: flywheel preset coasts and requires live velocity feedback", "[examples]") {
    const auto preset = chargerlib::FlywheelPreset();
    CHECK_FALSE(preset.motor.brakeMode);
    chargerlib::MotorInputs sample{};
    sample.velocity = 10_tps;
    CHECK_FALSE(preset.AtVelocity(sample, 10_tps));
    sample.connected = true;
    CHECK(preset.AtVelocity(sample, 10_tps));
    CHECK_FALSE(preset.AtVelocity(sample, 12_tps));
}

TEST_CASE("Examples: coordinated requests interlock, interrupt and forget disabled actions", "[examples]") {
    using Coordinator = subsystems::ExampleSuperstructureSubsystem;
    using Wanted = Coordinator::WantedState;
    using State = Coordinator::SystemState;
    Desktop desktop;
    PivotDisplay display;
    subsystems::ExampleIntakeSubsystem intake{desktop.battery};
    subsystems::ExamplePivotSubsystem pivot{desktop.battery};
    Coordinator coordinator{intake, pivot};
    auto reason = display.nt.GetStringTopic("/Subsystems/Superstructure/BlockingReason").Subscribe("");
    auto transition = display.nt.GetStringTopic("/Subsystems/Superstructure/SystemTransition").Subscribe("");
    auto tick = [&] {
        pivot.Periodic();
        coordinator.Periodic();
        intake.Periodic();
        pivot.SimulationPeriodic();
        intake.SimulationPeriodic();
        desktop.battery.Update();
    };
    auto score = coordinator.ScoreWhenReadyCommand();
    SECTION("startup before the first encoder sample") {
        score.get()->Initialize();
        coordinator.Periodic();
        intake.Periodic();
        CHECK(coordinator.State() == State::kPreparingToScore);
        CHECK(reason.Get() == "PivotNotCalibrated");
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        score.get()->End(true);
        tick();
        CHECK(pivot.IsCalibrated());
        CHECK(coordinator.State() == State::kIdle);
    }
    SECTION("score only after reaching the requested angle") {
        tick();
        score.get()->Initialize();
        tick();
        REQUIRE(coordinator.State() == State::kPreparingToScore);
        for (int i = 0; i < 250 && !pivot.State().atGoal; ++i) {
            REQUIRE(coordinator.BlockingReason() == "WaitingForPivot");
            REQUIRE(intake.State().mode == chargerlib::RollerMode::Disabled);
            tick();
        }
        REQUIRE(pivot.State().atGoal);
        CHECK(coordinator.State() == State::kScoring);
        CHECK(transition.Get() == "PreparingToScore -> Scoring");
        CHECK(reason.Get() == "None");
        CHECK(intake.State().mode == chargerlib::RollerMode::Velocity);
        score.get()->End(true);
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
    }
    SECTION("manual feed releases to idle") {
        auto feed = coordinator.RequestStateCommand(Wanted::kManualFeed);
        feed.get()->Initialize();
        tick();
        CHECK(coordinator.State() == State::kManualFeeding);
        CHECK(intake.State().mode == chargerlib::RollerMode::Velocity);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
        feed.get()->End(true);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
    }
    SECTION("disable clears the request even before scheduler cancellation") {
        auto collect = coordinator.RequestStateCommand(Wanted::kIntake);
        collect.get()->Initialize();
        tick();
        tick();
        REQUIRE(coordinator.State() == State::kIntaking);
        REQUIRE(pivot.State().goalPosition == pivot.stowAngle);
        DS::SetEnabled(false);
        DS::NotifyNewData();
        tick();
        CHECK(coordinator.Wanted() == Wanted::kIdle);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(reason.Get() == "Disabled");
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
        DS::SetEnabled(true);
        DS::NotifyNewData();
        collect.get()->Execute();
        tick();
        CHECK(coordinator.Wanted() == Wanted::kIdle);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(reason.Get() == "None");
        collect.get()->End(true);
    }
}

TEST_CASE("Examples: MegaTag2 seeds orientation, rejects bad frames and recovers", "[examples]") {
    using Vision = subsystems::ExampleVisionSubsystem;
    auto camera = std::make_unique<chargerlib::VisionIOSim>();
    auto* sim = camera.get();
    sim->SetConnected(true);
    chargerlib::MegaTag2Estimate frame{{2_m, 3_m, wpi::math::Rotation2d{30_deg}}, 9.9_s, 2, 2_m, 0.5};
    sim->SetMegaTag2(frame);
    Vision::Motion motion{{1_m, 1_m, wpi::math::Rotation2d{90_deg}}, 0.25_tps};
    int calls = 0;
    Vision vision{std::move(camera), [&] { return motion; }, [&](auto pose, auto time, auto noise) {
        ++calls;
        CHECK(pose == frame.pose);
        CHECK(time == frame.timestamp);
        CHECK(noise[0] == noise[1]);
        for (double sigma : noise) {
            CHECK(std::isfinite(sigma));
            CHECK(sigma > 0);
        }
    }, [] { return 10_s; }};
    auto nt = wpi::nt::NetworkTableInstance::GetDefault();
    auto reason = nt.GetStringTopic("/Subsystems/Vision/limelight-front/RejectionReason").Subscribe("");
    auto accepted = nt.GetBooleanTopic("/Subsystems/Vision/limelight-front/Accepted").Subscribe(false);
    auto connected = nt.GetBooleanTopic("/Subsystems/Vision/limelight-front/Connected").Subscribe(false);
    auto filtered = nt.GetStructTopic<wpi::math::Pose2d>("/Subsystems/Vision/limelight-front/FilteredPose").Subscribe({});
    vision.Periodic();
    REQUIRE(calls == 1);
    REQUIRE(sim->GetLastRobotOrientation());
    CHECK(sim->GetLastRobotOrientation()->yaw == 0.25_tr);
    CHECK(sim->GetLastRobotOrientation()->yawRate == motion.yawRate);
    CHECK(accepted.Get());
    CHECK(filtered.Get() == frame.pose);
    vision.Periodic();
    CHECK(reason.Get() == "DuplicateTimestamp");
    motion.yawRate = 3_tps;
    vision.Periodic();
    CHECK(reason.Get() == "ExcessiveYawRate");
    motion.yawRate = 0_tps;
    sim->SetMegaTag2({});
    vision.Periodic();
    CHECK(reason.Get() == "NoTags");
    frame.timestamp = 9.95_s;
    sim->SetMegaTag2(frame);
    sim->SetConnected(false);
    vision.Periodic();
    CHECK(vision.DisconnectAlert());
    CHECK_FALSE(connected.Get());
    CHECK_FALSE(accepted.Get());
    CHECK(reason.Get() == "Disconnected");
    REQUIRE(calls == 1);
    sim->SetConnected(true);
    vision.Periodic();
    CHECK_FALSE(vision.DisconnectAlert());
    CHECK(connected.Get());
    CHECK(reason.Get() == "None");
    CHECK(calls == 2);
}

TEST_CASE("Examples: intake spins and stops on release or stop command", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    Desktop desktop;
    subsystems::ExampleIntakeSubsystem intake{desktop.battery};
    desktop.Tick(intake);
    const auto idle = Power::GetVInVoltage();
    auto run = intake.IntakeCommand();
    run.get()->Initialize();
    bool loaded = false;
    for (int i = 0; i < 100; ++i) {
        run.get()->Execute();
        desktop.Tick(intake);
        loaded |= Power::GetVInVoltage() < idle;
    }
    CHECK(loaded);
    CHECK(intake.Inputs().velocity > 1_tps);
    SECTION("button released") { run.get()->End(true); }
    SECTION("explicit stop") {
        auto stop = intake.StopCommand();
        stop.get()->Initialize();
        stop.get()->End(false);
    }
    for (int i = 0; i < 100; ++i) desktop.Tick(intake);
    CHECK(intake.Inputs().appliedVoltage == 0_V);
    CHECK(std::abs(intake.Inputs().velocity.value()) < 0.01);
}

TEST_CASE("Examples: pivot clamps both ends and stows", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    Desktop desktop;
    PivotDisplay display;
    auto degrees = display.nt.GetDoubleTopic("/Telemetry/ExamplePivot/Hinge/Arm/angle").Subscribe(-1);
    subsystems::ExamplePivotSubsystem pivot{desktop.battery};
    desktop.Tick(pivot); // Calibrate from the simulated absolute encoder first.
    auto move = [&](wpi::cmd::CommandPtr command, wpi::units::turn_t expected) {
        command.get()->Initialize();
        for (int i = 0; i < 220; ++i) {
            command.get()->Execute();
            desktop.Tick(pivot);
            const auto& state = pivot.State();
            REQUIRE(state.goalPosition == expected);
            REQUIRE(state.measuredPosition >= 0_tr);
            REQUIRE(state.measuredPosition <= 0.25_tr);
            REQUIRE(state.setpointPosition >= 0_tr);
            REQUIRE(state.setpointPosition <= 0.25_tr);
        }
        CHECK(pivot.State().atGoal);
        CHECK(std::abs(degrees.Get() - pivot.State().measuredPosition.value() * 360.0) < 0.001);
        CHECK(std::abs((pivot.State().measuredPosition - expected).value()) < 0.005);
        command.get()->End(true);
        desktop.Tick(pivot);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
    };
    move(pivot.GoToAngleCommand(0.5_tr), 0.25_tr);
    move(pivot.StowCommand(), 0.02_tr);
    move(pivot.GoToAngleCommand(-0.1_tr), 0_tr);
}

TEST_CASE("Examples: elevator limits, gravity, disabled requests and recovery", "[examples]") {
    Desktop desktop;
    PivotDisplay display;
    subsystems::ExampleElevatorSubsystem lift{desktop.battery};
    desktop.Tick(lift);
    auto raise = lift.GoToHeightCommand(2_m);
    raise.get()->Initialize();
    for (int i = 0; i < 200; ++i) desktop.Tick(lift);
    CHECK(lift.State().goalPosition == 1_m);
    REQUIRE(lift.AtGoal());
    const auto top = lift.State().measuredPosition;
    raise.get()->End(true);
    for (int i = 0; i < 40; ++i) desktop.Tick(lift);
    CHECK(lift.State().measuredPosition < top);
    CHECK_FALSE(lift.AtGoal());
    lift.SetGoal(-1_m);
    desktop.Tick(lift);
    CHECK(lift.State().goalPosition == 0_m);
    lift.SetGoal(wpi::units::meter_t{std::numeric_limits<double>::quiet_NaN()});
    CHECK(lift.State().activeMode == chargerlib::ProfiledMode::Disabled);
    lift.SetGoal(0.5_m);
    DS::SetEnabled(false);
    DS::NotifyNewData();
    desktop.Tick(lift);
    lift.SetGoal(0.8_m);
    DS::SetEnabled(true);
    DS::NotifyNewData();
    desktop.Tick(lift);
    CHECK(lift.State().activeMode == chargerlib::ProfiledMode::Disabled);
    lift.SetGoal(0.5_m);
    for (int i = 0; i < 150; ++i) desktop.Tick(lift);
    CHECK(lift.AtGoal());
    auto stop = lift.StopCommand();
    stop.get()->Initialize();
    stop.get()->End(false);
    CHECK_FALSE(lift.AtGoal());
}

TEST_CASE("Examples: locked pivot falls to the hard stop; 3D arrays share one frame", "[examples]") {
    Desktop desktop;
    PivotDisplay display;
    subsystems::ExamplePivotSubsystem pivot{desktop.battery};
    subsystems::ExampleElevatorSubsystem lift{desktop.battery};
    auto poses = display.nt.GetStructArrayTopic<wpi::math::Pose3d>("/Subsystems/Robot3D/Measured").Subscribe({});
    CHECK_FALSE(pivot.TuningEnabled());
    desktop.Tick(pivot);
    pivot.SetGoal(0.12_tr);
    for (int i = 0; i < 120; ++i) desktop.Tick(pivot);
    REQUIRE(pivot.State().measuredPosition > 0.1_tr);
    desktop.Tick(lift);
    const auto frame = poses.Get();
    REQUIRE(frame.size() == 2);
    CHECK(frame[0].Rotation().Y() < 0_rad);
    CHECK(frame[1].Z() == lift.State().measuredPosition);
    pivot.Stop();
    for (int i = 0; i < 300; ++i) desktop.Tick(pivot);
    CHECK(pivot.State().measuredPosition == 0_tr);
}

TEST_CASE("Examples: simulated cameras have independent timestamp histories", "[examples]") {
    using Vision = subsystems::ExampleVisionSubsystem;
    using Cameras = std::vector<Vision::CameraConfig>;
    auto now = 10_s;
    Vision::Motion motion{{0.2_m, 0.2_m, {}}, 0_tps};
    int accepted = 0;
    auto read = [&] { return motion; };
    auto consume = [&](auto pose, auto capture, auto) {
        CHECK(pose == motion.pose);
        CHECK(capture == now - 30_ms);
        ++accepted;
    };
    CHECK_THROWS_AS((Vision{read, consume, Cameras{}}), std::invalid_argument);
    CHECK_THROWS_AS((Vision{read, consume, Cameras{{"a"}, {"a"}}}), std::invalid_argument);
    Vision vision{read, consume, Cameras{{"left"}, {"right"}}, [&] { return now; }};
    vision.Periodic();
    REQUIRE(accepted == 2);
    vision.Periodic();
    CHECK(accepted == 2);
    now += 20_ms;
    motion.yawRate = 3_tps;
    vision.Periodic();
    CHECK(accepted == 2);
    motion.yawRate = 0_tps;
    motion.pose = {0.5_m, 0.2_m, {}};
    vision.Periodic();
    CHECK(accepted == 4);
}

TEST_CASE("Examples: offline MegaTag2 replay uses recorded time, not wall time", "[examples][replay]") {
    using namespace chargerlib;
    constexpr auto key = "/Subsystems/Vision/limelight-front/Inputs";
    std::string bytes;
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        wpi::log::StructLogEntry<VisionInputs> entry{writer, key};
        VisionInputs sample{};
        sample.connected = true;
        sample.megaTag2 = {{2_m, 3_m, {}}, 9.97_s, 2, 2_m, 0.5};
        entry.Append(sample, 10'000'000'000LL);
        entry.Append(sample, 10'020'000'000LL);
        sample.connected = false;
        entry.Append(sample, 10'040'000'000LL);
        sample.connected = true;
        sample.megaTag2.timestamp = 10.03_s;
        entry.Append(sample, 10'060'000'000LL);
        writer.Flush();
    }
    const auto path = std::filesystem::current_path() / "ExampleVisionReplay.wpilog";
    REQUIRE_FALSE(std::filesystem::exists(path));
    {
        std::ofstream file{path, std::ios::binary};
        file << bytes;
        REQUIRE(file.good());
    }
    using enum VisionRejectReason;
    const std::array expected{None, DuplicateTimestamp, Disconnected, None};
    for (int pass = 0; pass < 2; ++pass) {
        LogReplayReader reader{path.string()};
        VisionPoseFilter filter{{.maxX = 17_m, .maxY = 9_m, .allowMegaTag1Fallback = false}};
        std::size_t index = 0;
        auto count = reader.ForEach<VisionInputs>(key, [&](auto ns, const auto& inputs) {
            const auto result = filter.Evaluate(inputs, 0_tps, VisionFilterMode::EnabledTracking,
                wpi::units::second_t{static_cast<double>(ns) * 1e-9});
            CHECK(result.reason == expected.at(index));
            CHECK(result.measurement.has_value() == (expected.at(index) == None));
            ++index;
        });
        CHECK(count == expected.size());
    }
    CHECK(std::filesystem::remove(path));
}

TEST_CASE("Examples: custom sensor logs both switches as a typed snapshot", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    using Inputs = example_sensor::Inputs;
    using Codec = wpi::util::Struct<Inputs>;
    auto sub = wpi::nt::NetworkTableInstance::GetDefault()
        .GetStructTopic<Inputs>("/Subsystems/Gate/Inputs").Subscribe({});
    example_sensor::ExampleCustomSensorIO sensor;
    for (const auto expected : {Inputs{true, false}, Inputs{false, true}}) {
        sensor.SetSimInputs(expected);
        sensor.Periodic();
        std::array<std::uint8_t, Codec::GetSize()> bytes{};
        Codec::Pack(bytes, sensor.GetInputs());
        CHECK(bytes[0] == expected.entryBlocked);
        CHECK(bytes[1] == expected.exitBlocked);
        for (auto actual : {Codec::Unpack(bytes), sub.Get()}) {
            CHECK(actual.entryBlocked == expected.entryBlocked);
            CHECK(actual.exitBlocked == expected.exitBlocked);
        }
    }
}