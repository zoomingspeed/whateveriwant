#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/mechanisms/ProfiledLinearMechanism.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "wpi/backend/NetworkTablesTelemetryBackend.hpp"
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"
#include "wpi/telemetry/Telemetry.hpp"
#include "wpi/telemetry/TelemetryRegistry.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/util/raw_ostream.hpp"

using namespace chargerlib;
using namespace wpi::units;
using namespace wpi::units::literals;

namespace {
constexpr auto dt = 20_ms;
using DS = wpi::sim::DriverStationSim;
using Rio = wpi::sim::RoboRioSim;

struct SimEnvironment {
    bool enabled = DS::GetEnabled();
    bool attached = DS::GetDsAttached();
    volt_t supply = Rio::GetVInVoltage();
    SimEnvironment() {
        DS::SetDsAttached(true);
        Enable(true);
        Rio::SetVInVoltage(12_V);
    }
    ~SimEnvironment() {
        DS::SetDsAttached(attached);
        Enable(enabled);
        Rio::SetVInVoltage(supply);
    }
    static void Enable(bool value) {
        DS::SetEnabled(value);
        DS::NotifyNewData();
    }
};

struct LocalTables {
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::Create();
    ~LocalTables() { wpi::nt::NetworkTableInstance::Destroy(nt); }
};

struct Logs : LocalTables {
    std::string bytes;
    wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
};

struct RecordingMotor final : MotorIO {
    enum class Output { Disabled, Voltage, Position, Velocity };
    MotorInputs inputs{.connected = true};
    Output output = Output::Disabled;
    double requested = 0.0;
    void UpdateInputs(MotorInputs& out) const override { out = inputs; }
    void SetVoltage(volt_t target) override { output = Output::Voltage; requested = target.value(); }
    void SetPosition(turn_t target) override { output = Output::Position; requested = target.value(); }
    void SetVelocity(turns_per_second_t target) override { output = Output::Velocity; requested = target.value(); }
    void Disable() override { output = Output::Disabled; requested = 0.0; }
};

PivotConfig PivotOptions() { return {"/Pivot", -0.25_tr, 0.5_tr, {1_tps, 4_tr_per_s_sq}, 0.015_tr}; }
LinearConfig LinearOptions() { return {"/Linear", 0_m, 1_m, 0.1_m, {0.8_mps, 2_mps_sq}, 0.015_m}; }

template <typename T>
auto Pack(const T& value) {
    std::array<std::uint8_t, wpi::util::Struct<T>::GetSize()> bytes{};
    wpi::util::PackStruct(bytes, value);
    return bytes;
}

template <typename State>
void CheckLog(const Logs& sink, std::string_view path, const State& expected) {
    const std::span raw{reinterpret_cast<const std::uint8_t*>(sink.bytes.data()), sink.bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    REQUIRE(reader.IsValid());
    const auto type = std::string{"struct:"} + std::string{wpi::util::Struct<State>::GetTypeName()};
    int id = -1;
    int samples = 0;
    bool schemaFound = false;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) {
            if (start.name == path) {
                id = start.entry;
                CHECK(start.type == type);
            }
            schemaFound |= start.name == "/.schema/" + type;
        } else if (record.GetEntry() == id) {
            REQUIRE(record.GetRaw().size() == wpi::util::Struct<State>::GetSize());
            CHECK(Pack(wpi::util::UnpackStruct<State>(record.GetRaw())) == Pack(expected));
            ++samples;
        }
    }
    CHECK(schemaFound);
    CHECK(samples == 1);
}
}  // namespace

TEST_CASE("Mechanism structs have explicit portable wire layouts", "[chargerlib][mechanisms]") {
    using R = wpi::util::Struct<RollerState>;
    using P = wpi::util::Struct<PivotState>;
    using L = wpi::util::Struct<LinearState>;
    CHECK(R::GetTypeName() == "ChargerLibRollerState");
    CHECK(P::GetTypeName() == "ChargerLibPivotState");
    CHECK(L::GetTypeName() == "ChargerLibLinearState");
    CHECK(R::GetSchema() == "uint8 mode;double targetVolts;double targetVelocityTurnsPerSecond;bool atTarget;bool gamePieceDetected");
    CHECK(P::GetSchema() == "double goalPositionTurns;double setpointPositionTurns;double setpointVelocityTurnsPerSecond;double measuredPositionTurns;bool atGoal;uint8 activeMode");
    CHECK(L::GetSchema() == "double goalPositionMeters;double setpointPositionMeters;double setpointVelocityMetersPerSecond;double measuredPositionMeters;bool atGoal;uint8 activeMode");
    const auto roller = Pack(RollerState{RollerMode::Velocity, -1_V, 2_tps, true, false});
    const std::array<std::uint8_t, 19> rollerExpected{2, 0,0,0,0,0,0,0xf0,0xbf, 0,0,0,0,0,0,0,0x40, 1,0};
    CHECK(roller.size() == rollerExpected.size());
    CHECK(std::ranges::equal(roller, rollerExpected));
    CHECK(Pack(R::Unpack(rollerExpected)) == roller);
    const std::array<std::uint8_t, 34> positionExpected{
        0,0,0,0,0,0,0xf0,0x3f, 0,0,0,0,0,0,0,0xc0, 0,0,0,0,0,0,8,0x40, 0,0,0,0,0,0,0x10,0xc0, 1,2};
    const auto pivot = Pack(PivotState{1_tr, -2_tr, 3_tps, -4_tr, true, ProfiledMode::ProfiledPosition});
    const auto linear = Pack(LinearState{1_m, -2_m, 3_mps, -4_m, true, ProfiledMode::ProfiledPosition});
    CHECK(std::ranges::equal(pivot, positionExpected));
    CHECK(std::ranges::equal(linear, positionExpected));
    CHECK(Pack(P::Unpack(positionExpected)) == pivot);
    CHECK(Pack(L::Unpack(positionExpected)) == linear);
    CHECK(static_cast<int>(RollerMode::Disabled) == 0);
    CHECK(static_cast<int>(RollerMode::Voltage) == 1);
    CHECK(static_cast<int>(ProfiledMode::Disabled) == 0);
    CHECK(static_cast<int>(ProfiledMode::Voltage) == 1);
}

TEST_CASE("Mechanisms publish motor and state structs to isolated NT and WPILOG", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    motor.inputs.position = 0.25_tr;
    motor.inputs.velocity = 2_tps;
    RollerMechanism roller{motor, {"/Roller", 0.01_tps}, logs.writer, logs.nt};
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt};
    ProfiledLinearMechanism linear{motor, LinearOptions(), logs.writer, logs.nt};
    auto r = logs.nt.GetStructTopic<RollerState>("/Roller/State").Subscribe({});
    auto p = logs.nt.GetStructTopic<PivotState>("/Pivot/State").Subscribe({});
    auto l = logs.nt.GetStructTopic<LinearState>("/Linear/State").Subscribe({});
    auto rm = logs.nt.GetStructTopic<MotorInputs>("/Roller/MotorInputs").Subscribe({});
    auto pm = logs.nt.GetStructTopic<MotorInputs>("/Pivot/MotorInputs").Subscribe({});
    auto lm = logs.nt.GetStructTopic<MotorInputs>("/Linear/MotorInputs").Subscribe({});
    roller.SetVelocity(2_tps);
    pivot.SetGoal(0.4_tr);
    linear.SetGoal(0.8_m);
    roller.Periodic();
    pivot.Periodic(dt);
    linear.Periodic(dt);
    CHECK(r.Get().atTarget);
    CHECK(p.Get().measuredPosition == 0.25_tr);
    CHECK(l.Get().measuredPosition == 0.025_m);
    CHECK(Pack(r.Get()) == Pack(roller.GetState()));
    CHECK(Pack(p.Get()) == Pack(pivot.GetState()));
    CHECK(Pack(l.Get()) == Pack(linear.GetState()));
    for (auto input : {rm.Get(), pm.Get(), lm.Get()}) CHECK(Pack(input) == Pack(motor.inputs));
    logs.writer.Flush();
    CheckLog(logs, "/Roller/State", r.Get());
    CheckLog(logs, "/Pivot/State", p.Get());
    CheckLog(logs, "/Linear/State", l.Get());
    for (auto path : {"/Roller/MotorInputs", "/Pivot/MotorInputs", "/Linear/MotorInputs"}) {
        CheckLog(logs, path, motor.inputs);
    }
}

TEST_CASE("Roller sim closes the velocity loop and fuses connected sensors", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    BatterySimManager battery;
    DigitalSensorIOSim beam;
    DistanceSensorIOSim distance;
    const auto model = wpi::math::DCMotor::KrakenX60();
    MotorConfig config{.gearRatio = 10.0};
    config.velocity.kV = model.Voltage({}, 10_tps) / 1_tps;
    MotorIOSim motor{model, 0.01_kg_sq_m, config, battery};
    RollerMechanism roller{motor, {"/Roller", 0.06_tps}, logs.writer, logs.nt, &beam, &distance};
    auto tick = [&] { roller.Periodic(); motor.Step(dt); battery.Update(); };
    CHECK_FALSE(roller.HasGamePiece());
    beam.SetTriggered(true);
    beam.SetConnected(true);
    tick();
    CHECK(roller.HasGamePiece());
    beam.SetConnected(false);
    tick();
    CHECK_FALSE(roller.HasGamePiece());
    distance.SetConnected(true);
    distance.SetDetectionThreshold(0.2_m);
    distance.SetDistance(0.1_m);
    tick();
    CHECK(roller.HasGamePiece());
    distance.SetDistance(0.3_m);
    tick();
    CHECK_FALSE(roller.HasGamePiece());
    roller.SetVoltage(5_V);
    for (int i = 0; i < 25; ++i) tick();
    CHECK(roller.GetInputs().velocity > 0_tps);
    roller.SetVoltage(-5_V);
    for (int i = 0; i < 25; ++i) tick();
    CHECK(roller.GetInputs().velocity < 0_tps);
    roller.SetVelocity(2_tps);
    tick();
    CHECK_FALSE(roller.AtVelocity(0.06_tps));
    for (int i = 0; i < 125; ++i) tick();
    CHECK(roller.AtVelocity(0.06_tps));
    CHECK(roller.GetState().mode == RollerMode::Velocity);
    roller.Stop();
    CHECK_FALSE(roller.AtVelocity(1_tps));
    for (int i = 0; i < 5; ++i) tick();
    CHECK(roller.GetInputs().appliedVoltage == 0_V);
    CHECK(Rio::GetVInVoltage() == 12_V);
}

TEST_CASE("Roller drops commands on lost motor feedback or disable", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    RollerMechanism roller{motor, {"/Roller", 0.05_tps}, logs.writer, logs.nt};
    roller.SetVelocity(2_tps);
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Velocity);
    CHECK_FALSE(roller.HasGamePiece());
    motor.inputs.connected = false;
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    motor.inputs.connected = true;
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    roller.SetVoltage(4_V);
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Voltage);
    SimEnvironment::Enable(false);
    roller.Periodic();
    SimEnvironment::Enable(true);
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Disabled);
}

TEST_CASE("Pivot changes profile speed on the same simulated position gains", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    BatterySimManager battery;
    const MotorConfig gains{.gearRatio = 10.0};
    auto run = [&](std::optional<ProfileConstraints> override) {
        MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m, gains, battery};
        ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt};
        int profileTicks = 0;
        int settledTicks = 0;
        double maxVelocity = 0.0;
        for (int i = 1; i <= 450; ++i) {
            pivot.SetGoal(0.4_tr, override);  // Repetition must not reset progress.
            pivot.Periodic(dt);
            const auto& state = pivot.GetState();
            maxVelocity = std::max(maxVelocity, std::abs(state.setpointVelocity.value()));
            if (!profileTicks && state.setpointPosition == 0.4_tr && state.setpointVelocity == 0_tps) profileTicks = i;
            if (!profileTicks) CHECK_FALSE(pivot.AtGoal(1_tr));
            if (!settledTicks && pivot.AtGoal(0.015_tr)) settledTicks = i;
            motor.Step(dt);
            battery.Update();
        }
        REQUIRE(profileTicks > 0);
        REQUIRE(settledTicks >= profileTicks);
        CHECK(pivot.AtGoal(0.015_tr));
        CHECK(pivot.GetInputs().position.value() == Catch::Approx(0.4).margin(0.015));
        CHECK(maxVelocity <= override.value_or(PivotOptions().constraints).maxVelocity.value() + 1e-9);
        return profileTicks;
    };
    const int fast = run(std::nullopt);
    const int slow = run(ProfileConstraints{0.2_tps, 0.8_tr_per_s_sq});
    CHECK(slow > fast + 30);
}

TEST_CASE("Pivot safely clamps, retargets, brakes and re-seeds", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt};
    pivot.SetGoal(4_tr);
    pivot.Periodic(dt);
    CHECK(pivot.GetState().goalPosition == 0.5_tr);
    for (int i = 0; i < 10; ++i) pivot.Periodic(dt);
    REQUIRE(pivot.GetState().setpointVelocity > 0.2_tps);
    auto previous = pivot.GetState();
    pivot.SetGoal(-2_tr, ProfileConstraints{0.2_tps, 1_tr_per_s_sq});
    pivot.Periodic(dt);
    CHECK(pivot.GetState().goalPosition == -0.25_tr);
    CHECK(pivot.GetState().setpointPosition > previous.setpointPosition);
    CHECK(pivot.GetState().setpointVelocity.value() == Catch::Approx(previous.setpointVelocity.value() - 0.02));
    CHECK(motor.output == RecordingMotor::Output::Position);
    for (int i = 0; i < 250; ++i) pivot.Periodic(dt);
    CHECK(pivot.GetState().setpointPosition == -0.25_tr);
    pivot.SetGoal(0.5_tr);  // Returns to the fast default.
    for (int i = 0; i < 20; ++i) pivot.Periodic(dt);
    CHECK(pivot.GetState().setpointVelocity > 0.2_tps);
    pivot.Stop();
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    motor.inputs.position = 0.3_tr;
    motor.inputs.velocity = -0.1_tps;
    pivot.SetGoal(0.5_tr);
    pivot.Periodic(dt);
    CHECK(motor.requested == 0.3);
    CHECK(pivot.GetState().setpointVelocity == -0.1_tps);
    pivot.SetVoltage(3_V);
    pivot.Periodic(dt);
    CHECK(motor.requested == 3.0);
    motor.inputs.position = 0.5_tr;
    pivot.Periodic(dt);
    CHECK(motor.requested == 0.0);
    pivot.SetVoltage(-3_V);
    pivot.Periodic(dt);
    CHECK(motor.requested == -3.0);
    motor.inputs.position = -0.25_tr;
    pivot.Periodic(dt);
    CHECK(motor.requested == 0.0);
    motor.inputs.position = 0.11_tr;
    pivot.SetGoal(0.2_tr);
    pivot.Periodic(dt);
    CHECK(motor.requested == 0.11);
    motor.inputs.connected = false;
    pivot.Periodic(dt);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    motor.inputs.connected = true;
    pivot.Periodic(dt);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    pivot.SetVoltage(3_V);
    SimEnvironment::Enable(false);
    pivot.Periodic(dt);
    SimEnvironment::Enable(true);
    pivot.Periodic(dt);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
}

TEST_CASE("Active mechanisms cannot replay a request after invalid input", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    const volt_t nan{std::numeric_limits<double>::quiet_NaN()};
    RollerMechanism roller{motor, {"/Roller", 0.1_tps}, logs.writer, logs.nt};
    roller.SetVoltage(6_V);
    roller.Periodic();
    REQUIRE(motor.requested == 6);
    CHECK_THROWS_AS(roller.SetVoltage(nan), std::invalid_argument);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    roller.Periodic();
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt};
    ProfiledLinearMechanism linear{motor, LinearOptions(), logs.writer, logs.nt};
    auto verify = [&](auto& mechanism, auto target, auto badLimits) {
        mechanism.SetVoltage(3_V);
        mechanism.Periodic(dt);
        REQUIRE(motor.requested == 3);
        CHECK_THROWS_AS(mechanism.SetGoal(target, badLimits), std::invalid_argument);
        CHECK(motor.output == RecordingMotor::Output::Disabled);
        mechanism.Periodic(dt);
        CHECK(motor.output == RecordingMotor::Output::Disabled);
        mechanism.SetGoal(target);
        mechanism.Periodic(dt);
        CHECK_THROWS_AS(mechanism.SetVoltage(nan), std::invalid_argument);
        CHECK(motor.output == RecordingMotor::Output::Disabled);
    };
    verify(pivot, 0.2_tr, ProfileConstraints{});
    verify(linear, 0.2_m, LinearProfileConstraints{});
}

TEST_CASE("Pivot loses its frame on dropout or silent reset", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    AbsoluteEncoderIOSim encoder;
    encoder.SetPosition(0.5_tr);
    encoder.SetConnected(true);
    motor.inputs.position = 0.25_tr;
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt, &encoder};
    pivot.Periodic(dt);
    REQUIRE(pivot.IsCalibrated());
    pivot.SetVoltage(-2_V);
    SECTION("feedback gap") { motor.inputs.connected = false; }
    SECTION("relative jump") { motor.inputs.position = 0_tr; }
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    motor.inputs.connected = true;
    motor.inputs.position = 0_tr;
    encoder.SetConnected(false);
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    encoder.SetConnected(true);
    pivot.SetVoltage(-3_V);
    pivot.Periodic(dt);
    REQUIRE(pivot.IsCalibrated());
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    CHECK(pivot.GetState().measuredPosition == 0.5_tr);
    pivot.SetVoltage(3_V);
    pivot.Periodic(dt);
    CHECK(motor.requested == 0);
}

TEST_CASE("Pivot absolute limits veto even velocity-masked relative resets", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    for (bool upper : {false, true}) {
        for (bool profile : {false, true}) {
            for (double step : {0.002, 0.015, 0.060}) {
                CAPTURE(upper, profile, step);
                Logs logs;
                RecordingMotor motor;
                AbsoluteEncoderIOSim encoder;
                encoder.SetConnected(true);
                encoder.SetPosition(upper ? 0.5_tr : 0.75_tr);
                motor.inputs.position = turn_t{upper ? step : -step};
                motor.inputs.velocity = step > 0.025 ? 1_tps : 0_tps;
                ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt, &encoder};
                pivot.Periodic(dt);
                REQUIRE(pivot.IsCalibrated());
                if (profile) pivot.SetGoal(upper ? 0.5_tr : -0.25_tr);
                else pivot.SetVoltage(upper ? 3_V : -3_V);
                pivot.Periodic(dt);
                motor.inputs.position = 0_tr;
                motor.inputs.velocity = 0_tps;
                pivot.Periodic(dt);
                CHECK_FALSE(pivot.IsCalibrated());
                CHECK(motor.output == RecordingMotor::Output::Disabled);
                pivot.Periodic(dt);
                REQUIRE(pivot.IsCalibrated());
                CHECK(motor.output == RecordingMotor::Output::Disabled);
                pivot.SetVoltage(upper ? -2_V : 2_V);
                pivot.Periodic(dt);
                CHECK(motor.requested == (upper ? -2.0 : 2.0));
            }
        }
    }
}

TEST_CASE("Pivot cross-check handles wrap, skew and interior disagreement", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    AbsoluteEncoderIOSim encoder;
    encoder.SetConnected(true);
    encoder.SetPosition(0.99_tr);
    motor.inputs.position = -0.01_tr;
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt, &encoder};
    pivot.Periodic(dt);
    pivot.SetVoltage(2_V);
    motor.inputs.velocity = 1_tps;
    motor.inputs.position = 0.01_tr;
    pivot.Periodic(dt);  // Absolute sample lags by one tick.
    REQUIRE(pivot.IsCalibrated());
    encoder.SetPosition(0.01_tr);
    motor.inputs.velocity = 0_tps;
    pivot.Periodic(dt);
    CHECK(motor.requested == 2.0);
    motor.inputs.position = 0_tr;
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    CHECK(motor.output == RecordingMotor::Output::Disabled);
}

TEST_CASE("Pivot requires unique calibration and a fresh command", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    AbsoluteEncoderIOSim encoder;
    auto config = PivotOptions();
    config.absoluteZeroOffset = 0.125_tr;
    motor.inputs.position = 8_tr;
    ProfiledPivotMechanism pivot{motor, config, logs.writer, logs.nt, &encoder};
    auto measured = logs.nt.GetStructTopic<AbsoluteEncoderInputs>("/Pivot/AbsoluteEncoderInputs").Subscribe({});
    auto calibrated = logs.nt.GetStructTopic<bool>("/Pivot/Calibrated").Subscribe(false);
    pivot.SetVoltage(3_V);
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    encoder.SetConnected(true);
    motor.inputs.position = turn_t{std::numeric_limits<double>::quiet_NaN()};
    encoder.SetPosition(0.9375_tr);
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    motor.inputs.position = 8_tr;
    encoder.SetPosition(0.6875_tr);  // Residue 0.5625 has no legal representative.
    pivot.Periodic(dt);
    CHECK_FALSE(pivot.IsCalibrated());
    encoder.SetPosition(0.9375_tr);  // 0.8125 wraps to -0.1875.
    pivot.SetGoal(0.5_tr);
    pivot.Periodic(dt);
    CHECK(pivot.IsCalibrated());
    CHECK(calibrated.Get());
    CHECK(measured.Get().absolutePosition == 0.9375_tr);
    CHECK(pivot.GetState().measuredPosition == -0.1875_tr);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    pivot.SetGoal(0.25_tr);
    pivot.Periodic(dt);
    CHECK(motor.requested == 8.0);
    encoder.SetConnected(false);
    for (int i = 0; i < 100; ++i) pivot.Periodic(dt);
    CHECK(motor.requested == 8.4375);
    CHECK_FALSE(measured.Get().connected);
    CHECK(pivot.GetState().measuredPosition == -0.1875_tr);
    config.telemetryRoot = "/Ambiguous";
    config.maxPosition = 2_tr;
    encoder.SetConnected(true);
    ProfiledPivotMechanism ambiguous{motor, config, logs.writer, logs.nt, &encoder};
    ambiguous.SetVoltage(2_V);
    ambiguous.Periodic(dt);
    CHECK_FALSE(ambiguous.IsCalibrated());
    CHECK(motor.output == RecordingMotor::Output::Disabled);
}

TEST_CASE("Linear sim profiles in meters and draws one registered load", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    BatterySimManager battery;
    auto run = [&](std::optional<LinearProfileConstraints> limits) {
        MotorIOSim motor{wpi::math::DCMotor::NeoVortex(), 0.01_kg_sq_m, {.gearRatio = 10.0}, battery};
        ProfiledLinearMechanism linear{motor, LinearOptions(), logs.writer, logs.nt};
        linear.SetGoal(0.4_m, limits);
        int profileTicks = 0;
        double peak = 0.0;
        for (int i = 1; i <= 450; ++i) {
            linear.Periodic(dt);
            const auto state = linear.GetState();
            peak = std::max(peak, std::abs(state.setpointVelocity.value()));
            if (!profileTicks && state.setpointPosition == 0.4_m && state.setpointVelocity == 0_mps) profileTicks = i;
            motor.Step(dt);
            MotorInputs feedback;
            motor.UpdateInputs(feedback);
            battery.Update();
            CHECK(Rio::GetVInVoltage().value() == Catch::Approx(12.0 - 0.02 * feedback.currentDraw.value()));
        }
        REQUIRE(profileTicks > 0);
        CHECK(peak <= limits.value_or(LinearOptions().constraints).maxVelocity.value() + 1e-9);
        CHECK(linear.AtGoal(0.015_m));
        CHECK(linear.GetState().measuredPosition.value() == Catch::Approx(0.4).margin(0.015));
        CHECK(linear.GetInputs().position.value() == Catch::Approx(4.0).margin(0.15));
        linear.SetVoltage(8_V);
        linear.Periodic(dt);
        motor.Step(dt);
        MotorInputs loaded;
        motor.UpdateInputs(loaded);
        battery.Update();
        CHECK(Rio::GetVInVoltage() < 11.99_V);
        CHECK(Rio::GetVInVoltage().value() == Catch::Approx(12.0 - 0.02 * loaded.currentDraw.value()));
        linear.Stop();
        battery.Update();
        CHECK(Rio::GetVInVoltage() == 12_V);
        return profileTicks;
    };
    const auto fast = run(std::nullopt);
    CHECK(run(LinearProfileConstraints{0.15_mps, 0.5_mps_sq}) > fast + 30);
}

TEST_CASE("Linear limits, validation and visualization use measured coordinates", "[chargerlib][mechanisms]") {
    SimEnvironment sim;
    Logs logs;
    RecordingMotor motor;
    wpi::Mechanism2d canvas{2, 2};
    auto* root = canvas.GetRoot("root", 0.5, 0.5);
    auto* arm = root->Append<wpi::MechanismLigament2d>("arm", 0.5, 0_deg);
    auto* lift = root->Append<wpi::MechanismLigament2d>("lift", 0.1, 90_deg);
    ProfiledPivotMechanism pivot{motor, PivotOptions(), logs.writer, logs.nt, nullptr, arm};
    ProfiledLinearMechanism linear{motor, LinearOptions(), logs.writer, logs.nt, lift};
    motor.inputs.position = 0.25_tr;
    pivot.Periodic(dt);
    CHECK(arm->GetAngle() == Catch::Approx(90));
    motor.inputs.position = -0.125_tr;
    pivot.Periodic(dt);
    CHECK(arm->GetAngle() == Catch::Approx(-45));
    motor.inputs.position = 5_tr;
    motor.inputs.velocity = 2_tps;
    linear.SetGoal(2_m);
    linear.Periodic(dt);
    CHECK(linear.GetState().goalPosition == 1_m);
    CHECK(linear.GetState().setpointVelocity == 0.2_mps);
    CHECK(motor.requested == 5.0);
    CHECK(lift->GetLength() == Catch::Approx(0.5));
    CHECK(arm->GetAngle() == Catch::Approx(-45));
    CHECK(canvas.GetTelemetryType() == "Mechanism2d");
    using Registry = wpi::telemetry::TelemetryRegistry;
    Registry::RegisterBackend("/MechanismsTestCanvas",
        std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(logs.nt, "/Telemetry"));
    wpi::telemetry::Log("MechanismsTestCanvas", canvas);
    CHECK(logs.nt.GetStringTopic("/Telemetry/MechanismsTestCanvas/.type").Subscribe("").Get() == "Mechanism2d");
    CHECK(logs.nt.GetDoubleTopic("/Telemetry/MechanismsTestCanvas/root/lift/length").Subscribe(0).Get() == 0.5);
    Registry::RegisterBackend("/MechanismsTestCanvas", nullptr);
    linear.SetVoltage(3_V);
    linear.Periodic(dt);
    CHECK(motor.requested == 3.0);
    motor.inputs.position = 10_tr;
    linear.Periodic(dt);
    CHECK(motor.requested == 0.0);
    linear.SetVoltage(-3_V);
    linear.Periodic(dt);
    CHECK(motor.requested == -3.0);
    motor.inputs.position = 0_tr;
    linear.Periodic(dt);
    CHECK(motor.requested == 0.0);
    linear.SetGoal(-1_m);
    linear.Periodic(dt);
    CHECK(linear.GetState().goalPosition == 0_m);
    CHECK_THROWS_AS(linear.Periodic(0_s), std::invalid_argument);
    CHECK(motor.output == RecordingMotor::Output::Disabled);
    CHECK_THROWS_AS(linear.SetVoltage(volt_t{std::numeric_limits<double>::infinity()}), std::invalid_argument);
    CHECK_THROWS_AS(linear.SetGoal(0.5_m, LinearProfileConstraints{}), std::invalid_argument);
    auto config = LinearOptions();
    config.metersPerTurn = 0_m;
    CHECK_THROWS_AS(config.Validate(), std::invalid_argument);
    config = LinearOptions();
    config.maxPosition = config.minPosition;
    CHECK_THROWS_AS(config.Validate(), std::invalid_argument);
    CHECK_THROWS_AS((RollerConfig{"/bad/", 1_tps}.Validate()), std::invalid_argument);
    CHECK_THROWS_AS((RollerConfig{"/ok", -1_tps}.Validate()), std::invalid_argument);
}