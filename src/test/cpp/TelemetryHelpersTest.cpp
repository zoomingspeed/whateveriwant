#include <limits>
#include <thread>
#include <map>
#include <memory>
#include <string>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/GyroIOSim.hpp"
#include "chargerlib/core/TelemetryManager.hpp"
#include "chargerlib/core/TunableNumber.hpp"
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/system/RobotController.hpp"
#include "wpi/nt/IntegerTopic.hpp"
#include "wpi/simulation/SimHooks.hpp"
#include "wpi/tunables/MockTunableBackend.hpp"
#include "wpi/tunables/TunableRegistry.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/util/raw_ostream.hpp"

TEST_CASE("Loop timing, system values, client census and timestamped console survive logging") {
    using namespace wpi::units::literals;
    struct Fixture {
        wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::Create();
        Fixture() { wpi::sim::PauseTiming(); }
        ~Fixture() { wpi::sim::ResumeTiming(); wpi::nt::NetworkTableInstance::Destroy(nt); }
    } fixture;
    auto nt = fixture.nt;
    auto loops = nt.GetIntegerTopic("/ChargerLib/System/LoopOverruns").Subscribe(-1);
    auto clients = nt.GetIntegerTopic("/ChargerLib/System/NTClientCount").Subscribe(-1);
    auto names = nt.GetStringTopic("/ChargerLib/System/NTClients").Subscribe("missing");
    auto disk = nt.GetDoubleTopic("/ChargerLib/System/DiskFreePercent").Subscribe(-2);
    std::string bytes;
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        chargerlib::TelemetryManager manager;
        CHECK_THROWS(manager.SetLoopThreshold(0_s));
        manager.Start(std::nullopt, writer, nt);
        manager.Update();
        CHECK(loops.Get() == 0);
        CHECK(clients.Get() == 0);
        CHECK(names.Get().empty());
        CHECK(disk.Get() >= 0);
        CHECK(disk.Get() <= 100);
        CHECK(nt.GetTopic("/ChargerLib/System/CAN/BusOff").Exists());
        wpi::sim::StepTiming(30_ms);
        manager.Update();
        CHECK(manager.LoopAlertActive());
        CHECK(loops.Get() == 1);
        manager.LogConsole("arm stopped");
        manager.SetLoopThreshold(40_ms);
        wpi::sim::StepTiming(30_ms);
        manager.Update();
        CHECK_FALSE(manager.LoopAlertActive());
        CHECK(loops.Get() == 1);
        struct Client {
            wpi::nt::NetworkTableInstance instance = wpi::nt::NetworkTableInstance::Create();
            ~Client() { instance.StopClient(); wpi::nt::NetworkTableInstance::Destroy(instance); }
        } client;
#ifdef _DEBUG
        constexpr unsigned port = 47173;
#else
        constexpr unsigned port = 47174;
#endif
        nt.StartServer("", "127.0.0.1", "", port);
        client.instance.SetServer("127.0.0.1", port);
        client.instance.StartClient("ReplayTest");
        for (int i = 0; i < 200 && nt.GetConnections().empty(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds{10});
        wpi::sim::StepTiming(1_s);
        manager.Update();
        CHECK(clients.Get() == 1);
        CHECK(names.Get().find("ReplayTest") != std::string::npos);
        CHECK(names.Get().find("127.0.0.1") != std::string::npos);
        manager.Close();
        writer.Flush();
    }
    const std::span raw{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    std::map<int, std::string> paths;
    int entries = 0;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) paths[start.entry] = start.name;
        const auto& path = paths[record.GetEntry()];
        if (path == "messages" || path == "/ChargerLib/Console") {
            std::string_view text;
            REQUIRE(record.GetString(&text));
            CHECK(text == "arm stopped");
            CHECK(record.GetTimestamp() > 0);
            ++entries;
        }
    }
    CHECK(entries == 2);
}

TEST_CASE("Build metadata identifies the binary, including archive fallback", "[telemetry]") {
    const auto info = chargerlib::BuildInfo::Current();
    CHECK_FALSE(info.commit.empty());
    CHECK_FALSE(info.ref.empty());
    CHECK_FALSE(info.dirty.empty());
    CHECK_FALSE(info.target.empty());
    CHECK(info.timestamp.size() == 20);
#if defined(CHARGERLIB_BUILD_CONFIG)
    CHECK(info.configuration == CHARGERLIB_BUILD_CONFIG);
#elif defined(_DEBUG)
    CHECK(info.configuration == "Debug");
#elif defined(_MSC_VER) || defined(NDEBUG)
    CHECK(info.configuration == "Release");
#else
    CHECK_FALSE(info.configuration.empty());
#endif
}

TEST_CASE("Metadata is once per manager and sampled values reach both sinks", "[telemetry]") {
    using namespace wpi::nt;
    struct Tables {
        NetworkTableInstance nt = NetworkTableInstance::Create();
        ~Tables() { NetworkTableInstance::Destroy(nt); }
    } tables;
    auto nt = tables.nt;
    constexpr auto battery = "/ChargerLib/Power/BatteryVolts";
    constexpr auto ref = "/ChargerLib/Build/Ref";
    auto voltage = nt.GetDoubleTopic(battery).Subscribe(-1);
    auto branch = nt.GetStringTopic(ref).Subscribe("");
    std::string bytes;
    const auto expected = wpi::RobotController::GetBatteryVoltage().value();
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        chargerlib::TelemetryManager manager;
        manager.Update();
        CHECK_FALSE(nt.GetTopic(battery).Exists());
        manager.Start(std::nullopt, writer, nt, {"abcdef", "test/ref", "clean", "now", "Debug", "Windows"});
        manager.Start(std::nullopt, writer, nt, {"other", "ignored", "dirty", "then", "Release", "Linux"});
        manager.Update();
        manager.Update();
        CHECK(branch.Get() == "test/ref");
        CHECK(voltage.Get() == expected);
        CHECK(nt.GetTopic("/ChargerLib/Match/TimeSeconds").Exists());
        CHECK(nt.GetTopic("/ChargerLib/Robot/Disabled").Exists());
        CHECK_FALSE(nt.GetTopic("/ChargerLib/Power/ChannelAmps").Exists());
        writer.Flush();
    }
    CHECK_FALSE(nt.GetTopic(battery).Exists());
    CHECK_FALSE(nt.GetTopic(ref).Exists());
    const std::span raw{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    REQUIRE(reader.IsValid());
    std::map<int, std::string> paths;
    std::map<std::string, int> samples;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) {
            paths[start.entry] = start.name;
        } else if (paths.contains(record.GetEntry())) {
            const auto& path = paths.at(record.GetEntry());
            ++samples[path];
            if (path == ref) {
                std::string_view value;
                REQUIRE(record.GetString(&value));
                CHECK(value == "test/ref");
            } else if (path == battery) {
                double value = 0;
                REQUIRE(record.GetDouble(&value));
                CHECK(value == expected);
            }
        }
    }
    for (const auto* key : {"Commit", "Ref", "Dirty", "Timestamp", "Configuration", "Target"})
        CHECK(samples[std::string{"/ChargerLib/Build/"} + key] == 1);
    CHECK(samples[battery] == 2);
    CHECK(samples["/ChargerLib/Robot/Disabled"] == 2);
    CHECK(samples["/ChargerLib/Match/TimeSeconds"] == 2);
}

TEST_CASE("Telemetry registrations balance across restarts and shared writers", "[telemetry]") {
    auto nt = wpi::nt::NetworkTableInstance::GetDefault();
    constexpr auto battery = "/ChargerLib/Power/BatteryVolts";
    std::string bytes;
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        for (int i = 0; i < 10; ++i) {
            chargerlib::TelemetryManager manager;
            manager.Start(std::nullopt, writer, nt);
            manager.Start(std::nullopt, writer, nt);
            manager.Update();
        }
        chargerlib::TelemetryManager first, second;
        first.Start(std::nullopt, writer, nt);
        second.Start(std::nullopt, writer, nt);
        first.Close();
        first.Close();
        first.Update();
        CHECK(nt.GetTopic(battery).Exists());
        second.Update();
        second.Close();
        CHECK_FALSE(nt.GetTopic(battery).Exists());
        first.Start(wpi::CANPort::CAN_S0, writer, nt);
        first.Update();
        first.Close();
        CHECK_FALSE(nt.GetTopic("/ChargerLib/Power/ChannelAmps").Exists());
        writer.Flush();
    }
    const std::span raw{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    REQUIRE(reader.IsValid());
    std::map<int, std::string> active;
    std::map<std::string, int> finishes, samples;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        int id;
        if (record.GetStartData(&start)) {
            REQUIRE(active.emplace(start.entry, start.name).second);
        } else if (record.GetFinishEntry(&id)) {
            REQUIRE(active.contains(id));
            ++finishes[active.at(id)];
            active.erase(id);
        } else if (record.GetEntry() != 0) {
            REQUIRE(active.contains(record.GetEntry()));
            ++samples[active.at(record.GetEntry())];
        }
    }
    CHECK(active.empty());
    for (const auto* key : {battery, "/ChargerLib/Match/TimeSeconds", "/ChargerLib/Robot/Disabled"}) {
        CHECK(finishes[key] == 12);
        CHECK(samples[key] == 12);
    }
    CHECK(finishes["/ChargerLib/Power/ChannelAmps"] == 1);
    for (const auto* key : {"Commit", "Ref", "Dirty", "Timestamp", "Configuration", "Target"}) {
        const auto path = std::string{"/ChargerLib/Build/"} + key;
        CHECK(finishes[path] == 13);
        CHECK(samples[path] == 13);
    }
}

TEST_CASE("Optional channel telemetry publishes matching current arrays", "[telemetry]") {
    auto nt = wpi::nt::NetworkTableInstance::GetDefault();
    constexpr auto path = "/ChargerLib/Power/ChannelAmps";
    auto sub = nt.GetDoubleArrayTopic(path).Subscribe({});
    std::string bytes;
    std::vector<double> currents;
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        chargerlib::TelemetryManager manager;
        manager.Start(wpi::CANPort::CAN_S0, writer, nt);
        manager.Update();
        currents = sub.Get();
        REQUIRE_FALSE(currents.empty());
        writer.Flush();
    }
    const std::span raw{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(raw)};
    int id = -1;
    int samples = 0;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start) && start.name == path) id = start.entry;
        if (record.GetEntry() != id) continue;
        REQUIRE(record.GetRaw().size() == currents.size() * 8);
        for (std::size_t i = 0; i < currents.size(); ++i)
            CHECK(wpi::util::UnpackStruct<double>(record.GetRaw().subspan(i * 8, 8)) == currents[i]);
        ++samples;
    }
    CHECK(samples == 1);
}

TEST_CASE("Tuning is opt-in, live and finite", "[telemetry]") {
    using namespace wpi::tunables;
    using chargerlib::TunableNumber;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS((TunableNumber{"bad", nan}), std::invalid_argument);
    CHECK_THROWS_AS((TunableNumber{"", 0}), std::invalid_argument);
    auto backend = std::make_shared<MockTunableBackend>();
    const auto prefix = GetTable().GetPath() + "TestGains/";
    TunableRegistry::RegisterBackend(prefix, backend);
    TunableNumber fixed{"TestGains/Fixed", 0.25};
    CHECK_FALSE(fixed.IsEnabled());
    CHECK_FALSE(fixed.HasChanged());
    CHECK(fixed.Get() == 0.25);
    TunableNumber live{"TestGains/P", 0.5, true};
    REQUIRE(live.IsEnabled());
    CHECK(live.HasChanged());
    CHECK_FALSE(live.HasChanged());
    TunableRegistry::Update();
    CHECK(live.Get() == 0.5);
    backend->SetDouble(prefix + "P", 0.75);
    TunableRegistry::Update();
    CHECK(live.Get() == 0.75);
    CHECK(live.HasChanged());
    CHECK_FALSE(live.HasChanged());
    backend->SetDouble(prefix + "P", nan);
    TunableRegistry::Update();
    CHECK(live.Get() == 0.5);
}

TEST_CASE("Persistent disconnect warnings follow gyro loss and recovery", "[telemetry]") {
    using namespace chargerlib;
    ConnectionAlertMonitor monitor;
    CHECK_THROWS_AS(monitor.Update("", false), std::invalid_argument);
    monitor.Update(std::string{"Test motor"}, false);
    CHECK_FALSE(monitor.IsActive("Unknown"));
    GyroIOSim gyro;
    GyroInputs sample;
    for (bool connected : {true, false, false, true}) {
        gyro.SetConnected(connected);
        gyro.UpdateInputs(sample);
        monitor.Update("Test gyro", sample.connected);
        CHECK(monitor.IsActive("Test gyro") == !connected);
        CHECK(monitor.IsActive("Test motor"));
    }
    monitor.Update("Test motor", true);
    CHECK_FALSE(monitor.IsActive("Test motor"));
}