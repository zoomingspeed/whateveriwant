#include <algorithm>
#include <array>
#include <bit>
#include <set>
#include <string>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/AbsoluteEncoderIO.hpp"
#include "chargerlib/core/DigitalSensorIO.hpp"
#include "chargerlib/core/DistanceSensorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/core/VisionIO.hpp"
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/util/raw_ostream.hpp"

using namespace chargerlib;
using namespace wpi::units::literals;
using wpi::util::Struct;

namespace {
struct LocalTables {
    wpi::nt::NetworkTableInstance instance = wpi::nt::NetworkTableInstance::Create();
    ~LocalTables() { wpi::nt::NetworkTableInstance::Destroy(instance); }
};

void WriteLE(std::span<uint8_t> bytes, size_t offset, std::uint64_t word, size_t size) {
    for (size_t i = 0; i < size; ++i) bytes[offset + i] = static_cast<uint8_t>(word >> (i * 8));
}

void WriteDouble(std::span<uint8_t> bytes, size_t offset, double value) {
    WriteLE(bytes, offset, std::bit_cast<std::uint64_t>(value), 8);
}

template <typename T, size_t N>
void CheckStruct(const T& value, std::string_view name, std::string_view schema,
                 const std::array<uint8_t, N>& expected) {
    static_assert(Struct<T>::GetSize() == N);
    CHECK(Struct<T>::GetTypeName() == name);
    CHECK(Struct<T>::GetSchema() == schema);
    std::array<uint8_t, N + 2> storage;
    storage.fill(0xa5);
    const auto target = std::span{storage}.template subspan<1, N>();
    Struct<T>::Pack(target, value);
    CHECK(std::ranges::equal(target, expected));
    CHECK(storage.front() == 0xa5);
    CHECK(storage.back() == 0xa5);
    Struct<T>::Pack(target, Struct<T>::Unpack(expected));
    CHECK(std::ranges::equal(target, expected));
}

const VisionInputs kVision{
    true, -2_deg, 3_deg, 0.5,
    {wpi::math::Pose2d{2_m, 3_m, wpi::math::Rotation2d{0.5_rad}}, 10_s, -2, 1.5_m, 0.25, 0.125},
    {wpi::math::Pose2d{6_m, 7_m, wpi::math::Rotation2d{-1_rad}}, 11_s, 3, 4_m, 0.75}, true
};

template <typename T>
void CheckLogger(const T& value, const std::set<std::string>& nested = {}) {
    constexpr auto path = "/Test/Sensor";
    LocalTables tables;
    auto subscriber = tables.instance.GetStructTopic<T>(path).Subscribe({});
    std::array<uint8_t, Struct<T>::GetSize()> expected{}, actual{};
    Struct<T>::Pack(expected, value);
    std::string bytes;
    const std::string type = "struct:" + std::string{Struct<T>::GetTypeName()};
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        chargerlib::StructLogger<T> logger{path, writer, tables.instance};
        logger.Log(value);
        Struct<T>::Pack(actual, subscriber.Get());
        CHECK(actual == expected);
        CHECK(tables.instance.GetTopic("/.schema/" + type).Exists());
        for (const auto& name : nested) CHECK(tables.instance.GetTopic("/.schema/" + name).Exists());
        writer.Flush();
    }
    const std::span rawBytes{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(rawBytes)};
    REQUIRE(reader.IsValid());
    int entry = -1;
    int samples = 0;
    std::set<std::string> schemas;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) {
            if (start.name == path) {
                entry = start.entry;
                CHECK(start.type == type);
            } else if (start.name.starts_with("/.schema/")) {
                schemas.emplace(start.name.substr(9));
            }
        } else if (record.GetEntry() == entry) {
            CHECK(std::ranges::equal(record.GetRaw(), expected));
            ++samples;
        }
    }
    CHECK(samples == 1);
    CHECK(schemas.contains(type));
    for (const auto& name : nested) CHECK(schemas.contains(name));
}
}  // namespace

TEST_CASE("Sensor structs have stable unpadded little-endian layouts", "[chargerlib][struct]") {
    CheckStruct(DigitalSensorInputs{true, false}, "ChargerLibDigitalSensorInputs",
                "bool triggered;bool connected", std::array<uint8_t, 2>{1, 0});
    std::array<uint8_t, 18> distance{};
    WriteDouble(distance, 0, 1.25);
    distance[8] = 1;
    WriteDouble(distance, 9, 99.5);
    CheckStruct(DistanceSensorInputs{1.25_m, true, 99.5, false}, "ChargerLibDistanceSensorInputs",
                "double distanceMeters;bool isDetected;double signalStrength;bool connected", distance);
    std::array<uint8_t, 17> encoder{};
    WriteDouble(encoder, 0, 0.75);
    WriteDouble(encoder, 8, -3.5);
    encoder[16] = 1;
    CheckStruct(AbsoluteEncoderInputs{0.75_tr, -3.5_tps, true}, "ChargerLibAbsoluteEncoderInputs",
                "double absolutePositionTurns;double velocityTurnsPerSecond;bool connected", encoder);

    std::array<uint8_t, 60> mt1{};
    WriteDouble(mt1, 0, 2);
    WriteDouble(mt1, 8, 3);
    WriteDouble(mt1, 16, 0.5);
    WriteDouble(mt1, 24, 10);
    WriteLE(mt1, 32, 0xfffffffe, 4);
    WriteDouble(mt1, 36, 1.5);
    WriteDouble(mt1, 44, 0.25);
    WriteDouble(mt1, 52, 0.125);
    CheckStruct(kVision.megaTag1, "ChargerLibMegaTag1Estimate",
                "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea;double maxTagAmbiguity", mt1);
    std::array<uint8_t, 52> mt2{};
    WriteDouble(mt2, 0, 6);
    WriteDouble(mt2, 8, 7);
    WriteDouble(mt2, 16, -1);
    WriteDouble(mt2, 24, 11);
    WriteLE(mt2, 32, 3, 4);
    WriteDouble(mt2, 36, 4);
    WriteDouble(mt2, 44, 0.75);
    CheckStruct(kVision.megaTag2, "ChargerLibMegaTag2Estimate",
                "Pose2d pose;double timestampSeconds;int32 tagCount;double avgTagDistanceMeters;double avgTagArea", mt2);
    std::array<uint8_t, 138> vision{};
    vision[0] = 1;
    WriteDouble(vision, 1, -2);
    WriteDouble(vision, 9, 3);
    WriteDouble(vision, 17, 0.5);
    std::ranges::copy(mt1, vision.begin() + 25);
    std::ranges::copy(mt2, vision.begin() + 85);
    vision[137] = 1;
    CheckStruct(kVision, "ChargerLibVisionInputs", "bool hasTarget;double txDegrees;double tyDegrees;double ta;"
                "ChargerLibMegaTag1Estimate megaTag1;ChargerLibMegaTag2Estimate megaTag2;bool connected", vision);
    CHECK(VisionInputs{}.megaTag1.maxTagAmbiguity == -1.0);
    CHECK_FALSE(VisionInputs{}.connected);
}

TEST_CASE("Sensor StructLogger round trips through NT and WPILOG", "[chargerlib][struct]") {
    CheckLogger(DigitalSensorInputs{true, true});
    CheckLogger(DistanceSensorInputs{1.5_m, true, 99, true});
    CheckLogger(AbsoluteEncoderInputs{0.75_tr, -3.5_tps, true});
    CheckLogger(kVision, {"struct:ChargerLibMegaTag1Estimate", "struct:ChargerLibMegaTag2Estimate",
                          "struct:Pose2d", "struct:Translation2d", "struct:Rotation2d"});
}