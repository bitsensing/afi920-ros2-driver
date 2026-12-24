// Copyright (c) 2025-2026 bitsensing Inc. All rights reserved.
// PMOI parser: field offsets, list limits and malformed payloads.
#include <gtest/gtest.h>
#include "afi920_driver/parsers/pmoi_parser.hpp"
#include "afi920_driver/interface/AFI920/bts_iso23150_pmoi.h"
#include <cstring>
#include <vector>

using afi920_driver::PmoiFrame;
using afi920_driver::PmoiParser;

namespace {

constexpr size_t kHdr = BTS_PMOI_HEADER_SIZE;  // 30
constexpr size_t kObj = BTS_PMOI_OBJECT_SIZE;  // 116

void put_f32(std::vector<uint8_t>& buf, size_t offset, float value)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    for (size_t i = 0; i < 4; ++i) {
        buf[offset + i] = static_cast<uint8_t>(bits >> (8 * i));
    }
}

void put_u16(std::vector<uint8_t>& buf, size_t offset, uint16_t value)
{
    buf[offset] = static_cast<uint8_t>(value);
    buf[offset + 1] = static_cast<uint8_t>(value >> 8);
}

// Well-formed PMOI payload (after the E2E header) with num_pmo zero objects.
std::vector<uint8_t> make_pmoi_payload(uint16_t num_pmo)
{
    std::vector<uint8_t> buf(kHdr + kObj * num_pmo, 0);
    buf[3] = BTS_IID_POTENTIALLY_MOVING_OBJECTS;
    buf[4] = 1;  // NumberOfValidServingSensors
    buf[5] = 1;  // SensorID
    put_u16(buf, 25, 30);  // RecognisedPMOCapability
    put_u16(buf, 28, num_pmo);
    return buf;
}

}  // namespace

TEST(PmoiParserTest, HeaderFields)
{
    auto buf = make_pmoi_payload(0);
    buf[0] = 1;  // InterfaceVersionID
    buf[1] = 3;
    buf[2] = 0;
    const uint64_t ts = 0x0123456789ABCDEFull;
    for (size_t i = 0; i < 8; ++i) buf[6 + i] = static_cast<uint8_t>(ts >> (8 * i));
    buf[14] = 0x78; buf[15] = 0x56; buf[16] = 0x34; buf[17] = 0x12;  // MessageCounter
    buf[18] = 0x00; buf[19] = 0xE1; buf[20] = 0xF5; buf[21] = 0x05;  // 100,000,000 ns
    buf[22] = 1;   // InterfaceCycleTimeVariation
    buf[23] = BTS_DQ_INVALID;
    buf[24] = BTS_PMOI_MT_RELATIVE;
    buf[27] = 0;   // RecognisedPMOStatus

    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    const auto& msg = frame.message;
    EXPECT_EQ(msg.interface_version.major, 1);
    EXPECT_EQ(msg.interface_version.minor, 3);
    EXPECT_EQ(msg.interface_id, BTS_IID_POTENTIALLY_MOVING_OBJECTS);
    EXPECT_EQ(msg.num_serving_sensors, 1);
    EXPECT_EQ(msg.sensor_id, 1);
    EXPECT_EQ(msg.timestamp, ts);
    EXPECT_EQ(msg.message_counter, 0x12345678u);
    EXPECT_EQ(msg.interface_cycle_time, 100000000u);
    EXPECT_EQ(msg.interface_cycle_time_variation, 1);
    EXPECT_EQ(msg.data_qualifier, BTS_DQ_INVALID);
    EXPECT_EQ(msg.motion_type, BTS_PMOI_MT_RELATIVE);
    EXPECT_EQ(msg.recognised_pmo_capability, 30);
    EXPECT_EQ(msg.recognised_pmo_status, 0);
    EXPECT_EQ(msg.num_pmo, 0);
    EXPECT_TRUE(frame.objects_storage.empty());
}

TEST(PmoiParserTest, ObjectFieldOffsets)
{
    auto buf = make_pmoi_payload(2);
    const size_t base = kHdr + kObj;  // second object
    put_f32(buf, base + 0, 100.0f);   // existence probability
    buf[base + 4] = 17;               // object_id
    buf[base + 5] = 3;                // object_grouping_id
    put_f32(buf, base + 6, 4.2f);     // age
    buf[base + 10] = BTS_PMOI_MS_PREDICTED;
    buf[base + 11] = 2;               // num_classifications
    buf[base + 12] = BTS_PMOI_CT_PEDESTRIAN;
    buf[base + 13] = 88;
    buf[base + 14] = BTS_PMOI_CT_CAR;
    buf[base + 15] = 10;
    buf[base + 22] = 7;               // reference_point
    put_f32(buf, base + 23, 12.5f);   // position x
    put_f32(buf, base + 27, -3.25f);  // position y
    put_f32(buf, base + 31, 0.75f);   // position z
    put_f32(buf, base + 35, 0.1f);
    put_f32(buf, base + 39, 0.2f);
    put_f32(buf, base + 43, 0.3f);
    put_f32(buf, base + 47, 1.5f);    // orientation yaw
    put_f32(buf, base + 51, 4.5f);    // length
    put_f32(buf, base + 55, 1.8f);    // width
    put_f32(buf, base + 59, 1.6f);    // height
    put_f32(buf, base + 63, -8.0f);   // velocity x
    put_f32(buf, base + 67, 0.5f);    // velocity y
    put_f32(buf, base + 71, 0.25f);   // velocity z
    put_f32(buf, base + 75, 0.01f);
    put_f32(buf, base + 79, 0.02f);
    put_f32(buf, base + 83, 0.03f);
    put_f32(buf, base + 87, 1.0f);    // acceleration x
    put_f32(buf, base + 91, 2.0f);
    put_f32(buf, base + 95, 3.0f);
    put_f32(buf, base + 99, 0.4f);
    put_f32(buf, base + 103, 0.5f);
    put_f32(buf, base + 107, 0.6f);
    buf[base + 111] = BTS_PMOI_MOV_STOPPED_MOVING;
    put_f32(buf, base + 112, 21.5f);  // entity radar cross section

    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    ASSERT_EQ(frame.message.num_pmo, 2);
    ASSERT_EQ(frame.objects_storage.size(), 2u);
    EXPECT_EQ(frame.message.objects, frame.objects_storage.data());

    const auto& first = frame.objects_storage[0];
    EXPECT_FLOAT_EQ(first.existence_probability, 0.0f);
    EXPECT_EQ(first.object_id, 0);

    const auto& obj = frame.objects_storage[1];
    EXPECT_FLOAT_EQ(obj.existence_probability, 100.0f);
    EXPECT_EQ(obj.object_id, 17);
    EXPECT_EQ(obj.object_grouping_id, 3);
    EXPECT_FLOAT_EQ(obj.age, 4.2f);
    EXPECT_EQ(obj.measurement_status, BTS_PMOI_MS_PREDICTED);
    EXPECT_EQ(obj.num_classifications, 2);
    EXPECT_EQ(obj.classifications[0].type, BTS_PMOI_CT_PEDESTRIAN);
    EXPECT_EQ(obj.classifications[0].confidence, 88);
    EXPECT_EQ(obj.classifications[1].type, BTS_PMOI_CT_CAR);
    EXPECT_EQ(obj.classifications[1].confidence, 10);
    EXPECT_EQ(obj.reference_point, 7);
    EXPECT_FLOAT_EQ(obj.position_x, 12.5f);
    EXPECT_FLOAT_EQ(obj.position_y, -3.25f);
    EXPECT_FLOAT_EQ(obj.position_z, 0.75f);
    EXPECT_FLOAT_EQ(obj.position_error_x, 0.1f);
    EXPECT_FLOAT_EQ(obj.position_error_y, 0.2f);
    EXPECT_FLOAT_EQ(obj.position_error_z, 0.3f);
    EXPECT_FLOAT_EQ(obj.orientation_yaw, 1.5f);
    EXPECT_FLOAT_EQ(obj.bounding_box_length, 4.5f);
    EXPECT_FLOAT_EQ(obj.bounding_box_width, 1.8f);
    EXPECT_FLOAT_EQ(obj.bounding_box_height, 1.6f);
    EXPECT_FLOAT_EQ(obj.velocity_x, -8.0f);
    EXPECT_FLOAT_EQ(obj.velocity_y, 0.5f);
    EXPECT_FLOAT_EQ(obj.velocity_z, 0.25f);
    EXPECT_FLOAT_EQ(obj.velocity_error_x, 0.01f);
    EXPECT_FLOAT_EQ(obj.velocity_error_y, 0.02f);
    EXPECT_FLOAT_EQ(obj.velocity_error_z, 0.03f);
    EXPECT_FLOAT_EQ(obj.acceleration_x, 1.0f);
    EXPECT_FLOAT_EQ(obj.acceleration_y, 2.0f);
    EXPECT_FLOAT_EQ(obj.acceleration_z, 3.0f);
    EXPECT_FLOAT_EQ(obj.acceleration_error_x, 0.4f);
    EXPECT_FLOAT_EQ(obj.acceleration_error_y, 0.5f);
    EXPECT_FLOAT_EQ(obj.acceleration_error_z, 0.6f);
    EXPECT_EQ(obj.movement_status, BTS_PMOI_MOV_STOPPED_MOVING);
    EXPECT_FLOAT_EQ(obj.entity_radar_cross_section, 21.5f);
}

TEST(PmoiParserTest, SensorCapabilityOf30Objects)
{
    auto buf = make_pmoi_payload(30);
    for (uint8_t i = 0; i < 30; ++i) {
        buf[kHdr + i * kObj + 4] = i;
    }
    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    ASSERT_EQ(frame.message.num_pmo, 30);
    EXPECT_EQ(16 + 20 + buf.size(), 3546u);  // largest message the sensor sends
    for (uint8_t i = 0; i < 30; ++i) {
        EXPECT_EQ(frame.objects_storage[i].object_id, i);
    }
}

TEST(PmoiParserTest, LayoutLimitOf255Objects)
{
    auto buf = make_pmoi_payload(255);
    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    EXPECT_EQ(frame.message.num_pmo, 255);
    EXPECT_EQ(frame.objects_storage.size(), 255u);
}

TEST(PmoiParserTest, NumClassificationsLimitedToSlots)
{
    auto buf = make_pmoi_payload(1);
    buf[kHdr + 11] = 200;
    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    ASSERT_EQ(frame.objects_storage.size(), 1u);
    EXPECT_EQ(frame.objects_storage[0].num_classifications, BTS_PMOI_MAX_CLASSIFICATIONS);
}

TEST(PmoiParserTest, ShortHeaderIsRejected)
{
    std::vector<uint8_t> buf(kHdr - 1, 0);
    PmoiParser parser;
    PmoiFrame frame;
    EXPECT_LT(parser.Parse(buf.data(), buf.size(), frame), 0);
    EXPECT_LT(parser.Parse(nullptr, 100, frame), 0);
    uint8_t dummy = 0;
    EXPECT_LT(parser.Parse(&dummy, 0, frame), 0);
}

TEST(PmoiParserTest, CountAbovePayloadKeepsWholeObjectsOnly)
{
    auto buf = make_pmoi_payload(2);
    put_u16(buf, 28, 100);
    buf.resize(buf.size() + kObj / 2);  // half an object at the end
    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    EXPECT_EQ(frame.message.num_pmo, 2);
    EXPECT_EQ(frame.objects_storage.size(), 2u);
}

TEST(PmoiParserTest, CountAboveLayoutLimitIsCut)
{
    std::vector<uint8_t> buf(kHdr + kObj, 0xFF);  // NumberOfValidPMO 0xFFFF, one object present
    PmoiParser parser;
    PmoiFrame frame;
    ASSERT_EQ(parser.Parse(buf.data(), buf.size(), frame), 0);
    EXPECT_EQ(frame.message.num_pmo, 1);
    EXPECT_EQ(frame.objects_storage[0].num_classifications, BTS_PMOI_MAX_CLASSIFICATIONS);
}

TEST(PmoiParserTest, ReusedFrameIsCleared)
{
    PmoiParser parser;
    PmoiFrame frame;
    auto full = make_pmoi_payload(3);
    full[23] = BTS_DQ_INVALID;
    ASSERT_EQ(parser.Parse(full.data(), full.size(), frame), 0);
    ASSERT_EQ(frame.message.num_pmo, 3);

    auto empty = make_pmoi_payload(0);
    empty[23] = BTS_DQ_NOT_AVAILABLE;
    ASSERT_EQ(parser.Parse(empty.data(), empty.size(), frame), 0);
    EXPECT_EQ(frame.message.num_pmo, 0);
    EXPECT_TRUE(frame.objects_storage.empty());
    EXPECT_EQ(frame.message.data_qualifier, BTS_DQ_NOT_AVAILABLE);
}
