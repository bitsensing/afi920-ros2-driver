// Copyright (c) 2025-2026 bitsensing Inc. All rights reserved.
#include "afi920_driver/parsers/pmoi_parser.hpp"

#include "afi920_driver/parsers/endian_util.hpp"

#include <algorithm>
#include <cstring>

namespace afi920_driver {

int PmoiParser::Parse(const uint8_t* payload, size_t len, PmoiFrame& frame)
{
    if (!payload || len < BTS_PMOI_HEADER_SIZE) {
        return -1;
    }

    auto& msg = frame.message;
    std::memset(&msg, 0, sizeof(msg));

    // ISO23150 Header (24 bytes)
    msg.interface_version.major = payload[0];
    msg.interface_version.minor = payload[1];
    msg.interface_version.patch = payload[2];
    msg.interface_id = payload[3];
    msg.num_serving_sensors = payload[4];
    msg.sensor_id = payload[5];
    msg.timestamp = detail::unpack_le64(payload + 6);
    msg.message_counter = detail::unpack_le32(payload + 14);
    msg.interface_cycle_time = detail::unpack_le32(payload + 18);
    msg.interface_cycle_time_variation = payload[22];
    msg.data_qualifier = static_cast<bts_data_qualifier_t>(payload[23]);

    // PMOI List Header (6 bytes)
    msg.motion_type = payload[24];
    msg.recognised_pmo_capability = detail::unpack_le16(payload + 25);
    msg.recognised_pmo_status = payload[27];
    uint16_t num_pmo = detail::unpack_le16(payload + 28);

    if (num_pmo > BTS_PMOI_MAX_OBJECTS) {
        num_pmo = static_cast<uint16_t>(BTS_PMOI_MAX_OBJECTS);
    }
    const size_t available = (len - BTS_PMOI_HEADER_SIZE) / BTS_PMOI_OBJECT_SIZE;
    if (num_pmo > available) {
        num_pmo = static_cast<uint16_t>(available);
    }

    msg.num_pmo = num_pmo;
    frame.objects_storage.resize(num_pmo);
    const uint8_t* objects = payload + BTS_PMOI_HEADER_SIZE;
    for (uint16_t i = 0; i < num_pmo; i++) {
        ParseObject(objects + static_cast<size_t>(i) * BTS_PMOI_OBJECT_SIZE,
                    frame.objects_storage[i]);
    }
    msg.objects = frame.objects_storage.data();
    return 0;
}

void PmoiParser::ParseObject(const uint8_t* data, bts_pmoi_object_t& obj)
{
    bts_pmoi_object_init(&obj);

    // Status (11B)
    obj.existence_probability = detail::unpack_le_f32(data + 0);
    obj.object_id = data[4];
    obj.object_grouping_id = data[5];
    obj.age = detail::unpack_le_f32(data + 6);
    obj.measurement_status = data[10];

    // Classification (11B = count + fixed 5 slots of 2B)
    obj.num_classifications =
        std::min<uint8_t>(data[11], static_cast<uint8_t>(BTS_PMOI_MAX_CLASSIFICATIONS));
    for (size_t slot = 0; slot < BTS_PMOI_MAX_CLASSIFICATIONS; slot++) {
        obj.classifications[slot].type = data[12 + slot * 2];
        obj.classifications[slot].confidence = data[13 + slot * 2];
    }

    // Position (25B)
    obj.reference_point = data[22];
    obj.position_x = detail::unpack_le_f32(data + 23);
    obj.position_y = detail::unpack_le_f32(data + 27);
    obj.position_z = detail::unpack_le_f32(data + 31);
    obj.position_error_x = detail::unpack_le_f32(data + 35);
    obj.position_error_y = detail::unpack_le_f32(data + 39);
    obj.position_error_z = detail::unpack_le_f32(data + 43);

    // Orientation (4B)
    obj.orientation_yaw = detail::unpack_le_f32(data + 47);

    // Bounding box (12B)
    obj.bounding_box_length = detail::unpack_le_f32(data + 51);
    obj.bounding_box_width = detail::unpack_le_f32(data + 55);
    obj.bounding_box_height = detail::unpack_le_f32(data + 59);

    // Dynamics (49B)
    obj.velocity_x = detail::unpack_le_f32(data + 63);
    obj.velocity_y = detail::unpack_le_f32(data + 67);
    obj.velocity_z = detail::unpack_le_f32(data + 71);
    obj.velocity_error_x = detail::unpack_le_f32(data + 75);
    obj.velocity_error_y = detail::unpack_le_f32(data + 79);
    obj.velocity_error_z = detail::unpack_le_f32(data + 83);
    obj.acceleration_x = detail::unpack_le_f32(data + 87);
    obj.acceleration_y = detail::unpack_le_f32(data + 91);
    obj.acceleration_z = detail::unpack_le_f32(data + 95);
    obj.acceleration_error_x = detail::unpack_le_f32(data + 99);
    obj.acceleration_error_y = detail::unpack_le_f32(data + 103);
    obj.acceleration_error_z = detail::unpack_le_f32(data + 107);
    obj.movement_status = data[111];

    // Radar-Specific (4B)
    obj.entity_radar_cross_section = detail::unpack_le_f32(data + 112);
}

}  // namespace afi920_driver
