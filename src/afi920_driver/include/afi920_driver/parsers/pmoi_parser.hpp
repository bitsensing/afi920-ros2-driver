// Copyright (c) 2025-2026 bitsensing Inc. All rights reserved.
/**
 * @file pmoi_parser.hpp
 * @brief PMOI (Potentially Moving Object Interface) payload parser
 *
 * Deserializes the ISO 23150 PMOI payload (after the E2E header) into PmoiFrame.
 * Header: 30 bytes + Objects: 116 bytes each (little-endian).
 */
#pragma once

#include "afi920_driver/radar_types.hpp"
#include <cstdint>
#include <cstddef>

namespace afi920_driver {

class PmoiParser {
public:
    /**
     * @brief Parse a PMOI payload
     * @param payload PMOI payload bytes (little-endian)
     * @param len Payload length
     * @param[out] frame Output frame (objects_storage is populated)
     * @return 0 on success, -1 on a payload shorter than the 30-byte header.
     *         NumberOfValidPMO is limited to BTS_PMOI_MAX_OBJECTS and to the
     *         whole objects present in the payload.
     */
    int Parse(const uint8_t* payload, size_t len, PmoiFrame& frame);

    /// Parse one 116-byte object entity.
    static void ParseObject(const uint8_t* data, bts_pmoi_object_t& obj);
};

}  // namespace afi920_driver
