// protocol_parser.h — framing + CRC for SiK-style links and MAVLink payloads.
#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

// --- CRC-16/XMODEM used by SiK radio link layer -----------------------------
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

// --- MAVLink v1/v2 ----------------------------------------------------------
struct MavlinkMessage {
    bool     valid = false;
    uint8_t  version = 0;       // 1 or 2
    uint8_t  msg_id = 0;
    uint8_t  seq = 0;
    uint8_t  sysid = 0;
    uint8_t  compid = 0;
    uint16_t payload_len = 0;   // actual payload bytes carried here
    std::vector<uint8_t> payload;
    std::string name;           // decoded message name (subset table)

    // Human readable summary for the GUI telemetry table.
    std::string summary() const;
};

// Scan a byte stream for MAVLink packets; appends every well-formed packet
// found (handles both v1 0xFE and v2 0xFD framing with CRC-extra).
std::vector<MavlinkMessage> mavlink_extract(const uint8_t* bytes, size_t len);

// --- SiK link-layer frames ---------------------------------------------------
// SiK uses a Golay(23,12)-protected header {type,len} followed by payload and
// a CRC-16. We implement a simplified search over the common sync variant
// plus a raw fallback that just looks for embedded MAVLink.
struct SikFrame {
    bool valid = false;
    uint8_t type = 0;
    std::vector<uint8_t> payload;   // usually contains MAVLink packets
};

std::vector<SikFrame> sik_extract(const uint8_t* bytes, size_t len);

// PN9 de-whitening (common on proprietary 2.4 GHz telemetry such as DJT-style
// links). XOR against the PN9 generator sequence.
void pn9_dewhitened(uint8_t* bytes, size_t len, uint32_t seed = 0x01FF);

// Decode well-known MAVLink message IDs to names (small built-in subset).
const char* mavlink_msg_name(uint8_t msg_id, uint8_t version);
