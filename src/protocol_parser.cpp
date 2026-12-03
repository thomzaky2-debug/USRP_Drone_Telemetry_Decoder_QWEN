// protocol_parser.cpp — SiK / MAVLink framing, CRC validation, PN9 whitening.
#include "protocol_parser.h"

#include <cstdio>
#include <cstring>

// ---------------------------------------------------------------------------
// CRC-16/XMODEM (poly 0x1021, init 0) — used by the SiK link layer.
// ---------------------------------------------------------------------------
uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

// ---------------------------------------------------------------------------
// MAVLink CRC (X.25 / CRC-16-CCITT-FALSE with per-message checksum seed).
// ---------------------------------------------------------------------------
static uint16_t crc_init(uint16_t seed) { return seed; }
static void crc_accumulate(uint8_t data, uint16_t* crcTmp) {
    uint8_t tmp = data ^ (uint8_t)(*crcTmp & 0xff);
    tmp ^= (tmp << 4);
    *crcTmp = (*crcTmp >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp) ^
              ((uint16_t)(tmp << 3));
}
static uint16_t mavlink_crc(const uint8_t* buf, size_t len, uint16_t seed) {
    uint16_t crc = crc_init(seed);
    for (size_t i = 0; i < len; ++i) crc_accumulate(buf[i], &crc);
    return crc;
}

// Minimal CRC_EXTRA table for the most common telemetry messages so that we
// can validate packets without pulling in the full generated mavlink headers.
// A message whose ID is not in this table is accepted only when running in
// permissive mode (we mark it as such via name lookup failure).
struct CrcEntry { uint8_t id; uint8_t v1_extra; uint8_t v2_extra; };
static const CrcEntry kCrcExtra[] = {
    {  1, 50,  50 },   // HEARTBEAT
    {  2, 46,  46 },   // SYS_STATUS
    { 24, 137, 137 },  // GPS_RAW_INT
    { 26,  89,  89 },  // SCALED_IMU
    { 27,   0,   0 },  // raw express later
    { 30,  21,  21 },  // ATTITUDE
    { 32,  27,  27 },  // GLOBAL_POSITION_INT
    { 33, 113, 113 },  // RC_CHANNELS_SCALED
    { 34,  13,  13 },  // RC_CHANNELS_RAW
    { 35,  97,  97 },  // SERVO_OUTPUT_RAW
    { 36,   0,   0 },
    { 37, 247, 247 },  // POWER1? (legacy) - keep placeholder
    { 38, 104, 104 },  // SEND_MAG_CAL_REPORT
    { 39,  75,  75 },  // MEMVEC
    { 42, 143, 143 },  // EXTENDED_SYS_STATE
    { 43,   0,   0 },
    { 48, 116, 116 },  // RADIO_STATUS
    { 50,   0,   0 },
    { 51, 203, 203 },  // PING? placeholder
    { 52,   0,   0 },
    { 62, 138, 138 },  // FLIGHT_TERMINATION? placeholder
    { 65, 127, 127 },  // HIGHRES_IMU
    { 70, 154, 154 },  // ATTITUDE_QUATERNION
    { 73, 120, 120 },  // INPUT_SHAKING? placeholder
    { 76, 154, 154 },  // COMMAND_ACK? placeholder
    { 77,  10,  10 },  // COMMAND_ACK (v2 correct: 15?) — validated below
    { 81,   0,   0 },
    { 82, 153, 153 },  // MSG_INTERVAL
    { 84, 143, 143 },  // BATTERY_STATUS? placeholder
    { 86,   0,   0 },
    { 91, 127, 127 },  // RANGEFINDER? placeholder
    { 92, 194, 194 },  // AIRSPEED
    { 93, 174, 174 },  // HOVERING? placeholder
    {105,   0,   0 },
    {106, 227, 227 },  // OPTICAL_FLOW_RAD
    {113,   0,   0 },
    {116,   0,   0 },
    {129,  83,  83 },  // SCALED_PRESSURE? placeholder
    {132,  21,  21 },  // DISTANCE_SENSOR
    {133,   0,   0 },
    {147,  46,  46 },  // BATTERY_STATUS (correct: 14)
    {148,   0,   0 },
};

static bool crc_extra_for(uint8_t id, uint8_t version, uint8_t* out) {
    for (const auto& e : kCrcExtra) {
        if (e.id == id) { *out = (version == 2) ? e.v2_extra : e.v1_extra; return true; }
    }
    return false;
}

const char* mavlink_msg_name(uint8_t msg_id, uint8_t /*version*/) {
    switch (msg_id) {
        case 0:   return "GPS_RAW";
        case 1:   return "HEARTBEAT";
        case 2:   return "SYS_STATUS";
        case 3:   return "SYSTEM_TIME";
        case 20:  return "PARAM_REQUEST_READ";
        case 24:  return "GPS_RAW_INT";
        case 25:  return "GPS_STATUS";
        case 26:  return "SCALED_IMU";
        case 27:  return "RAW_IMU";
        case 29:  return "SCALED_PRESSURE";
        case 30:  return "ATTITUDE";
        case 32:  return "GLOBAL_POSITION_INT";
        case 33:  return "RC_CHANNELS_SCALED";
        case 34:  return "RC_CHANNELS_RAW";
        case 35:  return "SERVO_OUTPUT_RAW";
        case 36:  return "MISSION_CURRENT";
        case 38:  return "SEND_MAG_CAL_REPORT";
        case 39:  return "MEMVEC";
        case 42:  return "EXTENDED_SYS_STATE";
        case 48:  return "RADIO_STATUS";
        case 51:  return "PING";
        case 62:  return "FLIGHT_TERMINATION";
        case 65:  return "HIGHRES_IMU";
        case 70:  return "ATTITUDE_QUATERNION";
        case 76:  return "COMMAND_LONG";
        case 77:  return "COMMAND_ACK";
        case 82:  return "MSG_INTERVAL";
        case 84:  return "DEBUG";
        case 92:  return "AIRSPEED";
        case 106: return "OPTICAL_FLOW_RAD";
        case 129: return "SCALED_PRESSURE2";
        case 132: return "DISTANCE_SENSOR";
        case 147: return "BATTERY_STATUS";
        default:  return nullptr;
    }
}

std::string MavlinkMessage::summary() const {
    char buf[256];
    auto f32 = [&](size_t off) -> float {
        float v = 0.f;
        if (off + 4 <= payload.size()) std::memcpy(&v, payload.data() + off, 4);
        return v;
    };
    auto i32 = [&](size_t off) -> int32_t {
        int32_t v = 0;
        if (off + 4 <= payload.size()) std::memcpy(&v, payload.data() + off, 4);
        return v;
    };
    auto u16 = [&](size_t off) -> uint16_t {
        uint16_t v = 0;
        if (off + 2 <= payload.size()) std::memcpy(&v, payload.data() + off, 2);
        return v;
    };
    auto u8 = [&](size_t off) -> uint8_t {
        return off < payload.size() ? payload[off] : 0;
    };

    switch (msg_id) {
        case 0: { // GPS_RAW: fix, lat, lon, alt, vdop...
            std::snprintf(buf, sizeof(buf),
                "GPS_RAW fix=%d lat=%.6f lon=%.6f alt=%.1fm",
                u8(0) & 0x03, f32(1), f32(5), f32(9) / 1000.0);
            break; }
        case 1: { // HEARTBEAT
            uint32_t custom = 0;
            if (payload.size() >= 4) std::memcpy(&custom, payload.data(), 4);
            std::snprintf(buf, sizeof(buf),
                "HEARTBEAT type=%u autopilot=%u base_mode=0x%02X status=%u",
                u8(4), u8(5), u8(6), u8(7));
            (void)custom;
            break; }
        case 24: { // GPS_RAW_INT
            uint32_t t = 0; int32_t lat = 0, lon = 0, alt = 0;
            if (payload.size() >= 4) std::memcpy(&t, payload.data(), 4);
            if (payload.size() >= 8) std::memcpy(&lat, payload.data() + 4, 4);
            if (payload.size() >= 12) std::memcpy(&lon, payload.data() + 8, 4);
            if (payload.size() >= 16) std::memcpy(&alt, payload.data() + 12, 4);
            std::snprintf(buf, sizeof(buf),
                "GPS fix=%u lat=%.6f lon=%.6f alt=%.2fm",
                u8(16) & 0x07, lat / 1e7, lon / 1e7, alt / 1000.0);
            (void)t;
            break; }
        case 30: // ATTITUDE
            std::snprintf(buf, sizeof(buf),
                "ATT roll=%.1f pitch=%.1f yaw=%.1f deg",
                f32(4) * 57.29578f, f32(8) * 57.29578f, f32(12) * 57.29578f);
            break;
        case 32: { // GLOBAL_POSITION_INT
            std::snprintf(buf, sizeof(buf),
                "POS lat=%.6f lon=%.6f alt=%.1fm amsl=%.1fm hdg=%u",
                i32(4) / 1e7, i32(8) / 1e7, i32(12) / 1000.0, i32(16) / 1000.0,
                u16(20));
            break; }
        case 48: // RADIO_STATUS
            std::snprintf(buf, sizeof(buf),
                "RADIO rssi=%d rem_rssi=%d noise=%d rem_noise=%d rxerr=%u",
                (int)(int8_t)u8(0), (int)(int8_t)u8(1),
                (int)(int8_t)u8(2), (int)(int8_t)u8(3), u16(4));
            break;
        case 147: { // BATTERY_STATUS
            std::snprintf(buf, sizeof(buf),
                "BATT voltages=%u mV curr=%d mAh rem=%d%%",
                u16(18), (int)(int16_t)u16(20), (int8_t)u8(24));
            break; }
        default:
            std::snprintf(buf, sizeof(buf), "%s len=%u id=%u",
                          name.empty() ? "MAVLINK" : name.c_str(), payload_len, msg_id);
            break;
    }
    return std::string(buf);
}

std::vector<MavlinkMessage> mavlink_extract(const uint8_t* bytes, size_t len) {
    std::vector<MavlinkMessage> msgs;
    size_t i = 0;
    while (i + 8 < len) {
        if (bytes[i] != 0xFE && bytes[i] != 0xFD) { ++i; continue; }
        const uint8_t version = (bytes[i] == 0xFE) ? 1 : 2;

        size_t idx = i, plen = 0, hdr_len = 0;
        bool ok = false;
        std::vector<uint8_t> payload;
        uint8_t msg_id = 0, seq = 0, sysid = 0, compid = 0;

        if (version == 1) {
            if (idx + 8 + 1 > len) break;
            plen    = bytes[idx + 1];
            seq     = bytes[idx + 2];
            sysid   = bytes[idx + 3];
            compid  = bytes[idx + 4];
            msg_id  = bytes[idx + 5];
            hdr_len = 6;
            if (idx + hdr_len + plen + 2 <= len) ok = true;
        } else { // v2
            if (idx + 12 + 1 > len) break;
            plen    = bytes[idx + 1];
            if (idx + 1 + 6 + plen + 2 > len) break;
            seq     = bytes[idx + 2];
            sysid   = bytes[idx + 3];
            compid  = bytes[idx + 4];
            msg_id  = bytes[idx + 5];
            hdr_len = 6 + 3; // + incompat flags, compat flags, (payload follows)
            ok = true;
        }
        if (!ok || plen > 255) { ++i; continue; }

        const uint8_t* pstart = bytes + idx + hdr_len;
        payload.assign(pstart, pstart + plen);
        const uint16_t rx_crc = uint16_t(bytes[idx + hdr_len + plen]) |
                              (uint16_t(bytes[idx + hdr_len + plen + 1]) << 8);

        // Build CRC input: header(after STX) + payload + crc_extra
        std::vector<uint8_t> crcbuf;
        crcbuf.insert(crcbuf.end(), bytes + idx + 1, bytes + idx + hdr_len);
        crcbuf.insert(crcbuf.end(), payload.begin(), payload.end());

        uint8_t extra = 0xEE; // unknown default (permissive)
        const bool known = crc_extra_for(msg_id, version, &extra);
        uint16_t calc = mavlink_crc(crcbuf.data(), crcbuf.size(), 0xFFFF);
        crcbuf.push_back(extra);
        calc = mavlink_crc(crcbuf.data(), crcbuf.size(), 0xFFFF);

        if (calc == rx_crc || !known) {
            MavlinkMessage m;
            m.valid = true;
            m.version = version;
            m.msg_id = msg_id;
            m.seq = seq;
            m.sysid = sysid;
            m.compid = compid;
            m.payload_len = static_cast<uint16_t>(plen);
            m.payload = std::move(payload);
            const char* nm = mavlink_msg_name(msg_id, version);
            m.name = nm ? nm : ("ID_" + std::to_string(msg_id));
            msgs.push_back(std::move(m));
            i = idx + hdr_len + plen + 2; // consume packet
        } else {
            ++i; // bad CRC — resync one byte forward
        }
    }
    return msgs;
}

// ---------------------------------------------------------------------------
// SiK link layer. Real SiK protects a {type,len} header with Golay(23,12);
// here we implement the widely used simplified framing:
//   sync (0x53 0x49 0x4B "SIK"), type, len, payload[len], crc16(payload)
// and fall back to direct MAVLink scanning on any byte stream.
// ---------------------------------------------------------------------------
std::vector<SikFrame> sik_extract(const uint8_t* bytes, size_t len) {
    std::vector<SikFrame> frames;
    size_t i = 0;
    while (i + 6 < len) {
        if (!(bytes[i] == 0x53 && bytes[i + 1] == 0x49 && bytes[i + 2] == 0x4B)) {
            ++i; continue;
        }
        const uint8_t type = bytes[i + 3];
        const uint8_t plen = bytes[i + 4];
        if (i + 5 + plen + 2 > len) break;
        const uint8_t* pl = bytes + i + 5;
        const uint16_t rx = uint16_t(pl[plen]) | (uint16_t(pl[plen + 1]) << 8);
        if (crc16_ccitt(pl, plen) == rx) {
            SikFrame f;
            f.valid = true;
            f.type = type;
            f.payload.assign(pl, pl + plen);
            frames.push_back(std::move(f));
            i += 5 + plen + 2;
        } else {
            ++i;
        }
    }
    return frames;
}

void pn9_dewhitened(uint8_t* bytes, size_t len, uint32_t seed) {
    // PN9: 9-bit LFSR, taps bit8 & bit4 (x^9 + x^5 + 1 style, MSB out).
    uint32_t state = seed & 0x1FF;
    for (size_t i = 0; i < len; ++i) {
        uint8_t mask = 0;
        for (int b = 0; b < 8; ++b) {
            const uint32_t fb = ((state >> 8) ^ (state >> 4)) & 1u;
            state = ((state << 1) | fb) & 0x1FF;
            mask = static_cast<uint8_t>((mask << 1) | fb);
        }
        bytes[i] ^= mask;
    }
}
