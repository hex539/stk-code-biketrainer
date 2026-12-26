//
//  SuperTuxKart - a fun racing game with go-kart
//  Copyright (C) 2026 SuperTuxKart-Team
//
//  This program is free software; you can redistribute it and/or
//  modify it under the terms of the GNU General Public License
//  as published by the Free Software Foundation; either version 3
//  of the License, or (at your option) any later version.
//
//  This program is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License
//  along with this program; if not, write to the Free Software
//  Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA  02111-1307, USA.

#include "input/exercise_bike/ftms_parser.hpp"

#include "utils/string_utils.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <string>

namespace
{
    /** Bounds-checked little-endian reader over a ByteView. */
    class ByteReader
    {
    private:
        FTMSParser::ByteView m_view;

    public:
        explicit ByteReader(FTMSParser::ByteView view) : m_view(view) {}

        size_t remaining() const { return m_view.size(); }

        bool skip(size_t n)
        {
            if (m_view.size() < n)
                return false;
            m_view.remove_prefix(n);
            return true;
        }

        bool readU8(uint8_t& out)
        {
            if (m_view.empty())
                return false;
            out = m_view[0];
            m_view.remove_prefix(1);
            return true;
        }

        bool readU16(uint16_t& out)
        {
            if (m_view.size() < 2)
                return false;
            out = static_cast<uint16_t>(m_view[0]) |
                  (static_cast<uint16_t>(m_view[1]) << 8);
            m_view.remove_prefix(2);
            return true;
        }

        bool readS16(int16_t& out)
        {
            uint16_t raw = 0;
            if (!readU16(raw))
                return false;
            out = static_cast<int16_t>(raw);
            return true;
        }

        bool readU32(uint32_t& out)
        {
            if (m_view.size() < 4)
                return false;
            out = static_cast<uint32_t>(m_view[0]) |
                  (static_cast<uint32_t>(m_view[1]) << 8) |
                  (static_cast<uint32_t>(m_view[2]) << 16) |
                  (static_cast<uint32_t>(m_view[3]) << 24);
            m_view.remove_prefix(4);
            return true;
        }
    };

    constexpr std::pair<uint8_t, uint8_t> packU16LE(uint16_t v)
    {
        return { static_cast<uint8_t>(v & 0xFF),
                 static_cast<uint8_t>((v >> 8) & 0xFF) };
    }

    constexpr std::pair<uint8_t, uint8_t> packS16LE(int16_t v)
    {
        return packU16LE(static_cast<uint16_t>(v));
    }
}   // namespace

// ----------------------------------------------------------------------------
void ExerciseBikeTelemetry::merge(const ExerciseBikeTelemetry& delta)
{
    if (delta.speed_kmh)        speed_kmh = delta.speed_kmh;
    if (delta.cadence_rpm)      cadence_rpm = delta.cadence_rpm;
    if (delta.resistance_level) resistance_level = delta.resistance_level;
    if (delta.power_w)          power_w = delta.power_w;
    if (delta.avg_power_w)      avg_power_w = delta.avg_power_w;
}   // ExerciseBikeTelemetry::merge

// ----------------------------------------------------------------------------
float ExerciseBikeTelemetry::getEffectivePowerWatts(
    float ref_power_w, float ref_bike_speed_kmh) const
{
    if (power_w)
        return std::max(0.0f, static_cast<float>(*power_w));
    if (avg_power_w)
        return std::max(0.0f, static_cast<float>(*avg_power_w));
    if (speed_kmh && *speed_kmh > 0.0f && ref_bike_speed_kmh > 0.0f)
    {
        const float ratio = *speed_kmh / ref_bike_speed_kmh;
        return ref_power_w * ratio * ratio * ratio;
    }
    return 0.0f;
}   // ExerciseBikeTelemetry::getEffectivePowerWatts

// ----------------------------------------------------------------------------
namespace FTMSParser
{

bool parseIndoorBikeData(ByteView bytes, ExerciseBikeTelemetry& out)
{
    out = ExerciseBikeTelemetry();
    ByteReader reader(bytes);

    uint16_t flags = 0;
    if (!reader.readU16(flags))
        return false;

    // FTMS v1.0 Section 4.9: Bit 0 (More Data) == 0 indicates Instantaneous Speed is present.
    if ((flags & FLAG_MORE_DATA) == 0)
    {
        uint16_t raw_speed = 0;
        if (!reader.readU16(raw_speed))
            return false;
        out.speed_kmh = static_cast<float>(raw_speed) * 0.01f;
    }

    if ((flags & FLAG_AVG_SPEED_PRESENT) && !reader.skip(2))
        return false;

    if (flags & FLAG_INST_CADENCE_PRESENT)
    {
        uint16_t raw_cadence = 0;
        if (!reader.readU16(raw_cadence))
            return false;
        out.cadence_rpm = static_cast<float>(raw_cadence) * 0.5f;
    }

    if ((flags & FLAG_AVG_CADENCE_PRESENT) && !reader.skip(2))
        return false;

    if ((flags & FLAG_TOTAL_DISTANCE_PRESENT) && !reader.skip(3))
        return false;

    if (flags & FLAG_RESISTANCE_PRESENT)
    {
        int16_t raw_res = 0;
        if (!reader.readS16(raw_res))
            return false;
        out.resistance_level = raw_res;
    }

    if (flags & FLAG_INST_POWER_PRESENT)
    {
        int16_t raw_power = 0;
        if (!reader.readS16(raw_power))
            return false;
        out.power_w = raw_power;
    }

    if (flags & FLAG_AVG_POWER_PRESENT)
    {
        int16_t raw_avg_power = 0;
        if (!reader.readS16(raw_avg_power))
            return false;
        out.avg_power_w = raw_avg_power;
    }

    size_t trailing_bytes = 0;
    if (flags & FLAG_EXPENDED_ENERGY_PRESENT) trailing_bytes += 5;
    if (flags & FLAG_HEART_RATE_PRESENT)      trailing_bytes += 1;
    if (flags & FLAG_MET_PRESENT)             trailing_bytes += 1;
    if (flags & FLAG_ELAPSED_TIME_PRESENT)    trailing_bytes += 2;
    if (flags & FLAG_REMAINING_TIME_PRESENT)  trailing_bytes += 2;

    return reader.remaining() >= trailing_bytes;
}   // parseIndoorBikeData

// ----------------------------------------------------------------------------
std::array<uint8_t, 10> encodeIndoorBikeData(float speed_kmh,
                                             float cadence_rpm,
                                             int16_t resistance_level,
                                             int16_t power_w)
{
    constexpr uint16_t flags = FLAG_INST_CADENCE_PRESENT |
                               FLAG_RESISTANCE_PRESENT |
                               FLAG_INST_POWER_PRESENT;
    const auto [f0, f1] = packU16LE(flags);
    const auto [s0, s1] = packU16LE(static_cast<uint16_t>(
        std::lround(std::clamp(speed_kmh, 0.0f, 655.35f) * 100.0f)));
    const auto [c0, c1] = packU16LE(static_cast<uint16_t>(
        std::lround(std::clamp(cadence_rpm, 0.0f, 32767.5f) * 2.0f)));
    const auto [r0, r1] = packS16LE(resistance_level);
    const auto [p0, p1] = packS16LE(power_w);

    return { f0, f1, s0, s1, c0, c1, r0, r1, p0, p1 };
}   // encodeIndoorBikeData

// ----------------------------------------------------------------------------
bool parseFitnessMachineFeature(ByteView bytes, FTMSMachineFeatures& out)
{
    out = FTMSMachineFeatures();
    ByteReader reader(bytes);

    uint32_t machine_unused = 0;
    uint32_t target_features = 0;
    if (!reader.readU32(machine_unused) || !reader.readU32(target_features))
        return false;

    out.target_setting_features = target_features;
    out.supports_resistance_target =
        (target_features & TARGET_FEAT_RESISTANCE_SUPPORTED) != 0;
    out.supports_indoor_bike_simulation =
        (target_features & TARGET_FEAT_SIMULATION_SUPPORTED) != 0;
    return true;
}   // parseFitnessMachineFeature

// ----------------------------------------------------------------------------
bool parseSupportedResistanceRange(ByteView bytes, FTMSResistanceRange& out)
{
    out = FTMSResistanceRange();
    ByteReader reader(bytes);

    int16_t raw_min = 0;
    int16_t raw_max = 0;
    uint16_t raw_inc = 0;
    if (!reader.readS16(raw_min) || !reader.readS16(raw_max) || !reader.readU16(raw_inc))
        return false;

    const float min_lvl = static_cast<float>(raw_min) * 0.1f;
    const float max_lvl = static_cast<float>(raw_max) * 0.1f;
    const float inc_lvl = static_cast<float>(raw_inc) * 0.1f;
    if (max_lvl <= min_lvl)
        return false;

    out.min_level = min_lvl;
    out.max_level = max_lvl;
    out.min_increment = inc_lvl > 0.0f ? inc_lvl : 0.1f;
    return true;
}   // parseSupportedResistanceRange

// ----------------------------------------------------------------------------
bool parseControlPointResponse(ByteView bytes, FTMSControlPointResponse& out)
{
    out = FTMSControlPointResponse();
    ByteReader reader(bytes);

    uint8_t resp_code = 0;
    if (!reader.readU8(resp_code) || resp_code != OPCODE_RESPONSE_CODE ||
        !reader.readU8(out.request_opcode) || !reader.readU8(out.result_code))
    {
        out = FTMSControlPointResponse();
        return false;
    }
    return true;
}   // parseControlPointResponse

// ----------------------------------------------------------------------------
std::array<uint8_t, 1> encodeRequestControl()
{
    return { OPCODE_REQUEST_CONTROL };
}

std::array<uint8_t, 1> encodeStartOrResume()
{
    return { OPCODE_START_OR_RESUME };
}

// ----------------------------------------------------------------------------
std::array<uint8_t, 7> encodeIndoorBikeSimulation(float grade_pct,
                                                  float wind_speed_mps,
                                                  float crr,
                                                  float cw)
{
    const auto [w0, w1] = packS16LE(static_cast<int16_t>(
        std::lround(std::clamp(wind_speed_mps, -32.767f, 32.767f) * 1000.0f)));
    const auto [g0, g1] = packS16LE(static_cast<int16_t>(
        std::lround(std::clamp(grade_pct, -327.67f, 327.67f) * 100.0f)));
    const auto crr_byte = static_cast<uint8_t>(
        std::lround(std::clamp(crr, 0.0f, 0.0255f) * 10000.0f));
    const auto cw_byte = static_cast<uint8_t>(
        std::lround(std::clamp(cw, 0.0f, 2.55f) * 100.0f));

    return { OPCODE_SET_INDOOR_BIKE_SIMULATION, w0, w1, g0, g1, crr_byte, cw_byte };
}   // encodeIndoorBikeSimulation

// ----------------------------------------------------------------------------
std::array<uint8_t, 2> encodeSetTargetResistance(float resistance_level)
{
    const float scaled = std::clamp(resistance_level * 10.0f, 0.0f, 255.0f);
    return { OPCODE_SET_TARGET_RESISTANCE,
             static_cast<uint8_t>(std::lround(scaled)) };
}   // encodeSetTargetResistance

// ----------------------------------------------------------------------------
std::array<uint8_t, 3> encodeSetTargetResistanceSInt16(float resistance_level)
{
    const float scaled = std::clamp(resistance_level * 10.0f, -32768.0f, 32767.0f);
    const auto [r0, r1] = packS16LE(static_cast<int16_t>(std::lround(scaled)));
    return { OPCODE_SET_TARGET_RESISTANCE, r0, r1 };
}   // encodeSetTargetResistanceSInt16

// ----------------------------------------------------------------------------
float mapGradeToResistanceLevel(float grade_pct,
                                float min_grade_pct,
                                float max_grade_pct,
                                const FTMSResistanceRange& range)
{
    if (range.max_level <= range.min_level)
        return range.min_level;

    const float span = range.max_level - range.min_level;
    const float flat_level = range.min_level + 0.25f * span;

    float target = flat_level;
    if (grade_pct >= 0.0f && max_grade_pct > 0.0f)
    {
        const float frac = std::min(1.0f, grade_pct / max_grade_pct);
        target = flat_level + frac * (range.max_level - flat_level);
    }
    else if (grade_pct < 0.0f && min_grade_pct < 0.0f)
    {
        const float frac = std::min(1.0f, grade_pct / min_grade_pct);
        target = flat_level - frac * (flat_level - range.min_level);
    }

    if (range.min_increment > 0.0f)
    {
        const float steps =
            std::round((target - range.min_level) / range.min_increment);
        target = range.min_level + steps * range.min_increment;
    }

    return std::clamp(target, range.min_level, range.max_level);
}   // mapGradeToResistanceLevel

// ----------------------------------------------------------------------------
bool matchesUUID(std::string_view uuid, uint16_t short_uuid)
{
    const std::string lower = StringUtils::toLowerCase(std::string(uuid));
    std::string_view view(lower);

    if (view.size() == 6 && view.substr(0, 2) == "0x")
    {
        view.remove_prefix(2);
    }
    else if (view.size() == 36 &&
             view.substr(0, 4) == "0000" &&
             view.substr(8) == "-0000-1000-8000-00805f9b34fb")
    {
        view = view.substr(4, 4);
    }

    if (view.size() != 4)
        return false;

    uint16_t parsed = 0;
    const auto [ptr, ec] =
        std::from_chars(view.data(), view.data() + view.size(), parsed, 16);
    return ec == std::errc() && ptr == (view.data() + view.size()) &&
           parsed == short_uuid;
}   // matchesUUID

}   // namespace FTMSParser
