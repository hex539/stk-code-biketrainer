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

#ifndef HEADER_FTMS_PARSER_HPP
#define HEADER_FTMS_PARSER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

/**
 * \brief Gameplay-relevant telemetry parsed from FTMS Indoor Bike Data (0x2AD2).
 * \ingroup input
 */
struct ExerciseBikeTelemetry
{
    std::optional<float>   speed_kmh;
    std::optional<float>   cadence_rpm;
    std::optional<int16_t> resistance_level;
    std::optional<int16_t> power_w;
    std::optional<int16_t> avg_power_w;

    /** Merges populated fields from \p delta (supports FTMS More Data split packets). */
    void merge(const ExerciseBikeTelemetry& delta);

    /** Returns non-negative pedaling power in Watts (falling back to average
     *  power or a cubic speed estimate when the bike lacks a power meter). */
    float getEffectivePowerWatts(float ref_power_w = 600.0f,
                                 float ref_bike_speed_kmh = 48.0f) const;
};

/**
 * \brief Bluetooth SIG Fitness Machine Service (FTMS) protocol parser and encoders.
 * \ingroup input
 */
namespace FTMSParser
{
    /** Lightweight non-owning view over contiguous bytes (C++17 std::span equivalent). */
    class ByteView
    {
    private:
        const uint8_t* m_data = nullptr;
        size_t         m_size = 0;

    public:
        constexpr ByteView() noexcept = default;
        constexpr ByteView(const uint8_t* data, size_t size) noexcept
            : m_data(data), m_size(data ? size : 0) {}

        template <size_t N>
        constexpr ByteView(const std::array<uint8_t, N>& arr) noexcept
            : m_data(arr.data()), m_size(N) {}

        constexpr const uint8_t* data() const noexcept { return m_data; }
        constexpr size_t size() const noexcept         { return m_size; }
        constexpr bool empty() const noexcept          { return m_size == 0; }
        constexpr uint8_t operator[](size_t i) const noexcept { return m_data[i]; }

        constexpr void remove_prefix(size_t n) noexcept
        {
            m_data += n;
            m_size -= n;
        }
    };

    // 16-bit Bluetooth SIG UUIDs for FTMS
    inline constexpr uint16_t UUID_SERVICE_FTMS             = 0x1826;
    inline constexpr uint16_t UUID_CHAR_FTMS_FEATURE        = 0x2ACC;
    inline constexpr uint16_t UUID_CHAR_INDOOR_BIKE_DATA    = 0x2AD2;
    inline constexpr uint16_t UUID_CHAR_RESISTANCE_RANGE    = 0x2AD6;
    inline constexpr uint16_t UUID_CHAR_CONTROL_POINT       = 0x2AD9;

    // FTMS Indoor Bike Data (0x2AD2) Flags bitmasks (FTMS v1.0, Section 4.9)
    inline constexpr uint16_t FLAG_MORE_DATA                = 0x0001; // 0 => Instantaneous Speed present
    inline constexpr uint16_t FLAG_AVG_SPEED_PRESENT        = 0x0002;
    inline constexpr uint16_t FLAG_INST_CADENCE_PRESENT     = 0x0004;
    inline constexpr uint16_t FLAG_AVG_CADENCE_PRESENT      = 0x0008;
    inline constexpr uint16_t FLAG_TOTAL_DISTANCE_PRESENT   = 0x0010;
    inline constexpr uint16_t FLAG_RESISTANCE_PRESENT       = 0x0020;
    inline constexpr uint16_t FLAG_INST_POWER_PRESENT       = 0x0040;
    inline constexpr uint16_t FLAG_AVG_POWER_PRESENT        = 0x0080;
    inline constexpr uint16_t FLAG_EXPENDED_ENERGY_PRESENT  = 0x0100;
    inline constexpr uint16_t FLAG_HEART_RATE_PRESENT       = 0x0200;
    inline constexpr uint16_t FLAG_MET_PRESENT              = 0x0400;
    inline constexpr uint16_t FLAG_ELAPSED_TIME_PRESENT     = 0x0800;
    inline constexpr uint16_t FLAG_REMAINING_TIME_PRESENT   = 0x1000;

    // FTMS Target Setting Features bitmasks (bytes 4..7 of 0x2ACC)
    inline constexpr uint32_t TARGET_FEAT_RESISTANCE_SUPPORTED  = 0x00000004u;
    inline constexpr uint32_t TARGET_FEAT_SIMULATION_SUPPORTED  = 0x00002000u;

    // FTMS Control Point (0x2AD9) Opcodes & Result Codes (FTMS v1.0, Section 4.16)
    inline constexpr uint8_t OPCODE_REQUEST_CONTROL             = 0x00;
    inline constexpr uint8_t OPCODE_SET_TARGET_RESISTANCE       = 0x04;
    inline constexpr uint8_t OPCODE_START_OR_RESUME             = 0x07;
    inline constexpr uint8_t OPCODE_SET_INDOOR_BIKE_SIMULATION  = 0x11;
    inline constexpr uint8_t OPCODE_RESPONSE_CODE               = 0x80;

    inline constexpr uint8_t RESULT_SUCCESS                     = 0x01;
    inline constexpr uint8_t RESULT_OP_CODE_NOT_SUPPORTED       = 0x02;
    inline constexpr uint8_t RESULT_INVALID_PARAMETER           = 0x03;
    inline constexpr uint8_t RESULT_CONTROL_NOT_PERMITTED       = 0x05;

    struct FTMSMachineFeatures
    {
        uint32_t target_setting_features = 0;
        bool     supports_resistance_target = false;
        bool     supports_indoor_bike_simulation = false;
    };

    struct FTMSResistanceRange
    {
        float min_level = 1.0f;
        float max_level = 20.0f;
        float min_increment = 1.0f;
    };

    struct FTMSControlPointResponse
    {
        uint8_t request_opcode = 0;
        uint8_t result_code = 0;
    };

    bool parseIndoorBikeData(ByteView bytes, ExerciseBikeTelemetry& out);
    bool parseFitnessMachineFeature(ByteView bytes, FTMSMachineFeatures& out);
    bool parseSupportedResistanceRange(ByteView bytes, FTMSResistanceRange& out);
    bool parseControlPointResponse(ByteView bytes, FTMSControlPointResponse& out);

    std::array<uint8_t, 1>  encodeRequestControl();
    std::array<uint8_t, 1>  encodeStartOrResume();
    std::array<uint8_t, 7>  encodeIndoorBikeSimulation(float grade_pct,
                                                       float wind_speed_mps = 0.0f,
                                                       float crr = 0.0040f,
                                                       float cw = 0.51f);
    std::array<uint8_t, 2>  encodeSetTargetResistance(float resistance_level);
    std::array<uint8_t, 3>  encodeSetTargetResistanceSInt16(float resistance_level);
    std::array<uint8_t, 10> encodeIndoorBikeData(float speed_kmh,
                                                 float cadence_rpm,
                                                 int16_t resistance_level,
                                                 int16_t power_w);

    float mapGradeToResistanceLevel(float grade_pct,
                                    float min_grade_pct,
                                    float max_grade_pct,
                                    const FTMSResistanceRange& range);

    bool matchesUUID(std::string_view uuid, uint16_t short_uuid);
}   // namespace FTMSParser

#endif // HEADER_FTMS_PARSER_HPP
