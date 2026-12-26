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

#include "input/exercise_bike/mock_bike_backend.hpp"

#include <algorithm>
#include <cmath>

// ----------------------------------------------------------------------------
MockExerciseBikeBackend::MockExerciseBikeBackend(float simulated_power_w)
    : m_simulated_power_w(std::max(0.0f, simulated_power_w)),
      m_simulated_grade_pct(0.0f)
{
    m_device_info.id = "00:11:22:33:44:55";
    m_device_info.name = "FTMS Exercise Bike (Simulated)";
    m_device_info.address = "00:11:22:33:44:55";
    m_device_info.has_ftms_service = true;
    m_device_info.rssi = -45;
}   // MockExerciseBikeBackend

// ----------------------------------------------------------------------------
bool MockExerciseBikeBackend::connect(const std::string&,
                                      int,
                                      TelemetryCallback on_telemetry,
                                      StateCallback on_state_changed)
{
    m_on_telemetry = on_telemetry;
    m_on_state_changed = on_state_changed;
    m_connected = true;
    m_emit_accumulator = 0.0f;

    if (m_on_state_changed)
    {
        m_on_state_changed(BIKE_STATE_CONNECTED,
                           "Connected to " + m_device_info.name);
    }
    emitPacketNow();
    return true;
}   // connect

// ----------------------------------------------------------------------------
void MockExerciseBikeBackend::disconnect()
{
    if (m_connected)
    {
        m_connected = false;
        if (m_on_state_changed)
            m_on_state_changed(BIKE_STATE_DISCONNECTED, "Disconnected.");
    }
    m_on_telemetry = TelemetryCallback();
    m_on_state_changed = StateCallback();
}   // disconnect

// ----------------------------------------------------------------------------
void MockExerciseBikeBackend::setSimulatedGrade(float grade_pct)
{
    m_simulated_grade_pct.store(grade_pct);
}   // setSimulatedGrade

// ----------------------------------------------------------------------------
void MockExerciseBikeBackend::poll(float dt)
{
    if (!m_connected || dt <= 0.0f)
        return;

    m_emit_accumulator += dt;
    if (m_emit_accumulator >= 0.25f)
    {
        m_emit_accumulator = std::fmod(m_emit_accumulator, 0.25f);
        emitPacketNow();
    }
}   // poll

// ----------------------------------------------------------------------------
void MockExerciseBikeBackend::emitPacketNow()
{
    if (!m_on_telemetry)
        return;

    const float p = std::clamp(m_simulated_power_w, 0.0f, 2000.0f);
    const float grade = m_simulated_grade_pct.load();
    const float speed_kmh = (p > 0.0f) ? (48.0f * std::cbrt(p / 600.0f)) : 0.0f;
    const float cadence_rpm = (p > 0.0f)
        ? std::clamp(55.0f + 45.0f * std::cbrt(p / 600.0f) - grade * 0.6f, 35.0f, 125.0f)
        : 0.0f;

    FTMSParser::FTMSResistanceRange range;
    range.min_level = 1.0f;
    range.max_level = 32.0f;
    range.min_increment = 1.0f;
    const auto res_lvl = static_cast<int16_t>(std::lround(
        FTMSParser::mapGradeToResistanceLevel(grade, -10.0f, 20.0f, range)));

    const auto pkt = FTMSParser::encodeIndoorBikeData(
        speed_kmh, cadence_rpm, res_lvl, static_cast<int16_t>(std::lround(p)));

    ExerciseBikeTelemetry parsed;
    if (FTMSParser::parseIndoorBikeData(pkt, parsed))
        m_on_telemetry(parsed);
}   // emitPacketNow
