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

#ifndef HEADER_MOCK_BIKE_BACKEND_HPP
#define HEADER_MOCK_BIKE_BACKEND_HPP

#include "input/exercise_bike/exercise_bike_backend.hpp"

#include <atomic>

/**
 * \brief Simulated FTMS exercise bike backend for testing without BLE hardware
 *        (--bike-sim-power=<watts> and --unit-testing).
 * \ingroup input
 */
class MockExerciseBikeBackend : public IExerciseBikeBackend
{
private:
    float m_simulated_power_w;
    std::atomic<float> m_simulated_grade_pct;
    float m_emit_accumulator = 0.0f;
    bool  m_connected = false;
    ExerciseBikeDeviceInfo m_device_info;
    TelemetryCallback m_on_telemetry;
    StateCallback m_on_state_changed;

    void emitPacketNow();

public:
    explicit MockExerciseBikeBackend(float simulated_power_w = 200.0f);
    virtual ~MockExerciseBikeBackend() { disconnect(); }

    virtual bool isAvailable() const override { return true; }

    virtual bool connect(const std::string& preferred_device,
                         int scan_timeout_ms,
                         TelemetryCallback on_telemetry,
                         StateCallback on_state_changed) override;

    virtual void disconnect() override;
    virtual void poll(float dt) override;
    virtual void setSimulatedGrade(float grade_pct) override;

    virtual ExerciseBikeDeviceInfo getConnectedDeviceInfo() const override
    {
        return m_device_info;
    }
    virtual std::string getLastError() const override { return std::string(); }
};   // class MockExerciseBikeBackend

#endif // HEADER_MOCK_BIKE_BACKEND_HPP
