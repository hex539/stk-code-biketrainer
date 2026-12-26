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

#ifndef HEADER_EXERCISE_BIKE_DEVICE_HPP
#define HEADER_EXERCISE_BIKE_DEVICE_HPP

#include "input/exercise_bike/bike_speed_model.hpp"
#include "input/exercise_bike/exercise_bike_backend.hpp"
#include "input/exercise_bike/ftms_parser.hpp"
#include "input/input_device.hpp"

#include <atomic>
#include <memory>
#include <mutex>

class AbstractKart;
class IExerciseBikeSteering;
class KartControl;

/**
 * \brief SuperTuxKart InputDevice representing a connected FTMS exercise bike.
 * \ingroup input
 */
class ExerciseBikeDevice : public InputDevice
{
private:
    mutable std::mutex m_telemetry_mutex;
    ExerciseBikeTelemetry m_telemetry;
    ExerciseBikeDeviceInfo m_device_info;
    uint64_t m_last_packet_ms = 0;
    bool     m_has_telemetry = false;

    std::atomic<bool>  m_connected_atomic{false};
    std::atomic<float> m_last_power_w{0.0f};
    std::atomic<float> m_last_cadence_rpm{-1.0f};
    std::atomic<float> m_smoothed_grade_pct{0.0f};
    float              m_last_forwarded_grade_pct = 0.0f;

    BikeSpeedModel m_speed_model;
    std::unique_ptr<IExerciseBikeSteering> m_steering;

    bool m_auto_steer_enabled = true;
    bool m_incline_enabled = true;

public:
    ExerciseBikeDevice();
    virtual ~ExerciseBikeDevice();

    virtual bool processAndMapInput(Input::InputType type, const int id,
                                    InputManager::InputDriverMode mode,
                                    PlayerAction* action,
                                    int* value = NULL) override;

    void onTelemetryReceived(const ExerciseBikeTelemetry& telemetry);
    void onConnectionChanged(bool connected, const ExerciseBikeDeviceInfo& info);

    bool isBikeConnected() const { return m_connected_atomic.load(); }

    void setSteeringStrategy(std::unique_ptr<IExerciseBikeSteering> strategy);
    bool isAutoSteerActiveForCurrentMode() const;
    bool isInclineEnabled() const { return m_incline_enabled; }

    void syncConfig();
    void resetForRace(AbstractKart* kart);

    void updateKart(AbstractKart* kart,
                    KartControl* controls,
                    int ticks,
                    bool has_manual_steer);

    ExerciseBikeTelemetry getTelemetrySnapshot() const;

    float getCurrentPowerWatts() const   { return m_last_power_w.load(); }
    /** Returns latest cadence in RPM, or < 0 if cadence is not reported. */
    float getCurrentCadenceRPM() const   { return m_last_cadence_rpm.load(); }
    float getCurrentGradePercent() const { return m_smoothed_grade_pct.load(); }
};   // class ExerciseBikeDevice

#endif // HEADER_EXERCISE_BIKE_DEVICE_HPP
