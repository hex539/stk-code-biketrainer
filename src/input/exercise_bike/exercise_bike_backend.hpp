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

#ifndef HEADER_EXERCISE_BIKE_BACKEND_HPP
#define HEADER_EXERCISE_BIKE_BACKEND_HPP

#include "input/exercise_bike/ftms_parser.hpp"
#include "utils/no_copy.hpp"

#include <cstdint>
#include <functional>
#include <string>

struct ExerciseBikeDeviceInfo
{
    std::string id;
    std::string name;
    std::string address;
    bool        has_ftms_service = false;
    int16_t     rssi = -127;
};

enum ExerciseBikeConnectionState : int
{
    BIKE_STATE_DISCONNECTED = 0,
    BIKE_STATE_SCANNING,
    BIKE_STATE_CONNECTING,
    BIKE_STATE_CONNECTED,
    BIKE_STATE_ERROR
};

/**
 * \brief Pluggable transport backend for FTMS exercise bikes.
 * \ingroup input
 */
class IExerciseBikeBackend : public NoCopy
{
public:
    typedef std::function<void(const ExerciseBikeTelemetry&)> TelemetryCallback;
    typedef std::function<void(ExerciseBikeConnectionState, const std::string&)> StateCallback;

    virtual ~IExerciseBikeBackend() {}

    virtual bool isAvailable() const = 0;

    virtual bool connect(const std::string& preferred_device,
                         int scan_timeout_ms,
                         TelemetryCallback on_telemetry,
                         StateCallback on_state_changed) = 0;

    virtual void disconnect() = 0;
    virtual void poll(float dt) { (void)dt; }
    virtual void setSimulatedGrade(float grade_pct) { (void)grade_pct; }

    virtual ExerciseBikeDeviceInfo getConnectedDeviceInfo() const = 0;
    virtual std::string getLastError() const = 0;
};   // class IExerciseBikeBackend

#endif // HEADER_EXERCISE_BIKE_BACKEND_HPP
