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

#ifndef HEADER_EXERCISE_BIKE_MANAGER_HPP
#define HEADER_EXERCISE_BIKE_MANAGER_HPP

#include "states_screens/state_manager.hpp"
#include "utils/no_copy.hpp"

#include <atomic>
#include <memory>
#include <string>

class AbstractKart;
class ExerciseBikeDevice;
class ExerciseBikeManager;
class IExerciseBikeBackend;
struct ExerciseBikeTelemetry;
enum ExerciseBikeConnectionState : int;

extern ExerciseBikeManager* exercise_bike_manager;

/**
 * \brief Manages the pluggable FTMS exercise bike backend and ExerciseBikeDevice.
 * \ingroup input
 */
class ExerciseBikeManager : public NoCopy
{
private:
    static bool m_auto_connect_on_start;

    std::unique_ptr<IExerciseBikeBackend> m_backend;
    std::unique_ptr<ExerciseBikeDevice>   m_device;
    std::atomic<int>                      m_state{0};

    void handleStateChanged(ExerciseBikeConnectionState state,
                            const std::string& detail);
    void handleTelemetry(const ExerciseBikeTelemetry& telemetry);

public:
    ExerciseBikeManager();
    ~ExerciseBikeManager();

    static void enableAutoConnect() { m_auto_connect_on_start = true; }

    void configureFromCommandLine();
    void setBackend(std::unique_ptr<IExerciseBikeBackend> backend);

    bool connectAsync(int scan_timeout_ms = 6000);
    void disconnect();
    void update(float dt);
    void setSimulatedGrade(float grade_pct);
    void askUserToConnectBike();

    bool isBackendAvailable() const;
    bool isConnected() const;

    ExerciseBikeDevice* getDevice() const { return m_device.get(); }

    /** Returns the active ExerciseBikeDevice if it controls \p player (either
     *  explicitly assigned or automatically active in single-player mode). */
    ExerciseBikeDevice* getActiveDeviceForPlayer(
        const StateManager::ActivePlayer* player) const;

    /** Returns the active ExerciseBikeDevice if it controls \p kart. */
    ExerciseBikeDevice* getActiveDeviceForKart(const AbstractKart* kart) const;

    static void unitTesting();
};   // class ExerciseBikeManager

#endif // HEADER_EXERCISE_BIKE_MANAGER_HPP
