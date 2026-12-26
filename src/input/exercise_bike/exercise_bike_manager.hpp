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
struct BtleplugBikeHandle;

extern ExerciseBikeManager* exercise_bike_manager;

/**
 * \brief Manages BLE FTMS exercise bike connection, simulation, and ExerciseBikeDevice.
 * \ingroup input
 */
class ExerciseBikeManager : public NoCopy
{
private:
    static bool m_auto_connect_on_start;

    BtleplugBikeHandle*                 m_ble_handle = nullptr;
    std::unique_ptr<ExerciseBikeDevice> m_device;
    std::atomic<bool>                   m_connected{false};

    bool  m_sim_active     = false;
    float m_sim_power_w    = 0.0f;
    float m_sim_grade_pct  = 0.0f;
    float m_sim_emit_timer = 0.0f;

    void emitSimulatedTelemetry();
    void handleBleState(int state, const char* device_name, const char* detail);

public:
    ExerciseBikeManager();
    ~ExerciseBikeManager();

    static void enableAutoConnect() { m_auto_connect_on_start = true; }

    void configureFromCommandLine();
    void startSimulation(float power_w);

    bool connectAsync(int scan_timeout_ms = 6000);
    void disconnect();
    void update(float dt);
    void setSimulatedGrade(float grade_pct);
    void askUserToConnectBike();

    bool isConnected() const { return m_connected.load(); }

    ExerciseBikeDevice* getDevice() const { return m_device.get(); }

    ExerciseBikeDevice* getActiveDeviceForPlayer(
        const StateManager::ActivePlayer* player) const;

    ExerciseBikeDevice* getActiveDeviceForKart(const AbstractKart* kart) const;

    static void unitTesting();
};   // class ExerciseBikeManager

#endif // HEADER_EXERCISE_BIKE_MANAGER_HPP
