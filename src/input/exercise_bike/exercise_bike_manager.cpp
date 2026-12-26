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

#include "input/exercise_bike/exercise_bike_manager.hpp"

#include "config/user_config.hpp"
#include "input/exercise_bike/bike_speed_model.hpp"
#include "input/exercise_bike/exercise_bike_device.hpp"
#include "karts/abstract_kart.hpp"
#include "karts/controller/controller.hpp"
#include "race/race_manager.hpp"
#include "utils/log.hpp"
#include "utils/string_utils.hpp"
#include "utils/translation.hpp"

#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
#include "btleplug_ftms.h"
#endif

#ifndef SERVER_ONLY
#include "states_screens/dialogs/message_dialog.hpp"
#endif

#include <algorithm>
#include <cassert>
#include <cmath>

ExerciseBikeManager* exercise_bike_manager = nullptr;
bool ExerciseBikeManager::m_auto_connect_on_start = false;

namespace
{
    const char* NO_BLE_SUPPORT_MSG =
        "Built without btleplug/ftms BLE support. Install Rust >= 1.85.1 "
        "(cargo/rustc) and libdbus-1-dev (on Linux) and rebuild.";
}

// ----------------------------------------------------------------------------
ExerciseBikeManager::ExerciseBikeManager()
    : m_device(std::make_unique<ExerciseBikeDevice>())
{
}   // ExerciseBikeManager

// ----------------------------------------------------------------------------
ExerciseBikeManager::~ExerciseBikeManager()
{
    disconnect();
#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    if (m_ble_handle)
    {
        btleplug_ftms_destroy(m_ble_handle);
        m_ble_handle = nullptr;
    }
#endif
}   // ~ExerciseBikeManager

// ----------------------------------------------------------------------------
void ExerciseBikeManager::configureFromCommandLine()
{
    if (m_device)
        m_device->syncConfig();

    if (UserConfigParams::m_exercise_bike_sim_power >= 0.0f)
    {
        startSimulation(UserConfigParams::m_exercise_bike_sim_power);
        return;
    }

    if (m_auto_connect_on_start || UserConfigParams::m_exercise_bike_enabled)
        connectAsync();
}   // configureFromCommandLine

// ----------------------------------------------------------------------------
void ExerciseBikeManager::startSimulation(float power_w)
{
    disconnect();
    m_sim_active     = true;
    m_sim_power_w    = std::clamp(power_w, 0.0f, 2000.0f);
    m_sim_grade_pct  = 0.0f;
    m_sim_emit_timer = 0.0f;
    m_connected.store(true);

    Log::info("ExerciseBike", "Simulating FTMS exercise bike at %.1f W.",
              m_sim_power_w);
    if (m_device)
        m_device->onConnectionChanged(true, "FTMS Exercise Bike (Simulated)");
    emitSimulatedTelemetry();
}   // startSimulation

// ----------------------------------------------------------------------------
void ExerciseBikeManager::emitSimulatedTelemetry()
{
    if (!m_device)
        return;

    ExerciseBikeTelemetry sample;
    sample.power_w = m_sim_power_w;
    sample.speed_kmh = (m_sim_power_w > 0.0f)
        ? (48.0f * std::cbrt(m_sim_power_w / 600.0f))
        : 0.0f;
    sample.cadence_rpm = (m_sim_power_w > 0.0f)
        ? std::clamp(55.0f + 45.0f * std::cbrt(m_sim_power_w / 600.0f) -
                         m_sim_grade_pct * 0.6f,
                     35.0f, 125.0f)
        : 0.0f;
    m_device->onTelemetryReceived(sample);
}   // emitSimulatedTelemetry

// ----------------------------------------------------------------------------
void ExerciseBikeManager::handleBleState(int state,
                                         const char* device_name,
                                         const char* detail)
{
#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    const bool connected = (state == BTLEPLUG_STATE_CONNECTED);
    m_connected.store(connected);
    if (m_device)
    {
        m_device->onConnectionChanged(connected,
                                      device_name ? device_name : "");
    }
    if (detail && detail[0] != '\0')
    {
        if (state == BTLEPLUG_STATE_ERROR)
            Log::warn("ExerciseBike", "%s", detail);
        else
            Log::info("ExerciseBike", "%s", detail);
    }
#else
    (void)state;
    (void)device_name;
    (void)detail;
#endif
}   // handleBleState

// ----------------------------------------------------------------------------
bool ExerciseBikeManager::connectAsync(int scan_timeout_ms)
{
#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    if (m_sim_active)
        disconnect();

    if (!m_ble_handle)
    {
        m_ble_handle = btleplug_ftms_create(
            [](void* ud, const BtleplugBikeTelemetry* raw)
            {
                auto* self = static_cast<ExerciseBikeManager*>(ud);
                if (!self || !self->m_device || !raw)
                    return;
                ExerciseBikeTelemetry tel;
                if (raw->has_speed)     tel.speed_kmh = raw->speed_kmh;
                if (raw->has_cadence)   tel.cadence_rpm = raw->cadence_rpm;
                if (raw->has_power)     tel.power_w = raw->power_w;
                if (raw->has_avg_power) tel.avg_power_w = raw->avg_power_w;
                self->m_device->onTelemetryReceived(tel);
            },
            [](void* ud, int state, const char* name, const char* detail)
            {
                if (ud)
                    static_cast<ExerciseBikeManager*>(ud)->handleBleState(
                        state, name, detail);
            },
            [](void*, int level, const char* msg)
            {
                if (!msg)
                    return;
                if (level == 0)
                    Log::info("ExerciseBike", "%s", msg);
                else
                    Log::warn("ExerciseBike", "%s", msg);
            },
            this);
    }

    if (!m_ble_handle)
    {
        Log::warn("ExerciseBike", "Failed to initialize btleplug runtime.");
        return false;
    }

    const std::string preferred = UserConfigParams::m_exercise_bike_device;
    const uint32_t timeout =
        static_cast<uint32_t>(scan_timeout_ms > 0 ? scan_timeout_ms : 5000);
    const int debug = UserConfigParams::m_exercise_bike_debug ? 1 : 0;
    return btleplug_ftms_connect_async(
               m_ble_handle, preferred.c_str(), timeout, debug) != 0;
#else
    (void)scan_timeout_ms;
    Log::warn("ExerciseBike", "%s", NO_BLE_SUPPORT_MSG);
    return false;
#endif
}   // connectAsync

// ----------------------------------------------------------------------------
void ExerciseBikeManager::disconnect()
{
    m_sim_active = false;
#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    if (m_ble_handle)
        btleplug_ftms_disconnect(m_ble_handle);
#endif
    if (m_connected.exchange(false) && m_device)
        m_device->onConnectionChanged(false);
}   // disconnect

// ----------------------------------------------------------------------------
void ExerciseBikeManager::update(float dt)
{
    if (!m_sim_active || !m_connected.load() || dt <= 0.0f)
        return;

    m_sim_emit_timer += dt;
    if (m_sim_emit_timer >= 0.25f)
    {
        m_sim_emit_timer = std::fmod(m_sim_emit_timer, 0.25f);
        emitSimulatedTelemetry();
    }
}   // update

// ----------------------------------------------------------------------------
void ExerciseBikeManager::setSimulatedGrade(float grade_pct)
{
    if (!m_connected.load())
        return;

    if (m_sim_active)
    {
        m_sim_grade_pct = std::clamp(grade_pct, -10.0f, 20.0f);
        return;
    }

#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    if (m_ble_handle)
        btleplug_ftms_set_grade(m_ble_handle, grade_pct);
#endif
}   // setSimulatedGrade

// ----------------------------------------------------------------------------
ExerciseBikeDevice* ExerciseBikeManager::getActiveDeviceForPlayer(
    const StateManager::ActivePlayer* player) const
{
    if (!isConnected() || !m_device || !m_device->isBikeConnected())
        return nullptr;

    if (player && player->getDevice() == m_device.get())
        return m_device.get();

    if (RaceManager::get() && RaceManager::get()->getNumLocalPlayers() == 1)
        return m_device.get();

    return nullptr;
}   // getActiveDeviceForPlayer

// ----------------------------------------------------------------------------
ExerciseBikeDevice* ExerciseBikeManager::getActiveDeviceForKart(
    const AbstractKart* kart) const
{
    if (!isConnected() || !m_device || !kart ||
        !kart->getController() || !kart->getController()->isLocalPlayerController())
    {
        return nullptr;
    }

    StateManager* sm = StateManager::get();
    if (!sm)
        return nullptr;

    for (unsigned int i = 0; i < sm->activePlayerCount(); ++i)
    {
        StateManager::ActivePlayer* p = sm->getActivePlayer(i);
        if (p && p->getKart() == kart)
            return getActiveDeviceForPlayer(p);
    }
    return nullptr;
}   // getActiveDeviceForKart

// ----------------------------------------------------------------------------
void ExerciseBikeManager::askUserToConnectBike()
{
#ifndef SERVER_ONLY
#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG
    connectAsync(6000);
    irr::core::stringw msg = _(
        "Scanning for Bluetooth FTMS exercise bikes...\n\n"
        "Wake up your bike by pedaling briefly. Connection will complete "
        "automatically in the background.");
    new MessageDialog(msg);
#else
    new MessageDialog(StringUtils::utf8ToWide(NO_BLE_SUPPORT_MSG));
#endif
#endif
}   // askUserToConnectBike

// ----------------------------------------------------------------------------
void ExerciseBikeManager::unitTesting()
{
    // 1. Telemetry effective-power extraction & speed fallback
    ExerciseBikeTelemetry t;
    assert(t.getEffectivePowerWatts() == 0.0f);
    t.speed_kmh = 24.0f;
    assert(std::fabs(t.getEffectivePowerWatts(600.0f, 48.0f) - 75.0f) < 0.01f);
    t.avg_power_w = 180.0f;
    assert(std::fabs(t.getEffectivePowerWatts() - 180.0f) < 0.01f);
    t.power_w = 240.0f;
    assert(std::fabs(t.getEffectivePowerWatts() - 240.0f) < 0.01f);
    t.power_w = -10.0f;
    assert(t.getEffectivePowerWatts() == 0.0f);

    // 2. Rolling + square-law air resistance speed model
    BikeSpeedModel model(600.0f, 2.0f, 3.5f, 0.55f, 0.90f, 200.0f);
    const float normal_v = 25.0f;

    assert(model.computeSteadyStateSpeed(0.0f, normal_v) == 0.0f);
    const float v_150 = model.computeSteadyStateSpeed(150.0f, normal_v);
    assert(v_150 > normal_v * 0.75f && v_150 < normal_v * 0.85f);
    assert(std::fabs(model.computeSteadyStateSpeed(200.0f, normal_v) - normal_v) < 1e-2f);
    const float v_250 = model.computeSteadyStateSpeed(250.0f, normal_v);
    assert(v_250 > normal_v * 1.12f && v_250 < normal_v * 1.25f);
    assert(std::fabs(model.computeSteadyStateSpeed(600.0f, normal_v) - 50.0f) < 1e-3f);
    assert(std::fabs(model.computeSteadyStateSpeed(900.0f, normal_v) - 50.0f) < 1e-3f);

    model.configure(400.0f, 1.5f, 3.5f, 0.55f, 0.90f, 180.0f);
    assert(std::fabs(model.computeSteadyStateSpeed(180.0f, normal_v) - normal_v) < 1e-2f);
    assert(std::fabs(model.computeSteadyStateSpeed(400.0f, normal_v) - 37.5f) < 1e-3f);

    model.configure(600.0f, 2.0f, 3.0f, 0.55f, 0.90f, 200.0f);
    model.reset();
    float v = 0.0f;
    for (int i = 0; i < 720; ++i)
        v = model.update(600.0f, 1.0f / 60.0f, normal_v);
    assert(v > 48.5f && v <= 50.001f);

    float v_after_coast = v;
    for (int i = 0; i < 600; ++i)
        v_after_coast = model.update(0.0f, 1.0f / 60.0f, normal_v);
    assert(v_after_coast < v * 0.25f);

    // 3. Incline gravity & slope force compensation
    BikeSpeedModel hill_model(600.0f, 2.0f, 3.0f, 0.55f, 0.90f, 200.0f);
    const float v_flat_150 = hill_model.computeSteadyStateSpeed(150.0f, normal_v, 0.0f);
    const float v_up_150   = hill_model.computeSteadyStateSpeed(150.0f, normal_v, 10.0f);
    const float v_up_250   = hill_model.computeSteadyStateSpeed(250.0f, normal_v, 10.0f);
    const float v_up_600   = hill_model.computeSteadyStateSpeed(600.0f, normal_v, 10.0f);
    const float v_down_0   = hill_model.computeSteadyStateSpeed(0.0f,   normal_v, -10.0f);

    assert(v_up_150 < v_flat_150 && v_up_150 > normal_v * 0.68f);
    assert(v_up_250 > normal_v * 1.04f);
    assert(v_up_600 > normal_v * 1.85f);
    assert(v_down_0 > normal_v * 0.50f);

    assert(BikeSpeedModel::computeAdditionalEngineForce(normal_v, normal_v, 0.0f, 350.0f) == 0.0f);
    assert(BikeSpeedModel::computeAdditionalEngineForce(normal_v, normal_v, 0.25f, 350.0f) > 400.0f);

    // 4. Built-in simulation telemetry & incline cadence feedback
    ExerciseBikeManager mgr;
    mgr.startSimulation(250.0f);
    assert(mgr.isConnected() && mgr.getDevice()->isBikeConnected());
    const ExerciseBikeTelemetry snap_flat = mgr.getDevice()->getTelemetrySnapshot();
    assert(snap_flat.power_w && std::fabs(*snap_flat.power_w - 250.0f) < 0.01f);
    mgr.setSimulatedGrade(15.0f);
    mgr.update(0.30f);
    const ExerciseBikeTelemetry snap_hill = mgr.getDevice()->getTelemetrySnapshot();
    assert(snap_hill.cadence_rpm.value_or(0.0f) < snap_flat.cadence_rpm.value_or(0.0f));
    mgr.disconnect();
    assert(!mgr.isConnected() && !mgr.getDevice()->isBikeConnected());
}   // unitTesting
