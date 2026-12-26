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
#include "input/exercise_bike/btleplug_bike_backend.hpp"
#include "input/exercise_bike/exercise_bike_backend.hpp"
#include "input/exercise_bike/exercise_bike_device.hpp"
#include "input/exercise_bike/ftms_parser.hpp"
#include "input/exercise_bike/mock_bike_backend.hpp"
#include "karts/abstract_kart.hpp"
#include "karts/controller/controller.hpp"
#include "race/race_manager.hpp"
#include "utils/log.hpp"
#include "utils/string_utils.hpp"
#include "utils/translation.hpp"

#ifndef SERVER_ONLY
#include "states_screens/dialogs/message_dialog.hpp"
#endif

#include <array>
#include <cassert>
#include <cmath>

ExerciseBikeManager* exercise_bike_manager = nullptr;
bool ExerciseBikeManager::m_auto_connect_on_start = false;

// ----------------------------------------------------------------------------
ExerciseBikeManager::ExerciseBikeManager()
    : m_backend(std::make_unique<BtleplugExerciseBikeBackend>()),
      m_device(std::make_unique<ExerciseBikeDevice>())
{
}   // ExerciseBikeManager

// ----------------------------------------------------------------------------
ExerciseBikeManager::~ExerciseBikeManager()
{
    disconnect();
}   // ~ExerciseBikeManager

// ----------------------------------------------------------------------------
void ExerciseBikeManager::configureFromCommandLine()
{
    if (m_device)
        m_device->syncConfig();

    if (UserConfigParams::m_exercise_bike_sim_power >= 0.0f)
    {
        Log::info("ExerciseBike",
                  "Activating MockExerciseBikeBackend at %.1f W.",
                  UserConfigParams::m_exercise_bike_sim_power);
        setBackend(std::make_unique<MockExerciseBikeBackend>(
            UserConfigParams::m_exercise_bike_sim_power));
        connectAsync();
        return;
    }

    if (m_auto_connect_on_start || UserConfigParams::m_exercise_bike_enabled)
        connectAsync();
}   // configureFromCommandLine

// ----------------------------------------------------------------------------
void ExerciseBikeManager::setBackend(
    std::unique_ptr<IExerciseBikeBackend> backend)
{
    disconnect();
    m_backend = std::move(backend);
}   // setBackend

// ----------------------------------------------------------------------------
void ExerciseBikeManager::handleStateChanged(ExerciseBikeConnectionState state,
                                             const std::string& detail)
{
    m_state.store(static_cast<int>(state));

    if (m_device)
    {
        ExerciseBikeDeviceInfo info = m_backend
            ? m_backend->getConnectedDeviceInfo()
            : ExerciseBikeDeviceInfo();
        m_device->onConnectionChanged(state == BIKE_STATE_CONNECTED, info);
    }

    if (state == BIKE_STATE_ERROR)
        Log::warn("ExerciseBike", "%s", detail.c_str());
    else
        Log::info("ExerciseBike", "%s", detail.c_str());
}   // handleStateChanged

// ----------------------------------------------------------------------------
void ExerciseBikeManager::handleTelemetry(const ExerciseBikeTelemetry& telemetry)
{
    if (m_device)
        m_device->onTelemetryReceived(telemetry);
}   // handleTelemetry

// ----------------------------------------------------------------------------
bool ExerciseBikeManager::connectAsync(int scan_timeout_ms)
{
    if (!m_backend || !m_backend->isAvailable())
    {
        handleStateChanged(BIKE_STATE_ERROR,
                           m_backend ? m_backend->getLastError()
                                     : "No exercise bike backend registered.");
        return false;
    }

    const std::string preferred = UserConfigParams::m_exercise_bike_device;
    return m_backend->connect(
        preferred,
        scan_timeout_ms,
        [this](const ExerciseBikeTelemetry& t) { handleTelemetry(t); },
        [this](ExerciseBikeConnectionState s, const std::string& msg)
        {
            handleStateChanged(s, msg);
        });
}   // connectAsync

// ----------------------------------------------------------------------------
void ExerciseBikeManager::disconnect()
{
    if (m_backend)
        m_backend->disconnect();
    handleStateChanged(BIKE_STATE_DISCONNECTED, "Disconnected");
}   // disconnect

// ----------------------------------------------------------------------------
void ExerciseBikeManager::update(float dt)
{
    if (m_backend)
        m_backend->poll(dt);
}   // update

// ----------------------------------------------------------------------------
void ExerciseBikeManager::setSimulatedGrade(float grade_pct)
{
    if (m_backend && isConnected())
        m_backend->setSimulatedGrade(grade_pct);
}   // setSimulatedGrade

// ----------------------------------------------------------------------------
bool ExerciseBikeManager::isBackendAvailable() const
{
    return m_backend && m_backend->isAvailable();
}   // isBackendAvailable

// ----------------------------------------------------------------------------
bool ExerciseBikeManager::isConnected() const
{
    return m_state.load() == static_cast<int>(BIKE_STATE_CONNECTED);
}   // isConnected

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
    if (!isBackendAvailable())
    {
        irr::core::stringw msg = StringUtils::utf8ToWide(
            m_backend ? m_backend->getLastError()
                      : std::string("Exercise bike backend unavailable."));
        new MessageDialog(msg);
        return;
    }

    connectAsync(6000);
    irr::core::stringw msg = _(
        "Scanning for Bluetooth FTMS exercise bikes...\n\n"
        "Wake up your bike by pedaling briefly. Connection will complete "
        "automatically in the background.");
    new MessageDialog(msg);
#endif
}   // askUserToConnectBike

// ----------------------------------------------------------------------------
void ExerciseBikeManager::unitTesting()
{
    // 1. FTMS UUID matching
    assert(FTMSParser::matchesUUID("1826", FTMSParser::UUID_SERVICE_FTMS));
    assert(FTMSParser::matchesUUID("0x1826", FTMSParser::UUID_SERVICE_FTMS));
    assert(FTMSParser::matchesUUID("00001826-0000-1000-8000-00805F9B34FB",
                                   FTMSParser::UUID_SERVICE_FTMS));
    assert(FTMSParser::matchesUUID("00002ad2-0000-1000-8000-00805f9b34fb",
                                   FTMSParser::UUID_CHAR_INDOOR_BIKE_DATA));
    assert(!FTMSParser::matchesUUID("0000180d-0000-1000-8000-00805f9b34fb",
                                    FTMSParser::UUID_SERVICE_FTMS));

    // 2. FTMS 0x2AD2 round-trip encode & parse
    const auto pkt = FTMSParser::encodeIndoorBikeData(32.50f, 85.5f, 12, 240);
    ExerciseBikeTelemetry t;
    assert(FTMSParser::parseIndoorBikeData(pkt, t));
    assert(t.speed_kmh && std::fabs(*t.speed_kmh - 32.50f) < 0.02f);
    assert(t.cadence_rpm && std::fabs(*t.cadence_rpm - 85.5f) < 0.01f);
    assert(t.resistance_level == 12);
    assert(t.power_w == 240);
    assert(std::fabs(t.getEffectivePowerWatts() - 240.0f) < 0.01f);

    // 3. FTMS 0x2AD2 split packet (More Data bit set => speed omitted, trailing HR field)
    constexpr std::array<uint8_t, 5> split_pkt = { 0x41, 0x02, 0xF4, 0x01, 0x9B };
    ExerciseBikeTelemetry t_split;
    assert(FTMSParser::parseIndoorBikeData(split_pkt, t_split));
    assert(!t_split.speed_kmh);
    assert(t_split.power_w == 500);

    t.merge(t_split);
    assert(t.speed_kmh && std::fabs(*t.speed_kmh - 32.50f) < 0.02f);
    assert(t.power_w == 500);

    // 4. Truncated/malformed packets rejected safely
    ExerciseBikeTelemetry t_bad;
    assert(!FTMSParser::parseIndoorBikeData(FTMSParser::ByteView{}, t_bad));
    constexpr std::array<uint8_t, 1> too_short = { 0x00 };
    assert(!FTMSParser::parseIndoorBikeData(too_short, t_bad));
    constexpr std::array<uint8_t, 3> missing_speed = { 0x00, 0x00, 0x10 };
    assert(!FTMSParser::parseIndoorBikeData(missing_speed, t_bad));
    constexpr std::array<uint8_t, 4> truncated_hr = { 0x41, 0x02, 0xF4, 0x01 };
    assert(!FTMSParser::parseIndoorBikeData(truncated_hr, t_bad));

    // 5. Rolling + square-law air resistance speed model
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

    // 6. FTMS Control Point (0x2AD9) encoders & parsers
    const auto req_ctrl = FTMSParser::encodeRequestControl();
    assert(req_ctrl[0] == 0x00);

    const auto sim_up = FTMSParser::encodeIndoorBikeSimulation(5.00f);
    assert(sim_up[0] == 0x11 && sim_up[1] == 0x00 && sim_up[2] == 0x00);
    assert(sim_up[3] == 0xF4 && sim_up[4] == 0x01);
    assert(sim_up[5] == 0x28 && sim_up[6] == 0x33);

    const auto sim_down = FTMSParser::encodeIndoorBikeSimulation(-2.50f);
    assert(sim_down[0] == 0x11 && sim_down[3] == 0x06 && sim_down[4] == 0xFF);

    constexpr std::array<uint8_t, 3> cp_ack = { 0x80, 0x00, 0x01 };
    FTMSParser::FTMSControlPointResponse cp_resp;
    assert(FTMSParser::parseControlPointResponse(cp_ack, cp_resp));
    assert(cp_resp.request_opcode == 0x00 &&
           cp_resp.result_code == FTMSParser::RESULT_SUCCESS);

    constexpr std::array<uint8_t, 8> feat_bytes = {
        0x86, 0x50, 0x00, 0x00, 0x0C, 0x20, 0x00, 0x00
    };
    FTMSParser::FTMSMachineFeatures feats;
    assert(FTMSParser::parseFitnessMachineFeature(feat_bytes, feats));
    assert(feats.supports_resistance_target && feats.supports_indoor_bike_simulation);

    constexpr std::array<uint8_t, 6> range_bytes = { 0x0A, 0x00, 0x40, 0x01, 0x0A, 0x00 };
    FTMSParser::FTMSResistanceRange res_range;
    assert(FTMSParser::parseSupportedResistanceRange(range_bytes, res_range));
    const float res_down = FTMSParser::mapGradeToResistanceLevel(-10.0f, -10.0f, 20.0f, res_range);
    const float res_flat = FTMSParser::mapGradeToResistanceLevel(0.0f, -10.0f, 20.0f, res_range);
    const float res_up   = FTMSParser::mapGradeToResistanceLevel(20.0f, -10.0f, 20.0f, res_range);
    assert(res_down < res_flat && res_flat < res_up);

    // 7. Incline gravity & slope force compensation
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

    // 8. Mock backend end-to-end telemetry & incline resistance test
    MockExerciseBikeBackend mock(250.0f);
    ExerciseBikeTelemetry received;
    bool got_packet = false;
    assert(mock.connect("", 1000,
                        [&](const ExerciseBikeTelemetry& tel)
                        {
                            received = tel;
                            got_packet = true;
                        },
                        IExerciseBikeBackend::StateCallback()));
    assert(got_packet && received.power_w == 250);
    const int16_t flat_res = received.resistance_level.value_or(0);
    mock.setSimulatedGrade(15.0f);
    mock.poll(0.30f);
    assert(received.resistance_level.value_or(0) > flat_res);
    mock.disconnect();
}   // unitTesting
