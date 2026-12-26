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

#include "input/exercise_bike/exercise_bike_device.hpp"

#include "config/stk_config.hpp"
#include "config/user_config.hpp"
#include "input/exercise_bike/exercise_bike_manager.hpp"
#include "input/exercise_bike/exercise_bike_steering.hpp"
#include "karts/abstract_kart.hpp"
#include "karts/controller/kart_control.hpp"
#include "karts/kart_properties.hpp"
#include "karts/rescue_animation.hpp"
#include "modes/world.hpp"
#include "utils/time.hpp"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr uint64_t TELEMETRY_STALE_TIMEOUT_MS = 3000;
    constexpr float    DEFAULT_MAX_SPEED_MULT     = 2.0f;
    constexpr float    DEFAULT_INERTIA_TAU_S      = 3.5f;
    constexpr float    DEFAULT_UPHILL_GRAVITY     = 0.55f;
    constexpr float    DEFAULT_DOWNHILL_GRAVITY   = 0.90f;
    constexpr float    GRADE_SCALE                = 0.45f;
    constexpr float    MIN_GRADE_PCT              = -10.0f;
    constexpr float    MAX_GRADE_PCT              = 20.0f;
    constexpr float    GRADE_SMOOTH_TAU_S         = 0.45f;
    constexpr float    GRADE_FORWARD_STEP_PCT     = 0.25f;
}   // namespace

// ----------------------------------------------------------------------------
ExerciseBikeDevice::ExerciseBikeDevice()
    : m_speed_model(600.0f, DEFAULT_MAX_SPEED_MULT, DEFAULT_INERTIA_TAU_S,
                    DEFAULT_UPHILL_GRAVITY, DEFAULT_DOWNHILL_GRAVITY, 200.0f),
      m_steering(std::make_unique<AutoBikeSteering>())
{
    m_type = DT_EXERCISE_BIKE;
    m_connected = false;
    m_name = "Exercise Bike (FTMS)";
    syncConfig();
}   // ExerciseBikeDevice

// ----------------------------------------------------------------------------
ExerciseBikeDevice::~ExerciseBikeDevice() = default;

// ----------------------------------------------------------------------------
bool ExerciseBikeDevice::processAndMapInput(Input::InputType, const int,
                                            InputManager::InputDriverMode,
                                            PlayerAction*, int*)
{
    return false;
}   // processAndMapInput

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::onTelemetryReceived(const ExerciseBikeTelemetry& telemetry)
{
    std::lock_guard<std::mutex> lock(m_telemetry_mutex);
    m_telemetry = telemetry;
    m_last_packet_ms = StkTime::getMonoTimeMs();
    m_has_telemetry = true;
}   // onTelemetryReceived

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::onConnectionChanged(bool connected,
                                             const ExerciseBikeDeviceInfo& info)
{
    std::lock_guard<std::mutex> lock(m_telemetry_mutex);
    m_connected = connected;
    m_connected_atomic.store(connected);
    m_device_info = info;
    if (connected)
    {
        m_name = info.name.empty() ? "Exercise Bike (FTMS)" : info.name;
    }
    else
    {
        m_telemetry = ExerciseBikeTelemetry();
        m_last_packet_ms = 0;
        m_has_telemetry = false;
        m_last_power_w.store(0.0f);
        m_last_cadence_rpm.store(-1.0f);
        m_smoothed_grade_pct.store(0.0f);
        m_last_forwarded_grade_pct = 0.0f;
        m_speed_model.reset();
    }
}   // onConnectionChanged

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::setSteeringStrategy(
    std::unique_ptr<IExerciseBikeSteering> strategy)
{
    m_steering = std::move(strategy);
}   // setSteeringStrategy

// ----------------------------------------------------------------------------
bool ExerciseBikeDevice::isAutoSteerActiveForCurrentMode() const
{
    return isBikeConnected() &&
           m_auto_steer_enabled &&
           m_steering != nullptr &&
           m_steering->isActiveForCurrentMode();
}   // isAutoSteerActiveForCurrentMode

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::syncConfig()
{
    m_speed_model.configure(
        static_cast<float>(UserConfigParams::m_exercise_bike_max_power),
        DEFAULT_MAX_SPEED_MULT,
        DEFAULT_INERTIA_TAU_S,
        DEFAULT_UPHILL_GRAVITY,
        DEFAULT_DOWNHILL_GRAVITY,
        static_cast<float>(UserConfigParams::m_exercise_bike_norm_power));
    m_auto_steer_enabled =
        static_cast<bool>(UserConfigParams::m_exercise_bike_auto_steer);
    m_incline_enabled =
        static_cast<bool>(UserConfigParams::m_exercise_bike_incline_enabled);
}   // syncConfig

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::resetForRace(AbstractKart* kart)
{
    syncConfig();
    m_speed_model.reset();
    m_smoothed_grade_pct.store(0.0f);
    m_last_forwarded_grade_pct = 0.0f;
    if (exercise_bike_manager)
        exercise_bike_manager->setSimulatedGrade(0.0f);
    if (m_steering)
        m_steering->reset(kart);
}   // resetForRace

// ----------------------------------------------------------------------------
ExerciseBikeTelemetry ExerciseBikeDevice::getTelemetrySnapshot() const
{
    std::lock_guard<std::mutex> lock(m_telemetry_mutex);
    if (!m_has_telemetry)
        return ExerciseBikeTelemetry();

    ExerciseBikeTelemetry copy = m_telemetry;
    const uint64_t now_ms = StkTime::getMonoTimeMs();
    if (now_ms > m_last_packet_ms &&
        (now_ms - m_last_packet_ms) > TELEMETRY_STALE_TIMEOUT_MS)
    {
        copy.power_w = 0;
        copy.avg_power_w = 0;
        copy.speed_kmh = 0.0f;
        if (copy.cadence_rpm)
            copy.cadence_rpm = 0.0f;
    }
    return copy;
}   // getTelemetrySnapshot

// ----------------------------------------------------------------------------
void ExerciseBikeDevice::updateKart(AbstractKart* kart,
                                    KartControl* controls,
                                    int ticks,
                                    bool has_manual_steer)
{
    if (!kart || !controls)
        return;

    if (!isBikeConnected())
    {
        kart->clearExerciseBikeSpeed();
        return;
    }

    const float dt = stk_config->ticks2Time(ticks);
    const ExerciseBikeTelemetry telemetry = getTelemetrySnapshot();
    const float power_w =
        telemetry.getEffectivePowerWatts(m_speed_model.getMaxPowerWatts());
    m_last_power_w.store(power_w);
    m_last_cadence_rpm.store(telemetry.cadence_rpm.value_or(-1.0f));

    World* world = World::getWorld();
    if (world && world->isStartPhase())
    {
        m_speed_model.reset();
        m_smoothed_grade_pct.store(0.0f);
        if (m_last_forwarded_grade_pct != 0.0f)
        {
            m_last_forwarded_grade_pct = 0.0f;
            if (exercise_bike_manager)
                exercise_bike_manager->setSimulatedGrade(0.0f);
        }
        controls->setAccel(0.0f);
        controls->setBrake(false);
        kart->clearExerciseBikeSpeed();
        return;
    }

    const float normal_max_speed =
        kart->getKartProperties()->getEngineMaxSpeed();
    const float kart_mass = kart->getKartProperties()->getMass();

    // TerrainInfo::getTerrainPitch returns negative radians uphill, positive downhill.
    float target_grade_pct = 0.0f;
    float raw_uphill_sin = 0.0f;
    if (m_incline_enabled && kart->isOnGround() && !kart->getKartAnimation())
    {
        const float uphill_rad =
            std::clamp(-kart->getTerrainPitch(kart->getHeading()), -1.05f, 1.05f);
        raw_uphill_sin = std::max(0.0f, std::sin(uphill_rad));
        target_grade_pct = std::clamp(
            std::tan(uphill_rad) * 100.0f * GRADE_SCALE,
            MIN_GRADE_PCT, MAX_GRADE_PCT);
    }

    float smoothed_grade = m_smoothed_grade_pct.load();
    if (dt > 0.0f)
    {
        const float alpha = 1.0f - std::exp(-dt / GRADE_SMOOTH_TAU_S);
        smoothed_grade += alpha * (target_grade_pct - smoothed_grade);
        if (std::fabs(smoothed_grade) < 0.05f && std::fabs(target_grade_pct) < 0.05f)
            smoothed_grade = 0.0f;
        m_smoothed_grade_pct.store(smoothed_grade);
    }

    const float effective_grade = m_incline_enabled ? smoothed_grade : 0.0f;
    if (exercise_bike_manager &&
        (std::fabs(effective_grade - m_last_forwarded_grade_pct) >= GRADE_FORWARD_STEP_PCT ||
         (effective_grade == 0.0f && m_last_forwarded_grade_pct != 0.0f)))
    {
        m_last_forwarded_grade_pct = effective_grade;
        exercise_bike_manager->setSimulatedGrade(effective_grade);
    }

    if (kart->isOnGround() && !kart->getKartAnimation())
        m_speed_model.syncActualSpeed(kart->getSpeed(), normal_max_speed);

    float target_speed =
        m_speed_model.update(power_w, dt, normal_max_speed, effective_grade);

    if (m_auto_steer_enabled && m_steering)
    {
        if (has_manual_steer)
        {
            m_steering->syncManualSteer(kart, controls);
        }
        else
        {
            float corner_speed_cap = -1.0f;
            bool request_rescue = false;
            m_steering->computeSteering(kart, controls, dt,
                                        power_w > 5.0f,
                                        corner_speed_cap, request_rescue);
            if (corner_speed_cap > 0.0f && target_speed > corner_speed_cap)
                target_speed = corner_speed_cap;
            if (request_rescue && !kart->getKartAnimation())
                RescueAnimation::create(kart);
        }
    }

    const float add_engine_force =
        BikeSpeedModel::computeAdditionalEngineForce(
            target_speed, normal_max_speed, raw_uphill_sin, kart_mass);
    kart->setExerciseBikeSpeed(target_speed, add_engine_force);

    const bool should_accelerate =
        target_speed > 0.25f &&
        ((power_w > 1.0f && kart->getSpeed() <= target_speed + 0.25f) ||
         (kart->getSpeed() + 0.25f < target_speed));

    controls->setBrake(false);
    controls->setAccel(should_accelerate ? 1.0f : 0.0f);
}   // updateKart
