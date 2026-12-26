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

#include "input/exercise_bike/bike_speed_model.hpp"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr float MIN_POWER_REF_W        = 50.0f;
    constexpr float MIN_SPEED_MULT         = 0.5f;
    constexpr float MAX_SPEED_MULT         = 3.0f;
    constexpr float MIN_INERTIA_TAU_S      = 0.25f;
    constexpr float MAX_GRAVITY_FACTOR     = 5.0f;
    constexpr float MIN_ROLLING_RESISTANCE = 0.05f;
    constexpr float MAX_ROLLING_RESISTANCE = 0.85f;
    constexpr float U_PROPULSION_FLOOR     = 0.06f;
    constexpr float MAX_INTEGRATION_DT     = 0.10f;
}   // namespace

// ----------------------------------------------------------------------------
BikeSpeedModel::BikeSpeedModel(float max_power_w,
                               float max_speed_multiplier,
                               float inertia_tau_s,
                               float uphill_gravity_factor,
                               float downhill_gravity_factor,
                               float norm_power_w)
{
    configure(max_power_w, max_speed_multiplier, inertia_tau_s,
              uphill_gravity_factor, downhill_gravity_factor, norm_power_w);
}   // BikeSpeedModel

// ----------------------------------------------------------------------------
void BikeSpeedModel::configure(float max_power_w,
                               float max_speed_multiplier,
                               float inertia_tau_s,
                               float uphill_gravity_factor,
                               float downhill_gravity_factor,
                               float norm_power_w)
{
    m_max_power_w = std::max(MIN_POWER_REF_W, max_power_w);
    m_max_speed_multiplier =
        std::clamp(max_speed_multiplier, MIN_SPEED_MULT, MAX_SPEED_MULT);
    m_norm_power_w =
        std::clamp(norm_power_w, 10.0f, m_max_power_w * 0.95f);
    m_inertia_tau_s = std::max(MIN_INERTIA_TAU_S, inertia_tau_s);
    m_uphill_gravity_factor =
        std::clamp(uphill_gravity_factor, 0.0f, MAX_GRAVITY_FACTOR);
    m_downhill_gravity_factor =
        std::clamp(downhill_gravity_factor, 0.0f, MAX_GRAVITY_FACTOR);

    // Solve r in p(u) = r * u + (1 - r) * u^3 so u0 = 1 / M requires p0 = P_norm / P_max.
    if (m_max_speed_multiplier > 1.01f)
    {
        const float u0 = 1.0f / m_max_speed_multiplier;
        const float u0_cubed = u0 * u0 * u0;
        const float p0 = m_norm_power_w / m_max_power_w;
        const float r = (p0 - u0_cubed) / (u0 - u0_cubed);
        m_rolling_resistance_ratio =
            std::clamp(r, MIN_ROLLING_RESISTANCE, MAX_ROLLING_RESISTANCE);
    }
    else
    {
        m_rolling_resistance_ratio = MIN_ROLLING_RESISTANCE;
    }
}   // configure

// ----------------------------------------------------------------------------
float BikeSpeedModel::computeResistanceAndGravity(float u, float grade_pct) const
{
    const float grade = std::clamp(grade_pct * 0.01f, -0.30f, 0.30f);
    const float downhill_slope_coeff =
        m_downhill_gravity_factor + m_rolling_resistance_ratio * 10.0f;
    const float g_term = (grade >= 0.0f)
        ? (m_uphill_gravity_factor * grade)
        : (downhill_slope_coeff * grade);

    return m_rolling_resistance_ratio +
           ((1.0f - m_rolling_resistance_ratio) * u * u) +
           g_term;
}   // computeResistanceAndGravity

// ----------------------------------------------------------------------------
float BikeSpeedModel::computeSteadyStateSpeed(float power_w,
                                              float normal_max_speed,
                                              float grade_pct) const
{
    if (normal_max_speed <= 0.0f)
        return 0.0f;

    const float v_max = normal_max_speed * m_max_speed_multiplier;
    const float p_norm = std::clamp(power_w / m_max_power_w, 0.0f, 1.0f);

    const auto net_accel = [&](float u) -> float
    {
        const float prop = (p_norm > 0.0f)
            ? (p_norm / std::max(u, U_PROPULSION_FLOOR))
            : 0.0f;
        return prop - computeResistanceAndGravity(u, grade_pct);
    };

    float lo = 0.0f;
    float hi = 1.0f;
    if (net_accel(lo) <= 0.0f)
        return 0.0f;
    if (net_accel(hi) >= 0.0f)
        return v_max;

    for (int iter = 0; iter < 24; ++iter)
    {
        const float mid = 0.5f * (lo + hi);
        (net_accel(mid) > 0.0f ? lo : hi) = mid;
    }
    return 0.5f * (lo + hi) * v_max;
}   // computeSteadyStateSpeed

// ----------------------------------------------------------------------------
float BikeSpeedModel::update(float power_w,
                             float dt,
                             float normal_max_speed,
                             float grade_pct)
{
    if (normal_max_speed <= 0.0f)
        return 0.0f;

    const float v_max = normal_max_speed * m_max_speed_multiplier;
    if (dt <= 0.0f)
        return m_normalized_speed * v_max;

    const float p_norm = std::clamp(power_w / m_max_power_w, 0.0f, 1.0f);
    const float step_dt = std::min(dt, MAX_INTEGRATION_DT);
    const float prop = (p_norm > 0.0f)
        ? (p_norm / std::max(m_normalized_speed, U_PROPULSION_FLOOR))
        : 0.0f;
    const float du_dt =
        (prop - computeResistanceAndGravity(m_normalized_speed, grade_pct)) /
        m_inertia_tau_s;

    m_normalized_speed = std::clamp(m_normalized_speed + du_dt * step_dt, 0.0f, 1.0f);
    return m_normalized_speed * v_max;
}   // update

// ----------------------------------------------------------------------------
void BikeSpeedModel::syncActualSpeed(float actual_kart_speed,
                                     float normal_max_speed)
{
    if (normal_max_speed <= 0.0f)
        return;

    const float v_max = normal_max_speed * m_max_speed_multiplier;
    const float actual_u = std::clamp(actual_kart_speed / v_max, 0.0f, 1.0f);

    if (actual_u + 0.08f < m_normalized_speed)
        m_normalized_speed = actual_u;
}   // syncActualSpeed

// ----------------------------------------------------------------------------
float BikeSpeedModel::computeAdditionalEngineForce(float target_speed,
                                                   float normal_max_speed,
                                                   float raw_uphill_sin_theta,
                                                   float kart_mass)
{
    if (target_speed <= 0.25f || normal_max_speed <= 0.0f)
        return 0.0f;

    float extra_force = 0.0f;

    if (target_speed > normal_max_speed)
    {
        const float normal_friction =
            normal_max_speed * std::sqrt(normal_max_speed) * 5.0f;
        const float target_friction =
            target_speed * std::sqrt(target_speed) * 5.0f;
        extra_force += std::max(0.0f, target_friction - normal_friction) + 250.0f;
    }

    if (raw_uphill_sin_theta > 0.01f && kart_mass > 0.0f)
    {
        extra_force += kart_mass * 9.81f * std::min(0.75f, raw_uphill_sin_theta) * 0.60f;
    }

    return extra_force;
}   // computeAdditionalEngineForce
