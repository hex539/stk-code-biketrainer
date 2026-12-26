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

#ifndef HEADER_BIKE_SPEED_MODEL_HPP
#define HEADER_BIKE_SPEED_MODEL_HPP

/**
 * \brief Maps exercise bike power and track slope to target kart speed.
 *
 * Flat-road steady-state power combines linear rolling resistance and
 * square-law aerodynamic drag:
 *   F_resist(v) = c_r + c_d * v^2  =>  P_flat(v) = c_r * v + c_d * v^3
 *
 * The coefficients are solved from two configurable power anchors:
 *   - norm_power_w -> normal_max_speed
 *   - max_power_w  -> max_speed_multiplier * normal_max_speed
 *
 * Normalized speed u = v / v_max in [0, 1] evolves as a first-order physical
 * system with time constant inertia_tau_s and asymmetric slope gravity.
 *
 * \ingroup input
 */
class BikeSpeedModel
{
private:
    float m_max_power_w = 600.0f;
    float m_norm_power_w = 200.0f;
    float m_max_speed_multiplier = 2.0f;
    float m_rolling_resistance_ratio = 5.0f / 9.0f;
    float m_inertia_tau_s = 3.5f;
    float m_uphill_gravity_factor = 0.55f;
    float m_downhill_gravity_factor = 0.90f;
    float m_normalized_speed = 0.0f;

    float computeResistanceAndGravity(float u, float grade_pct) const;

public:
    explicit BikeSpeedModel(float max_power_w = 600.0f,
                            float max_speed_multiplier = 2.0f,
                            float inertia_tau_s = 3.5f,
                            float uphill_gravity_factor = 0.55f,
                            float downhill_gravity_factor = 0.90f,
                            float norm_power_w = 200.0f);

    void reset() { m_normalized_speed = 0.0f; }

    void configure(float max_power_w,
                   float max_speed_multiplier,
                   float inertia_tau_s,
                   float uphill_gravity_factor = 0.55f,
                   float downhill_gravity_factor = 0.90f,
                   float norm_power_w = 200.0f);

    float getMaxPowerWatts() const { return m_max_power_w; }

    float computeSteadyStateSpeed(float power_w,
                                  float normal_max_speed,
                                  float grade_pct = 0.0f) const;

    float update(float power_w,
                 float dt,
                 float normal_max_speed,
                 float grade_pct = 0.0f);

    /** Pulls simulated speed down when the kart loses speed to a collision. */
    void syncActualSpeed(float actual_kart_speed, float normal_max_speed);

    /** Extra wheel force needed to overcome STK air friction above normal max
     *  speed and Bullet rigid-body slope gravity on uphill ramps. */
    static float computeAdditionalEngineForce(float target_speed,
                                              float normal_max_speed,
                                              float raw_uphill_sin_theta = 0.0f,
                                              float kart_mass = 350.0f);
};   // class BikeSpeedModel

#endif // HEADER_BIKE_SPEED_MODEL_HPP
