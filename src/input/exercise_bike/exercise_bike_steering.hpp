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

#ifndef HEADER_EXERCISE_BIKE_STEERING_HPP
#define HEADER_EXERCISE_BIKE_STEERING_HPP

#include "utils/no_copy.hpp"

#include <vector>

class AbstractKart;
class DriveGraph;
class KartControl;
class Vec3;

/**
 * \brief Pluggable steering strategy interface for exercise bike players.
 * \ingroup input
 */
class IExerciseBikeSteering : public NoCopy
{
public:
    virtual ~IExerciseBikeSteering() = default;

    virtual bool isActiveForCurrentMode() const = 0;
    virtual void reset(AbstractKart* kart) = 0;

    virtual void syncManualSteer(AbstractKart* kart, KartControl* controls)
    {
        (void)kart;
        (void)controls;
    }

    virtual bool computeSteering(AbstractKart* kart,
                                 KartControl* controls,
                                 float dt,
                                 bool is_pedaling,
                                 float& out_corner_speed_cap,
                                 bool& out_request_rescue) = 0;
};   // class IExerciseBikeSteering

/**
 * \brief Driveline-following auto-steering for closed-circuit race modes.
 * \ingroup input
 */
class AutoBikeSteering : public IExerciseBikeSteering
{
private:
    const DriveGraph*   m_cached_graph = nullptr;
    const AbstractKart* m_cached_kart = nullptr;
    int                 m_track_node = -1;
    float               m_smoothed_steer = 0.0f;
    float               m_time_stuck = 0.0f;
    bool                m_auto_skidding = false;
    std::vector<int>    m_successor_index;
    std::vector<int>    m_next_node_index;
    std::vector<std::vector<int>> m_all_look_aheads;

    static float normalizeAngle(float angle);
    bool ensureDrivelineCache(const AbstractKart* kart);
    void buildDrivelineCache();
    void updateCurrentTrackNode(AbstractKart* kart);
    Vec3 findTargetPoint(AbstractKart* kart, float& out_turn_angle_diff) const;
    float computeUnclampedSteerRatio(AbstractKart* kart, const Vec3& point) const;

public:
    AutoBikeSteering();

    bool isActiveForCurrentMode() const override;
    void reset(AbstractKart* kart) override;
    void syncManualSteer(AbstractKart* kart, KartControl* controls) override;

    bool computeSteering(AbstractKart* kart,
                         KartControl* controls,
                         float dt,
                         bool is_pedaling,
                         float& out_corner_speed_cap,
                         bool& out_request_rescue) override;
};   // class AutoBikeSteering

#endif // HEADER_EXERCISE_BIKE_STEERING_HPP
