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

#include "input/exercise_bike/exercise_bike_steering.hpp"

#include "karts/abstract_kart.hpp"
#include "karts/controller/kart_control.hpp"
#include "karts/kart_properties.hpp"
#include "modes/world.hpp"
#include "race/race_manager.hpp"
#include "tracks/drive_graph.hpp"
#include "tracks/drive_node.hpp"
#include "tracks/graph.hpp"
#include "utils/constants.hpp"
#include "utils/vec3.hpp"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr float WRONG_WAY_HEADING_RAD = 1.75f;
    constexpr float WRONG_WAY_SPEED_CAP   = 8.0f;
    constexpr float HAIRPIN_TURN_RAD      = 1.10f;
    constexpr float SKID_STEER_RATIO      = 1.25f;
    constexpr float HAIRPIN_STEER_RATIO   = 1.30f;
    constexpr float STUCK_SPEED_THRESHOLD = 1.5f;
    constexpr float STUCK_RESCUE_TIME_S   = 2.5f;
}   // namespace

// ----------------------------------------------------------------------------
AutoBikeSteering::AutoBikeSteering()
    : m_track_node(Graph::UNKNOWN_SECTOR)
{
}   // AutoBikeSteering

// ----------------------------------------------------------------------------
float AutoBikeSteering::normalizeAngle(float angle)
{
    return std::remainder(angle, 2.0f * static_cast<float>(M_PI));
}   // normalizeAngle

// ----------------------------------------------------------------------------
bool AutoBikeSteering::isActiveForCurrentMode() const
{
    if (!DriveGraph::get() || !RaceManager::get())
        return false;

    const auto minor = RaceManager::get()->getMinorMode();
    return !RaceManager::get()->isBattleMode() &&
           minor != RaceManager::MINOR_MODE_SOCCER &&
           minor != RaceManager::MINOR_MODE_EASTER_EGG &&
           minor != RaceManager::MINOR_MODE_OVERWORLD;
}   // isActiveForCurrentMode

// ----------------------------------------------------------------------------
bool AutoBikeSteering::ensureDrivelineCache(const AbstractKart* kart)
{
    if (m_cached_graph != DriveGraph::get() || m_cached_kart != kart)
    {
        m_cached_kart = kart;
        m_track_node = Graph::UNKNOWN_SECTOR;
        buildDrivelineCache();
    }
    return m_cached_graph != nullptr;
}   // ensureDrivelineCache

// ----------------------------------------------------------------------------
void AutoBikeSteering::buildDrivelineCache()
{
    m_successor_index.clear();
    m_next_node_index.clear();
    m_all_look_aheads.clear();
    m_cached_graph = nullptr;

    DriveGraph* graph = DriveGraph::get();
    if (!graph || graph->getNumNodes() == 0)
        return;

    const unsigned int num_nodes = graph->getNumNodes();
    m_successor_index.resize(num_nodes, 0);
    m_next_node_index.resize(num_nodes, 0);
    std::vector<unsigned int> next;

    for (unsigned int i = 0; i < num_nodes; ++i)
    {
        next.clear();
        graph->getSuccessors(i, next, /*for_ai*/true);
        if (next.empty())
            graph->getSuccessors(i, next, /*for_ai*/false);

        if (next.empty())
        {
            m_next_node_index[i] = static_cast<int>(i);
            continue;
        }

        const unsigned int chosen_node = next[0];
        m_next_node_index[i] = static_cast<int>(chosen_node);

        const DriveNode* dn = graph->getNode(i);
        for (unsigned int s = 0; s < dn->getNumberOfSuccessors(); ++s)
        {
            if (static_cast<unsigned int>(dn->getSuccessor(s)) == chosen_node)
            {
                m_successor_index[i] = static_cast<int>(s);
                break;
            }
        }
    }

    const unsigned int look_ahead = std::min(12u, num_nodes);
    m_all_look_aheads.resize(num_nodes);
    for (unsigned int i = 0; i < num_nodes; ++i)
    {
        std::vector<int> list;
        list.reserve(look_ahead);
        int current = static_cast<int>(i);
        for (unsigned int j = 0; j < look_ahead; ++j)
        {
            current = m_next_node_index[current];
            list.push_back(current);
        }
        m_all_look_aheads[i] = std::move(list);
    }

    m_cached_graph = graph;
}   // buildDrivelineCache

// ----------------------------------------------------------------------------
void AutoBikeSteering::reset(AbstractKart* kart)
{
    m_track_node = Graph::UNKNOWN_SECTOR;
    m_smoothed_steer = 0.0f;
    m_time_stuck = 0.0f;
    m_auto_skidding = false;
    m_cached_graph = nullptr;
    m_cached_kart = kart;

    if (kart && isActiveForCurrentMode() && ensureDrivelineCache(kart))
        updateCurrentTrackNode(kart);
}   // reset

// ----------------------------------------------------------------------------
void AutoBikeSteering::syncManualSteer(AbstractKart* kart,
                                       KartControl* controls)
{
    if (controls)
    {
        m_smoothed_steer = controls->getSteer();
        if (m_auto_skidding)
        {
            controls->setSkidControl(KartControl::SC_NONE);
            m_auto_skidding = false;
        }
    }
    if (kart && isActiveForCurrentMode() && ensureDrivelineCache(kart))
        updateCurrentTrackNode(kart);
}   // syncManualSteer

// ----------------------------------------------------------------------------
void AutoBikeSteering::updateCurrentTrackNode(AbstractKart* kart)
{
    DriveGraph* graph = DriveGraph::get();
    if (!graph || !m_cached_graph)
        return;

    const int old_node = m_track_node;
    if (m_track_node != Graph::UNKNOWN_SECTOR &&
        m_track_node >= 0 &&
        m_track_node < static_cast<int>(m_all_look_aheads.size()))
    {
        graph->findRoadSector(kart->getXYZ(), &m_track_node,
                              &m_all_look_aheads[m_track_node]);
    }
    else
    {
        graph->findRoadSector(kart->getXYZ(), &m_track_node);
    }

    if (m_track_node == Graph::UNKNOWN_SECTOR)
        m_track_node = graph->findOutOfRoadSector(kart->getXYZ());

    if (m_track_node == Graph::UNKNOWN_SECTOR ||
        m_track_node < 0 ||
        m_track_node >= static_cast<int>(m_next_node_index.size()))
    {
        m_track_node = old_node;
    }
}   // updateCurrentTrackNode

// ----------------------------------------------------------------------------
Vec3 AutoBikeSteering::findTargetPoint(AbstractKart* kart,
                                       float& out_turn_angle_diff) const
{
    DriveGraph* graph = DriveGraph::get();
    const DriveNode* current_node = graph->getNode(m_track_node);
    const int immediate_next = m_next_node_index[m_track_node];
    const float start_angle =
        graph->getAngleToNext(m_track_node, m_successor_index[m_track_node]);

    out_turn_angle_diff = 0.0f;

    Vec3 kart_track_coord;
    graph->spatialToTrack(&kart_track_coord, kart->getXYZ(), m_track_node);
    if (std::fabs(kart_track_coord[0]) > 0.42f * current_node->getPathWidth())
    {
        const float next_angle =
            graph->getAngleToNext(immediate_next, m_successor_index[immediate_next]);
        out_turn_angle_diff = normalizeAngle(next_angle - start_angle);
        return graph->getNode(immediate_next)->getCenter();
    }

    const float speed = std::max(0.0f, kart->getSpeed());
    const float max_lookahead_dist = std::clamp(7.0f + speed * 0.80f, 10.0f, 38.0f);
    const float kart_length = std::max(0.5f, kart->getKartLength());
    const float kart_half_width = kart->getKartWidth() * 0.5f;
    const unsigned int max_nodes =
        std::min(16u, static_cast<unsigned int>(m_next_node_index.size()));

    int last_safe_node = immediate_next;
    float accum_dist = 0.0f;
    float max_angle_diff = 0.0f;

    for (unsigned int hop = 0; hop < max_nodes; ++hop)
    {
        const int target_sector = m_next_node_index[last_safe_node];
        const float seg_angle =
            graph->getAngleToNext(target_sector, m_successor_index[target_sector]);
        const float angle_diff = normalizeAngle(seg_angle - start_angle);

        if (std::fabs(angle_diff) > std::fabs(max_angle_diff))
            max_angle_diff = angle_diff;

        if (std::fabs(angle_diff) > 1.0f)
            break;

        const Vec3 chord = graph->getNode(target_sector)->getCenter() - kart->getXYZ();
        const float len = chord.length();
        if (len > max_lookahead_dist + 8.0f)
            break;

        if (len > 0.001f)
        {
            const float step_len = std::max(1.5f, kart_length);
            const Vec3 dir = chord * (1.0f / len);
            const unsigned int steps =
                std::clamp(static_cast<unsigned int>(len / step_len), 3u, 30u);

            bool leaves_road = false;
            Vec3 step_track_coord;
            for (unsigned int i = 2; i < steps; ++i)
            {
                const Vec3 step_coord =
                    kart->getXYZ() + dir * (step_len * static_cast<float>(i));
                graph->spatialToTrack(&step_track_coord, step_coord, last_safe_node);
                if (std::fabs(step_track_coord[0]) + kart_half_width >
                    graph->getNode(last_safe_node)->getPathWidth() * 0.80f)
                {
                    leaves_road = true;
                    break;
                }
            }
            if (leaves_road)
                break;
        }

        accum_dist +=
            graph->getDistanceToNext(last_safe_node, m_successor_index[last_safe_node]);
        last_safe_node = target_sector;

        if (accum_dist >= max_lookahead_dist)
            break;
    }

    out_turn_angle_diff = max_angle_diff;
    return graph->getNode(last_safe_node)->getCenter();
}   // findTargetPoint

// ----------------------------------------------------------------------------
float AutoBikeSteering::computeUnclampedSteerRatio(AbstractKart* kart,
                                                   const Vec3& point) const
{
    const float max_steer = kart->getMaxSteerAngle();
    if (max_steer <= 1e-4f)
        return 0.0f;

    // Kart local coordinates: +X right, +Z forward.
    const Vec3 lc = kart->getTrans().inverse()(point);
    if (std::fabs(lc.getX()) < 1e-4f && lc.getZ() > 0.0f)
        return 0.0f;

    if (lc.getZ() <= 0.1f)
    {
        const float bearing = std::atan2(lc.getX(), std::max(-1.0f, lc.getZ()));
        return (bearing * 2.0f) / max_steer;
    }

    const float chord_sq = lc.getX() * lc.getX() + lc.getZ() * lc.getZ();
    const float radius = chord_sq / (2.0f * lc.getX());
    const float sin_angle =
        std::clamp(kart->getKartProperties()->getWheelBase() / radius, -1.0f, 1.0f);
    return (std::asin(sin_angle) * 2.0f) / max_steer;
}   // computeUnclampedSteerRatio

// ----------------------------------------------------------------------------
bool AutoBikeSteering::computeSteering(AbstractKart* kart,
                                       KartControl* controls,
                                       float dt,
                                       bool is_pedaling,
                                       float& out_corner_speed_cap,
                                       bool& out_request_rescue)
{
    out_corner_speed_cap = -1.0f;
    out_request_rescue = false;

    if (!kart || !controls || !isActiveForCurrentMode())
        return false;

    if (m_cached_graph != DriveGraph::get() || m_cached_kart != kart)
        m_smoothed_steer = controls->getSteer();
    if (!ensureDrivelineCache(kart))
        return false;

    updateCurrentTrackNode(kart);
    if (m_track_node == Graph::UNKNOWN_SECTOR)
        return false;

    DriveGraph* graph = DriveGraph::get();
    const float track_angle =
        graph->getAngleToNext(m_track_node, m_successor_index[m_track_node]);
    const float heading_err = normalizeAngle(track_angle - kart->getHeading());

    float desired_fraction = 0.0f;
    bool request_skid = false;

    if (std::fabs(heading_err) > WRONG_WAY_HEADING_RAD)
    {
        desired_fraction = (heading_err >= 0.0f) ? 1.0f : -1.0f;
        out_corner_speed_cap = WRONG_WAY_SPEED_CAP;
    }
    else
    {
        float turn_angle_diff = 0.0f;
        const Vec3 target_point = findTargetPoint(kart, turn_angle_diff);
        const float steer_ratio = computeUnclampedSteerRatio(kart, target_point);
        desired_fraction = std::clamp(steer_ratio, -1.0f, 1.0f);

        const float normal_v = kart->getKartProperties()->getEngineMaxSpeed();
        if (kart->getSpeed() > normal_v * 0.95f &&
            std::fabs(steer_ratio) > SKID_STEER_RATIO)
        {
            request_skid = true;
        }

        if (std::fabs(steer_ratio) > HAIRPIN_STEER_RATIO &&
            std::fabs(turn_angle_diff) > HAIRPIN_TURN_RAD)
        {
            out_corner_speed_cap = std::max(10.0f, normal_v * 0.92f);
        }
    }

    if (dt > 0.0f)
    {
        const float time_full_steer =
            std::max(0.035f,
                     kart->getTimeFullSteer(std::fabs(m_smoothed_steer)) * 0.50f);
        const float max_change = dt / time_full_steer;
        m_smoothed_steer = std::clamp(desired_fraction,
                                      m_smoothed_steer - max_change,
                                      m_smoothed_steer + max_change);
    }
    else
    {
        m_smoothed_steer = desired_fraction;
    }

    controls->setSteer(m_smoothed_steer);
    if (request_skid)
    {
        controls->setSkidControl(m_smoothed_steer >= 0.0f
            ? KartControl::SC_RIGHT
            : KartControl::SC_LEFT);
        m_auto_skidding = true;
    }
    else if (m_auto_skidding)
    {
        controls->setSkidControl(KartControl::SC_NONE);
        m_auto_skidding = false;
    }

    World* world = World::getWorld();
    if (is_pedaling && world && !world->isStartPhase() &&
        !kart->getKartAnimation() && kart->getSpeed() < STUCK_SPEED_THRESHOLD)
    {
        m_time_stuck += dt;
        if (m_time_stuck > STUCK_RESCUE_TIME_S)
        {
            out_request_rescue = true;
            m_time_stuck = 0.0f;
        }
    }
    else
    {
        m_time_stuck = 0.0f;
    }

    return true;
}   // computeSteering
