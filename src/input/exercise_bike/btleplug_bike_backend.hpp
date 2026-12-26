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

#ifndef HEADER_BTLEPLUG_BIKE_BACKEND_HPP
#define HEADER_BTLEPLUG_BIKE_BACKEND_HPP

#include "input/exercise_bike/exercise_bike_backend.hpp"

#include <memory>

/**
 * \brief Cross-platform Bluetooth Low Energy FTMS backend powered by btleplug
 *        (MIT / Apache-2.0, GPLv3-compatible).
 * \ingroup input
 */
class BtleplugExerciseBikeBackend : public IExerciseBikeBackend
{
private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;

public:
    BtleplugExerciseBikeBackend();
    virtual ~BtleplugExerciseBikeBackend();

    virtual bool isAvailable() const override;

    virtual bool connect(const std::string& preferred_device,
                         int scan_timeout_ms,
                         TelemetryCallback on_telemetry,
                         StateCallback on_state_changed) override;

    virtual void disconnect() override;
    virtual void setSimulatedGrade(float grade_pct) override;

    virtual ExerciseBikeDeviceInfo getConnectedDeviceInfo() const override;
    virtual std::string getLastError() const override;
};   // class BtleplugExerciseBikeBackend

#endif // HEADER_BTLEPLUG_BIKE_BACKEND_HPP
