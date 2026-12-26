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

#ifndef HEADER_BTLEPLUG_FTMS_H
#define HEADER_BTLEPLUG_FTMS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct BtleplugBikeHandle BtleplugBikeHandle;

enum BtleplugBikeState
{
    BTLEPLUG_STATE_DISCONNECTED = 0,
    BTLEPLUG_STATE_SCANNING     = 1,
    BTLEPLUG_STATE_CONNECTING   = 2,
    BTLEPLUG_STATE_CONNECTED    = 3,
    BTLEPLUG_STATE_ERROR        = 4
};

/** Decoded FTMS Indoor Bike Data (0x2AD2) telemetry snapshot. */
typedef struct BtleplugBikeTelemetry
{
    float   speed_kmh;
    float   cadence_rpm;
    float   power_w;
    float   avg_power_w;
    uint8_t has_speed;
    uint8_t has_cadence;
    uint8_t has_power;
    uint8_t has_avg_power;
} BtleplugBikeTelemetry;

typedef void (*BtleplugTelemetryFn)(void* userdata,
                                    const BtleplugBikeTelemetry* telemetry);

typedef void (*BtleplugStateFn)(void* userdata,
                                int state,
                                const char* device_name,
                                const char* detail);

typedef void (*BtleplugLogFn)(void* userdata,
                              int level,
                              const char* msg);

BtleplugBikeHandle* btleplug_ftms_create(BtleplugTelemetryFn on_telemetry,
                                         BtleplugStateFn on_state,
                                         BtleplugLogFn on_log,
                                         void* userdata);

void btleplug_ftms_destroy(BtleplugBikeHandle* handle);

int btleplug_ftms_connect_async(BtleplugBikeHandle* handle,
                                const char* preferred_filter,
                                uint32_t scan_timeout_ms,
                                int debug_logging);

void btleplug_ftms_set_grade(BtleplugBikeHandle* handle, float grade_pct);

void btleplug_ftms_disconnect(BtleplugBikeHandle* handle);

#ifdef __cplusplus
}
#endif

#endif // HEADER_BTLEPLUG_FTMS_H
