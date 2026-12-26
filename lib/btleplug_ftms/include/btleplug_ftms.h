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

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct BtleplugBikeHandle BtleplugBikeHandle;

/** Fired on the Tokio worker thread when an FTMS notification or indication arrives. */
typedef void (*BtleplugNotifyFn)(void* userdata,
                                 uint16_t char_short_uuid,
                                 const uint8_t* data,
                                 size_t len);

/** Log / error callback (level: 0 = info, 1 = warn, 2 = connection error). */
typedef void (*BtleplugLogFn)(void* userdata,
                              int level,
                              const char* msg);

/** Fired synchronously during btleplug_ftms_scan_and_connect when GATT setup succeeds. */
typedef void (*BtleplugConnectedFn)(void* userdata,
                                    const char* name,
                                    const char* address,
                                    uint8_t has_control_point,
                                    const uint8_t* feature_data,
                                    size_t feature_len,
                                    const uint8_t* range_data,
                                    size_t range_len);

BtleplugBikeHandle* btleplug_ftms_create(BtleplugNotifyFn on_notify,
                                         BtleplugLogFn on_log,
                                         void* userdata);

void btleplug_ftms_destroy(BtleplugBikeHandle* handle);

/** Scans for FTMS exercise bikes, connects to the highest-scoring candidate,
 *  reads optional 0x2ACC & 0x2AD6 characteristics, and subscribes to 0x2AD2
 *  and (if present) 0x2AD9. Returns 1 on success, 0 on failure/cancellation. */
int btleplug_ftms_scan_and_connect(BtleplugBikeHandle* handle,
                                   const char* preferred_filter,
                                   uint32_t scan_timeout_ms,
                                   const volatile uint8_t* cancel_flag,
                                   BtleplugConnectedFn on_connected);

/** Writes a command packet to FTMS Control Point (0x2AD9). Returns 1 on success. */
int btleplug_ftms_write_control_point(BtleplugBikeHandle* handle,
                                      const uint8_t* data,
                                      size_t len);

/** Returns 1 if currently connected to a peripheral, 0 otherwise. */
int btleplug_ftms_is_connected(BtleplugBikeHandle* handle);

/** Stops notifications, unsubscribes, and disconnects from any active bike. */
void btleplug_ftms_disconnect(BtleplugBikeHandle* handle);

#ifdef __cplusplus
}
#endif

#endif // HEADER_BTLEPLUG_FTMS_H
