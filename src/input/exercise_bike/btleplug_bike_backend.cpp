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

#include "input/exercise_bike/btleplug_bike_backend.hpp"

#include "config/user_config.hpp"
#include "utils/log.hpp"
#include "utils/time.hpp"

#ifdef ENABLE_EXERCISE_BIKE_BTLEPLUG

#include "btleplug_ftms.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace
{
    constexpr float    FALLBACK_MIN_GRADE_PCT     = -10.0f;
    constexpr float    FALLBACK_MAX_GRADE_PCT     = 20.0f;
    constexpr float    GRADE_SEND_STEP_PCT        = 0.40f;
    constexpr uint64_t MIN_GRADE_SEND_INTERVAL_MS = 450;
}   // namespace

struct BtleplugExerciseBikeBackend::Impl
{
    mutable std::mutex m_mutex;
    std::atomic<ExerciseBikeConnectionState> m_state{BIKE_STATE_DISCONNECTED};
    std::atomic<bool> m_cancel_requested{false};
    volatile uint8_t m_ffi_cancel_flag = 0;
    std::thread m_worker;

    BtleplugBikeHandle* m_handle = nullptr;

    FTMSParser::FTMSMachineFeatures m_machine_features;
    bool m_has_machine_features = false;
    FTMSParser::FTMSResistanceRange m_resistance_range;
    std::atomic<bool> m_supports_incline_control{false};

    std::mutex m_cp_mutex;
    std::condition_variable m_cp_cv;
    uint64_t m_cp_response_seq = 0;
    FTMSParser::FTMSControlPointResponse m_cp_last_response;
    float m_desired_grade_pct = 0.0f;
    bool m_grade_dirty = false;

    ExerciseBikeDeviceInfo m_connected_info;
    ExerciseBikeTelemetry m_merged_telemetry;
    std::string m_last_error;

    TelemetryCallback m_on_telemetry;
    StateCallback m_on_state_changed;

    Impl() = default;

    ~Impl()
    {
        requestCancel();
        joinWorker();
        if (m_handle)
        {
            btleplug_ftms_destroy(m_handle);
            m_handle = nullptr;
        }
    }

    bool ensureHandle()
    {
        if (!m_handle)
            m_handle = btleplug_ftms_create(&Impl::onNotifyThunk, &Impl::onLogThunk, this);
        return m_handle != nullptr;
    }

    void requestCancel()
    {
        m_ffi_cancel_flag = 1;
        m_cancel_requested.store(true);
        m_cp_cv.notify_all();
    }

    void clearCancel()
    {
        m_ffi_cancel_flag = 0;
        m_cancel_requested.store(false);
    }

    void joinWorker()
    {
        if (m_worker.joinable())
            m_worker.join();
    }

    void setState(ExerciseBikeConnectionState new_state, const std::string& detail)
    {
        StateCallback cb;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_state.store(new_state);
            if (new_state == BIKE_STATE_ERROR)
                m_last_error = detail;
            cb = m_on_state_changed;
        }
        if (cb)
            cb(new_state, detail);
    }

    static void onLogThunk(void* userdata, int level, const char* msg)
    {
        if (!msg)
            return;
        if (level == 0)
        {
            Log::info("ExerciseBike", "%s", msg);
        }
        else if (level == 1)
        {
            Log::warn("ExerciseBike", "%s", msg);
        }
        else if (userdata)
        {
            auto* self = static_cast<Impl*>(userdata);
            std::lock_guard<std::mutex> lock(self->m_mutex);
            self->m_last_error = msg;
        }
    }

    static void onConnectedThunk(void* userdata,
                                 const char* name,
                                 const char* address,
                                 uint8_t has_control_point,
                                 const uint8_t* feature_data,
                                 size_t feature_len,
                                 const uint8_t* range_data,
                                 size_t range_len)
    {
        if (!userdata)
            return;
        static_cast<Impl*>(userdata)->handleConnected(
            name ? name : "",
            address ? address : "",
            has_control_point != 0,
            FTMSParser::ByteView(feature_data, feature_data ? feature_len : 0),
            FTMSParser::ByteView(range_data, range_data ? range_len : 0));
    }

    void handleConnected(const std::string& name,
                         const std::string& address,
                         bool has_cp,
                         FTMSParser::ByteView feature_bytes,
                         FTMSParser::ByteView range_bytes)
    {
        m_machine_features = FTMSParser::FTMSMachineFeatures();
        m_has_machine_features =
            FTMSParser::parseFitnessMachineFeature(feature_bytes, m_machine_features);

        m_resistance_range = FTMSParser::FTMSResistanceRange();
        FTMSParser::parseSupportedResistanceRange(range_bytes, m_resistance_range);

        ExerciseBikeDeviceInfo info;
        info.name = name;
        info.address = address;
        info.id = info.address.empty() ? info.name : info.address;
        info.has_ftms_service = true;

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_connected_info = info;
        }
        m_supports_incline_control.store(has_cp);
    }

    static void onNotifyThunk(void* userdata,
                              uint16_t char_short_uuid,
                              const uint8_t* data,
                              size_t len)
    {
        if (!userdata || !data || len == 0)
            return;
        static_cast<Impl*>(userdata)->handleNotification(
            char_short_uuid, FTMSParser::ByteView(data, len));
    }

    void handleNotification(uint16_t char_short_uuid, FTMSParser::ByteView payload)
    {
        if (char_short_uuid == FTMSParser::UUID_CHAR_INDOOR_BIKE_DATA)
        {
            ExerciseBikeTelemetry delta;
            if (!FTMSParser::parseIndoorBikeData(payload, delta))
                return;

            ExerciseBikeTelemetry snapshot;
            TelemetryCallback cb;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_merged_telemetry.merge(delta);
                snapshot = m_merged_telemetry;
                cb = m_on_telemetry;
            }

            if (UserConfigParams::m_exercise_bike_debug)
            {
                Log::info("ExerciseBike",
                          "FTMS 0x2AD2: power=%dW cadence=%.1frpm speed=%.2fkm/h res=%d",
                          snapshot.power_w.value_or(0),
                          snapshot.cadence_rpm.value_or(0.0f),
                          snapshot.speed_kmh.value_or(0.0f),
                          snapshot.resistance_level.value_or(0));
            }
            if (cb)
                cb(snapshot);
        }
        else if (char_short_uuid == FTMSParser::UUID_CHAR_CONTROL_POINT)
        {
            FTMSParser::FTMSControlPointResponse resp;
            if (!FTMSParser::parseControlPointResponse(payload, resp))
                return;

            if (UserConfigParams::m_exercise_bike_debug)
            {
                Log::info("ExerciseBike",
                          "FTMS 0x2AD9 indication: op=0x%02x res=0x%02x",
                          resp.request_opcode, resp.result_code);
            }
            {
                std::lock_guard<std::mutex> cp_lock(m_cp_mutex);
                m_cp_last_response = resp;
                ++m_cp_response_seq;
            }
            m_cp_cv.notify_all();
        }
    }

    bool sendControlPointAndWait(FTMSParser::ByteView payload,
                                 uint8_t expected_opcode,
                                 int timeout_ms,
                                 uint8_t& out_result)
    {
        out_result = 0;
        uint64_t seq_before = 0;
        {
            std::lock_guard<std::mutex> cp_lock(m_cp_mutex);
            seq_before = m_cp_response_seq;
        }

        if (!btleplug_ftms_write_control_point(m_handle, payload.data(), payload.size()))
            return false;

        std::unique_lock<std::mutex> cp_lock(m_cp_mutex);
        const bool got = m_cp_cv.wait_for(
            cp_lock, std::chrono::milliseconds(timeout_ms),
            [&]()
            {
                return m_cancel_requested.load() ||
                       m_state.load() != BIKE_STATE_CONNECTED ||
                       (m_cp_response_seq != seq_before &&
                        m_cp_last_response.request_opcode == expected_opcode);
            });

        if (!got || m_cancel_requested.load() || m_state.load() != BIKE_STATE_CONNECTED)
            return false;

        out_result = m_cp_last_response.result_code;
        return true;
    }

    bool performControlHandshake()
    {
        uint8_t res = 0;
        if (!sendControlPointAndWait(FTMSParser::encodeRequestControl(),
                FTMSParser::OPCODE_REQUEST_CONTROL, 2500, res) ||
            res != FTMSParser::RESULT_SUCCESS)
        {
            return false;
        }
        sendControlPointAndWait(FTMSParser::encodeStartOrResume(),
            FTMSParser::OPCODE_START_OR_RESUME, 1500, res);
        return true;
    }

    void workerMain(const std::string& preferred_device, int scan_timeout_ms)
    {
        if (!ensureHandle())
        {
            setState(BIKE_STATE_ERROR, "Failed to initialize btleplug runtime.");
            return;
        }

        setState(BIKE_STATE_SCANNING, "Scanning for FTMS exercise bikes...");

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_merged_telemetry = ExerciseBikeTelemetry();
            m_supports_incline_control.store(false);
        }
        {
            std::lock_guard<std::mutex> cp_lock(m_cp_mutex);
            m_desired_grade_pct = 0.0f;
            m_grade_dirty = false;
            m_cp_response_seq = 0;
        }

        const int ok = btleplug_ftms_scan_and_connect(
            m_handle,
            preferred_device.c_str(),
            static_cast<uint32_t>(scan_timeout_ms > 0 ? scan_timeout_ms : 5000),
            &m_ffi_cancel_flag,
            &Impl::onConnectedThunk);

        if (!ok)
        {
            if (m_cancel_requested.load())
            {
                setState(BIKE_STATE_DISCONNECTED, "Connection cancelled.");
            }
            else
            {
                std::string err;
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    err = m_last_error.empty() ? "BLE connection failed." : m_last_error;
                }
                setState(BIKE_STATE_ERROR, err);
            }
            return;
        }

        ExerciseBikeDeviceInfo info;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            info = m_connected_info;
        }
        const std::string display = info.name.empty() ? info.address : info.name;
        Log::info("ExerciseBike", "Connected to FTMS bike '%s' [%s] via btleplug.",
                  info.name.c_str(), info.address.c_str());
        setState(BIKE_STATE_CONNECTED, "Connected to " + display);

        connectionAndControlLoop(m_supports_incline_control.load());
    }

    void connectionAndControlLoop(bool has_cp)
    {
        bool has_control = has_cp ? performControlHandshake() : false;
        bool use_sim_0x11 = !(m_has_machine_features &&
                              m_machine_features.target_setting_features != 0 &&
                              !m_machine_features.supports_indoor_bike_simulation &&
                              m_machine_features.supports_resistance_target);
        bool use_sint16_0x04 = false;
        float last_sent_grade = 0.0f;
        uint64_t last_send_ms = 0;

        const auto write_resistance = [&](float level, uint8_t& out_res) -> bool
        {
            if (use_sint16_0x04)
            {
                return sendControlPointAndWait(
                    FTMSParser::encodeSetTargetResistanceSInt16(level),
                    FTMSParser::OPCODE_SET_TARGET_RESISTANCE, 1500, out_res);
            }
            return sendControlPointAndWait(
                FTMSParser::encodeSetTargetResistance(level),
                FTMSParser::OPCODE_SET_TARGET_RESISTANCE, 1500, out_res);
        };

        const auto send_grade = [&](float grade_pct) -> bool
        {
            if (!has_control && !(has_control = performControlHandshake()))
                return false;

            uint8_t res = 0;
            if (use_sim_0x11)
            {
                const bool ack = sendControlPointAndWait(
                    FTMSParser::encodeIndoorBikeSimulation(grade_pct),
                    FTMSParser::OPCODE_SET_INDOOR_BIKE_SIMULATION, 1500, res);
                if (ack && res == FTMSParser::RESULT_SUCCESS)
                    return true;
                if (ack && res == FTMSParser::RESULT_CONTROL_NOT_PERMITTED)
                {
                    has_control = false;
                    return false;
                }
                if (ack && res == FTMSParser::RESULT_OP_CODE_NOT_SUPPORTED)
                    use_sim_0x11 = false;
            }

            if (!use_sim_0x11)
            {
                const float level = FTMSParser::mapGradeToResistanceLevel(
                    grade_pct, FALLBACK_MIN_GRADE_PCT, FALLBACK_MAX_GRADE_PCT,
                    m_resistance_range);

                bool ack = write_resistance(level, res);
                if (ack && res == FTMSParser::RESULT_INVALID_PARAMETER && !use_sint16_0x04)
                {
                    use_sint16_0x04 = true;
                    ack = write_resistance(level, res);
                }
                if (ack && res == FTMSParser::RESULT_CONTROL_NOT_PERMITTED)
                {
                    has_control = false;
                    return false;
                }
                return ack && res == FTMSParser::RESULT_SUCCESS;
            }
            return false;
        };

        while (!m_cancel_requested.load() && m_state.load() == BIKE_STATE_CONNECTED)
        {
            float target_grade = 0.0f;
            bool should_send = false;
            {
                std::unique_lock<std::mutex> cp_lock(m_cp_mutex);
                if (!m_grade_dirty || !has_cp)
                {
                    m_cp_cv.wait_for(cp_lock, std::chrono::milliseconds(500), [&]()
                    {
                        return m_cancel_requested.load() ||
                               m_state.load() != BIKE_STATE_CONNECTED ||
                               (has_cp && m_grade_dirty);
                    });
                }
                if (m_cancel_requested.load() || m_state.load() != BIKE_STATE_CONNECTED)
                    break;

                if (has_cp && m_grade_dirty)
                {
                    target_grade = m_desired_grade_pct;
                    m_grade_dirty = false;
                    const bool returned_flat =
                        (target_grade == 0.0f && last_sent_grade != 0.0f);
                    should_send = returned_flat ||
                        (std::fabs(target_grade - last_sent_grade) >= GRADE_SEND_STEP_PCT);
                }
            }

            if (!btleplug_ftms_is_connected(m_handle))
            {
                Log::warn("ExerciseBike", "Exercise bike disconnected.");
                m_supports_incline_control.store(false);
                setState(BIKE_STATE_DISCONNECTED, "Bike disconnected.");
                return;
            }

            if (!should_send)
                continue;

            const uint64_t now_ms = StkTime::getMonoTimeMs();
            if (last_send_ms != 0 && now_ms > last_send_ms &&
                (now_ms - last_send_ms) < MIN_GRADE_SEND_INTERVAL_MS)
            {
                std::unique_lock<std::mutex> cp_lock(m_cp_mutex);
                m_cp_cv.wait_for(cp_lock,
                    std::chrono::milliseconds(MIN_GRADE_SEND_INTERVAL_MS - (now_ms - last_send_ms)),
                    [&]() { return m_cancel_requested.load(); });
                if (m_cancel_requested.load())
                    break;
                target_grade = m_desired_grade_pct;
            }

            if (send_grade(target_grade))
            {
                last_sent_grade = target_grade;
                last_send_ms = StkTime::getMonoTimeMs();
            }
        }

        if (has_cp && has_control && last_sent_grade != 0.0f &&
            btleplug_ftms_is_connected(m_handle))
        {
            if (use_sim_0x11)
            {
                const auto pkt = FTMSParser::encodeIndoorBikeSimulation(0.0f);
                btleplug_ftms_write_control_point(m_handle, pkt.data(), pkt.size());
            }
            else
            {
                const float flat_lvl = FTMSParser::mapGradeToResistanceLevel(
                    0.0f, FALLBACK_MIN_GRADE_PCT, FALLBACK_MAX_GRADE_PCT, m_resistance_range);
                if (use_sint16_0x04)
                {
                    const auto pkt = FTMSParser::encodeSetTargetResistanceSInt16(flat_lvl);
                    btleplug_ftms_write_control_point(m_handle, pkt.data(), pkt.size());
                }
                else
                {
                    const auto pkt = FTMSParser::encodeSetTargetResistance(flat_lvl);
                    btleplug_ftms_write_control_point(m_handle, pkt.data(), pkt.size());
                }
            }
        }
    }
};   // struct BtleplugExerciseBikeBackend::Impl

BtleplugExerciseBikeBackend::BtleplugExerciseBikeBackend() : m_impl(new Impl()) {}
BtleplugExerciseBikeBackend::~BtleplugExerciseBikeBackend() { disconnect(); }
bool BtleplugExerciseBikeBackend::isAvailable() const { return true; }

bool BtleplugExerciseBikeBackend::connect(const std::string& preferred_device,
                                          int scan_timeout_ms,
                                          TelemetryCallback on_telemetry,
                                          StateCallback on_state_changed)
{
    disconnect();
    {
        std::lock_guard<std::mutex> lock(m_impl->m_mutex);
        m_impl->m_on_telemetry = on_telemetry;
        m_impl->m_on_state_changed = on_state_changed;
        m_impl->m_last_error.clear();
    }
    m_impl->clearCancel();
    m_impl->m_worker = std::thread([this, preferred_device, scan_timeout_ms]()
    {
        m_impl->workerMain(preferred_device, scan_timeout_ms);
    });
    return true;
}

void BtleplugExerciseBikeBackend::disconnect()
{
    m_impl->requestCancel();
    m_impl->joinWorker();
    if (m_impl->m_handle)
        btleplug_ftms_disconnect(m_impl->m_handle);
    m_impl->m_supports_incline_control.store(false);
    {
        std::lock_guard<std::mutex> lock(m_impl->m_mutex);
        m_impl->m_connected_info = ExerciseBikeDeviceInfo();
    }
    if (m_impl->m_state.load() != BIKE_STATE_DISCONNECTED)
        m_impl->setState(BIKE_STATE_DISCONNECTED, "Disconnected.");
}

void BtleplugExerciseBikeBackend::setSimulatedGrade(float grade_pct)
{
    if (!m_impl->m_supports_incline_control.load())
        return;
    bool notify = false;
    {
        std::lock_guard<std::mutex> cp_lock(m_impl->m_cp_mutex);
        if (std::fabs(grade_pct - m_impl->m_desired_grade_pct) >= 0.05f ||
            (grade_pct == 0.0f && m_impl->m_desired_grade_pct != 0.0f))
        {
            m_impl->m_desired_grade_pct = grade_pct;
            m_impl->m_grade_dirty = true;
            notify = true;
        }
    }
    if (notify)
        m_impl->m_cp_cv.notify_all();
}

ExerciseBikeDeviceInfo BtleplugExerciseBikeBackend::getConnectedDeviceInfo() const
{
    std::lock_guard<std::mutex> lock(m_impl->m_mutex);
    return m_impl->m_connected_info;
}

std::string BtleplugExerciseBikeBackend::getLastError() const
{
    std::lock_guard<std::mutex> lock(m_impl->m_mutex);
    return m_impl->m_last_error;
}

#else // !ENABLE_EXERCISE_BIKE_BTLEPLUG

struct BtleplugExerciseBikeBackend::Impl {};

BtleplugExerciseBikeBackend::BtleplugExerciseBikeBackend() : m_impl(new Impl()) {}
BtleplugExerciseBikeBackend::~BtleplugExerciseBikeBackend() {}
bool BtleplugExerciseBikeBackend::isAvailable() const { return false; }

bool BtleplugExerciseBikeBackend::connect(const std::string&, int,
                                          TelemetryCallback,
                                          StateCallback on_state_changed)
{
    const std::string err = getLastError();
    Log::warn("ExerciseBike", "%s", err.c_str());
    if (on_state_changed)
        on_state_changed(BIKE_STATE_ERROR, err);
    return false;
}

void BtleplugExerciseBikeBackend::disconnect() {}
void BtleplugExerciseBikeBackend::setSimulatedGrade(float) {}

ExerciseBikeDeviceInfo BtleplugExerciseBikeBackend::getConnectedDeviceInfo() const
{
    return ExerciseBikeDeviceInfo();
}

std::string BtleplugExerciseBikeBackend::getLastError() const
{
    return "Built without btleplug BLE support. Install Rust (cargo/rustc) and libdbus-1-dev (on Linux) and rebuild.";
}

#endif // ENABLE_EXERCISE_BIKE_BTLEPLUG
