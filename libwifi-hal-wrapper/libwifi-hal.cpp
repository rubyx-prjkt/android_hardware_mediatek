/*
 * SPDX-FileCopyrightText: 2024 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "libwifi-hal-wrapper"

#include <dlfcn.h>
#include <net/if.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <mutex>
#include <string>
#include <vector>

#include <log/log.h>

#include "wifi_hal_legacy.h"

#define WIFI_HAL_LIB_NAME "libwifi-hal-mtk.so"
#define WIFI_HAL_INIT_FUNC_NAME "init_wifi_vendor_hal_func_table"

#define SET_IF_NOT_NULL(fn_ptr, fln_ptr, member)  \
    do {                                          \
        if ((fln_ptr) && (fln_ptr)->member) {     \
            (fn_ptr)->member = (fln_ptr)->member; \
        }                                         \
    } while (0)

#define SET_WRAPPER_IF_NOT_NULL(fn_ptr, fln_ptr, member, wrapper) \
    do {                                                          \
        if ((fln_ptr) && (fln_ptr)->member) {                     \
            (fn_ptr)->member = (wrapper);                         \
        }                                                         \
    } while (0)

struct SyntheticIface {
    char name[IFNAMSIZ];
    wifi_interface_handle fallback;
    bool active;
};

static constexpr size_t kMaxSyntheticIfaces = 8;

static wifi_hal_legacy_fn* fln = nullptr;
static void* lib_handle = nullptr;

static std::mutex s_iface_mutex;
static std::vector<std::string> s_virtual_ifaces;
static std::array<SyntheticIface, kMaxSyntheticIfaces> s_synthetic_ifaces = {};
static std::vector<wifi_interface_handle> s_returned_ifaces;

static const SyntheticIface* find_synthetic_iface_locked(wifi_interface_handle iface) {
    if (!iface) {
        return nullptr;
    }
    const auto addr = reinterpret_cast<uintptr_t>(iface);
    const auto base = reinterpret_cast<uintptr_t>(s_synthetic_ifaces.data());
    const auto end = base + s_synthetic_ifaces.size() * sizeof(SyntheticIface);
    if (addr < base || addr >= end) {
        return nullptr;
    }
    if ((addr - base) % sizeof(SyntheticIface) != 0) {
        return nullptr;
    }
    const auto* slot = reinterpret_cast<const SyntheticIface*>(iface);
    return slot->active ? slot : nullptr;
}

static wifi_interface_handle resolve_iface_handle(wifi_interface_handle iface) {
    std::lock_guard<std::mutex> lock(s_iface_mutex);
    const SyntheticIface* slot = find_synthetic_iface_locked(iface);
    return slot ? slot->fallback : iface;
}

static void track_virtual_iface(const char* ifname) {
    if (!ifname || ifname[0] == '\0') {
        return;
    }
    std::lock_guard<std::mutex> lock(s_iface_mutex);
    std::string name(ifname);
    if (std::find(s_virtual_ifaces.begin(), s_virtual_ifaces.end(), name) ==
        s_virtual_ifaces.end()) {
        s_virtual_ifaces.push_back(std::move(name));
    }
}

static void untrack_virtual_iface(const char* ifname) {
    if (!ifname || ifname[0] == '\0') {
        return;
    }
    std::lock_guard<std::mutex> lock(s_iface_mutex);
    s_virtual_ifaces.erase(std::remove(s_virtual_ifaces.begin(), s_virtual_ifaces.end(), ifname),
                           s_virtual_ifaces.end());
    for (auto& slot : s_synthetic_ifaces) {
        if (slot.active && strncmp(slot.name, ifname, IFNAMSIZ) == 0) {
            slot.active = false;
            slot.fallback = nullptr;
            slot.name[0] = '\0';
        }
    }
}

static void clear_virtual_ifaces() {
    std::lock_guard<std::mutex> lock(s_iface_mutex);
    s_virtual_ifaces.clear();
    s_returned_ifaces.clear();
    for (auto& slot : s_synthetic_ifaces) {
        slot.active = false;
        slot.fallback = nullptr;
        slot.name[0] = '\0';
    }
}

static void wifi_cleanup_wrapper(wifi_handle handle, wifi_cleaned_up_handler handler) {
    clear_virtual_ifaces();
    fln->wifi_cleanup(handle, handler);
}

static wifi_error wifi_virtual_interface_create_wrapper(wifi_handle handle, const char* ifname,
                                                        wifi_interface_type iface_type) {
    wifi_error ret = fln->wifi_virtual_interface_create(handle, ifname, iface_type);
    if (ret == WIFI_SUCCESS) {
        track_virtual_iface(ifname);
    }
    return ret;
}

#ifndef USE_PRE_U_QPR2_STRUCT
static wifi_error wifi_virtual_interface_create_with_vendor_data_wrapper(
        wifi_handle handle, const char* ifname, wifi_interface_type iface_type,
        wifi_vendor_data* vendor_data) {
    wifi_error ret = fln->wifi_virtual_interface_create_with_vendor_data(handle, ifname, iface_type,
                                                                         vendor_data);
    if (ret == WIFI_SUCCESS) {
        track_virtual_iface(ifname);
    }
    return ret;
}
#endif

static wifi_error wifi_virtual_interface_delete_wrapper(wifi_handle handle, const char* ifname) {
    wifi_error ret = fln->wifi_virtual_interface_delete(handle, ifname);
    if (ifname && (ret == WIFI_SUCCESS || if_nametoindex(ifname) == 0)) {
        untrack_virtual_iface(ifname);
    }
    return ret;
}

static wifi_error wifi_get_ifaces_wrapper(wifi_handle handle, int* num,
                                          wifi_interface_handle** interfaces) {
    wifi_error ret = fln->wifi_get_ifaces(handle, num, interfaces);
    if (ret != WIFI_SUCCESS || !num || !interfaces) {
        return ret;
    }

    std::lock_guard<std::mutex> lock(s_iface_mutex);
    s_returned_ifaces.clear();

    std::vector<std::string> real_names;
    wifi_interface_handle fallback = nullptr;
    int real_count = *num > 0 ? *num : 0;

    if (*interfaces && real_count > 0) {
        s_returned_ifaces.reserve(static_cast<size_t>(real_count) + s_virtual_ifaces.size());
        for (int i = 0; i < real_count; ++i) {
            wifi_interface_handle h = (*interfaces)[i];
            if (!h) {
                continue;
            }
            s_returned_ifaces.push_back(h);
            if (!fallback) {
                fallback = h;
            }
            if (fln->wifi_get_iface_name) {
                char name_buf[IFNAMSIZ] = {};
                if (fln->wifi_get_iface_name(h, name_buf, sizeof(name_buf)) == WIFI_SUCCESS) {
                    name_buf[IFNAMSIZ - 1] = '\0';
                    real_names.emplace_back(name_buf);
                    if (strcmp(name_buf, "wlan0") == 0) {
                        fallback = h;
                    }
                }
            }
        }
    }

    // Prune tracked virtual interfaces that no longer exist in the kernel.
    s_virtual_ifaces.erase(
            std::remove_if(s_virtual_ifaces.begin(), s_virtual_ifaces.end(),
                           [](const std::string& vname) {
                               return if_nametoindex(vname.c_str()) == 0;
                           }),
            s_virtual_ifaces.end());

    // Deactivate stale or now-natively-reported synthetic slots.
    for (auto& slot : s_synthetic_ifaces) {
        if (!slot.active) {
            continue;
        }
        bool still_tracked = std::find(s_virtual_ifaces.begin(), s_virtual_ifaces.end(),
                                       slot.name) != s_virtual_ifaces.end();
        bool already_real = std::find(real_names.begin(), real_names.end(), slot.name) !=
                            real_names.end();
        if (!still_tracked || already_real || !fallback) {
            slot.active = false;
            slot.fallback = nullptr;
            slot.name[0] = '\0';
        }
    }

    if (fallback) {
        for (const auto& vname : s_virtual_ifaces) {
            if (std::find(real_names.begin(), real_names.end(), vname) != real_names.end()) {
                continue;
            }
            SyntheticIface* target = nullptr;
            for (auto& slot : s_synthetic_ifaces) {
                if (slot.active && strncmp(slot.name, vname.c_str(), IFNAMSIZ) == 0) {
                    target = &slot;
                    break;
                }
            }
            if (!target) {
                for (auto& slot : s_synthetic_ifaces) {
                    if (!slot.active) {
                        target = &slot;
                        break;
                    }
                }
            }
            if (!target) {
                ALOGW("Synthetic interface table full, cannot expose %s", vname.c_str());
                continue;
            }
            strncpy(target->name, vname.c_str(), IFNAMSIZ - 1);
            target->name[IFNAMSIZ - 1] = '\0';
            target->fallback = fallback;
            target->active = true;
            s_returned_ifaces.push_back(reinterpret_cast<wifi_interface_handle>(target));
        }
    }

    *num = static_cast<int>(s_returned_ifaces.size());
    *interfaces = s_returned_ifaces.empty() ? nullptr : s_returned_ifaces.data();
    return WIFI_SUCCESS;
}

static wifi_error wifi_get_iface_name_wrapper(wifi_interface_handle iface, char* name,
                                              size_t size) {
    if (!iface || !name || size == 0) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    {
        std::lock_guard<std::mutex> lock(s_iface_mutex);
        const SyntheticIface* slot = find_synthetic_iface_locked(iface);
        if (slot) {
            strncpy(name, slot->name, size - 1);
            name[size - 1] = '\0';
            return WIFI_SUCCESS;
        }
    }
    return fln->wifi_get_iface_name(iface, name, size);
}

static wifi_error wifi_set_country_code_wrapper(wifi_interface_handle iface,
                                                const char* country_code) {
    iface = resolve_iface_handle(iface);
    if (!iface || !country_code) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_country_code(iface, country_code);
}

static wifi_error wifi_get_driver_version_wrapper(wifi_interface_handle iface, char* buffer,
                                                  int buffer_size) {
    iface = resolve_iface_handle(iface);
    if (!iface || !buffer || buffer_size <= 0) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_driver_version(iface, buffer, buffer_size);
}

static wifi_error wifi_get_firmware_version_wrapper(wifi_interface_handle iface, char* buffer,
                                                    int buffer_size) {
    iface = resolve_iface_handle(iface);
    if (!iface || !buffer || buffer_size <= 0) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_firmware_version(iface, buffer, buffer_size);
}

static wifi_error wifi_get_supported_feature_set_wrapper(wifi_interface_handle iface,
                                                         feature_set* set) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_supported_feature_set(iface, set);
}

static wifi_error wifi_get_valid_channels_wrapper(wifi_interface_handle iface, int band,
                                                  int max_channels, wifi_channel* channels,
                                                  int* num_channels) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_valid_channels(iface, band, max_channels, channels, num_channels);
}

static wifi_error wifi_set_nodfs_flag_wrapper(wifi_interface_handle iface, u32 nodfs) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_nodfs_flag(iface, nodfs);
}

static wifi_error wifi_select_tx_power_scenario_wrapper(wifi_interface_handle iface,
                                                        wifi_power_scenario scenario) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_select_tx_power_scenario(iface, scenario);
}

static wifi_error wifi_reset_tx_power_scenario_wrapper(wifi_interface_handle iface) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_reset_tx_power_scenario(iface);
}

static wifi_error wifi_enable_tx_power_limits_wrapper(wifi_interface_handle iface, bool isEnable) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_enable_tx_power_limits(iface, isEnable);
}

static wifi_error wifi_set_latency_mode_wrapper(wifi_interface_handle iface,
                                                wifi_latency_mode mode) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_latency_mode(iface, mode);
}

static wifi_error wifi_set_dtim_config_wrapper(wifi_interface_handle iface, u32 multiplier) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_dtim_config(iface, multiplier);
}

static wifi_error wifi_set_voip_mode_wrapper(wifi_interface_handle iface, wifi_voip_mode mode) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_voip_mode(iface, mode);
}

static wifi_error wifi_set_scan_mode_wrapper(wifi_interface_handle iface, bool enable) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_scan_mode(iface, enable);
}

static wifi_error wifi_get_ring_buffers_status_wrapper(wifi_interface_handle iface, u32* num_rings,
                                                       wifi_ring_buffer_status* status) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_ring_buffers_status(iface, num_rings, status);
}

static wifi_error wifi_get_logger_supported_feature_set_wrapper(wifi_interface_handle iface,
                                                                unsigned int* support) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_logger_supported_feature_set(iface, support);
}

static wifi_error wifi_start_logging_wrapper(wifi_interface_handle iface, u32 verbose_level,
                                             u32 flags, u32 max_interval_sec, u32 min_data_size,
                                             char* ring_name) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_start_logging(iface, verbose_level, flags, max_interval_sec, min_data_size,
                                   ring_name);
}

static wifi_error wifi_get_ring_data_wrapper(wifi_interface_handle iface, char* ring_name) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_ring_data(iface, ring_name);
}

static wifi_error wifi_set_log_handler_wrapper(wifi_request_id id, wifi_interface_handle iface,
                                               wifi_ring_buffer_data_handler handler) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_log_handler(id, iface, handler);
}

static wifi_error wifi_reset_log_handler_wrapper(wifi_request_id id, wifi_interface_handle iface) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_reset_log_handler(id, iface);
}

static wifi_error wifi_set_alert_handler_wrapper(wifi_request_id id, wifi_interface_handle iface,
                                                 wifi_alert_handler handler) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_alert_handler(id, iface, handler);
}

static wifi_error wifi_reset_alert_handler_wrapper(wifi_request_id id,
                                                   wifi_interface_handle iface) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_reset_alert_handler(id, iface);
}

static wifi_error wifi_get_driver_memory_dump_wrapper(
        wifi_interface_handle iface, wifi_driver_memory_dump_callbacks callbacks) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_driver_memory_dump(iface, callbacks);
}

static wifi_error wifi_get_firmware_memory_dump_wrapper(
        wifi_interface_handle iface, wifi_firmware_memory_dump_handler handler) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_firmware_memory_dump(iface, handler);
}

static wifi_error wifi_get_wake_reason_stats_wrapper(
        wifi_interface_handle iface, WLAN_DRIVER_WAKE_REASON_CNT* wifi_wake_reason_cnt) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_wake_reason_stats(iface, wifi_wake_reason_cnt);
}

static wifi_error wifi_start_pkt_fate_monitoring_wrapper(wifi_interface_handle iface) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_start_pkt_fate_monitoring(iface);
}

static wifi_error wifi_get_tx_pkt_fates_wrapper(wifi_interface_handle iface,
                                                wifi_tx_report* tx_report_bufs,
                                                size_t n_requested_fates,
                                                size_t* n_provided_fates) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_tx_pkt_fates(iface, tx_report_bufs, n_requested_fates, n_provided_fates);
}

static wifi_error wifi_get_rx_pkt_fates_wrapper(wifi_interface_handle iface,
                                                wifi_rx_report* rx_report_bufs,
                                                size_t n_requested_fates,
                                                size_t* n_provided_fates) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_rx_pkt_fates(iface, rx_report_bufs, n_requested_fates, n_provided_fates);
}

static wifi_error wifi_get_packet_filter_capabilities_wrapper(wifi_interface_handle iface,
                                                              u32* version, u32* max_len) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_get_packet_filter_capabilities(iface, version, max_len);
}

static wifi_error wifi_set_packet_filter_wrapper(wifi_interface_handle iface, const u8* program,
                                                 u32 len) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_packet_filter(iface, program, len);
}

static wifi_error wifi_read_packet_filter_wrapper(wifi_interface_handle iface, u32 src_offset,
                                                  u8* host_dst, u32 length) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_read_packet_filter(iface, src_offset, host_dst, length);
}

static wifi_error wifi_set_iface_event_handler_wrapper(wifi_request_id id,
                                                       wifi_interface_handle iface,
                                                       wifi_event_handler eh) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_iface_event_handler(id, iface, eh);
}

static wifi_error wifi_reset_iface_event_handler_wrapper(wifi_request_id id,
                                                         wifi_interface_handle iface) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_reset_iface_event_handler(id, iface);
}

static wifi_error wifi_set_radio_mode_change_handler_wrapper(wifi_request_id id,
                                                             wifi_interface_handle iface,
                                                             wifi_radio_mode_change_handler eh) {
    iface = resolve_iface_handle(iface);
    if (!iface) {
        return WIFI_ERROR_INVALID_ARGS;
    }
    return fln->wifi_set_radio_mode_change_handler(id, iface, eh);
}

wifi_error init_wifi_vendor_hal_func_table(wifi_hal_fn* fn) {
    init_wifi_vendor_hal_func_table_legacy_t init_fn;
    wifi_error ret = WIFI_ERROR_NONE;

    fln = (wifi_hal_legacy_fn*)calloc(1, sizeof(wifi_hal_legacy_fn));
    if (!fln) {
        ret = WIFI_ERROR_OUT_OF_MEMORY;
        goto out;
    }

    lib_handle = dlopen(WIFI_HAL_LIB_NAME, RTLD_LAZY);
    if (!lib_handle) {
        ALOGE("Failed to open vendor library %s.", WIFI_HAL_LIB_NAME);
        ret = WIFI_ERROR_UNKNOWN;
        goto error;
    }

    init_fn = (init_wifi_vendor_hal_func_table_legacy_t)dlsym(lib_handle, WIFI_HAL_INIT_FUNC_NAME);
    if (!init_fn) {
        ALOGE("Failed to locate vendor HAL init function.");
        ret = WIFI_ERROR_UNKNOWN;
        goto error;
    }

    ret = init_fn(fln);
    if (ret != WIFI_ERROR_NONE) {
        ALOGE("Vendor HAL init function returns %d.", ret);
        goto error;
    }

    SET_IF_NOT_NULL(fn, fln, wifi_initialize);
    SET_IF_NOT_NULL(fn, fln, wifi_wait_for_driver_ready);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_cleanup, wifi_cleanup_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_event_loop);
    SET_IF_NOT_NULL(fn, fln, wifi_get_error_info);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_supported_feature_set,
                            wifi_get_supported_feature_set_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_get_concurrency_matrix);
    SET_IF_NOT_NULL(fn, fln, wifi_set_scanning_mac_oui);
    SET_IF_NOT_NULL(fn, fln, wifi_get_supported_channels);
    SET_IF_NOT_NULL(fn, fln, wifi_is_epr_supported);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_ifaces, wifi_get_ifaces_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_iface_name, wifi_get_iface_name_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_iface_event_handler,
                            wifi_set_iface_event_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_reset_iface_event_handler,
                            wifi_reset_iface_event_handler_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_start_gscan);
    SET_IF_NOT_NULL(fn, fln, wifi_stop_gscan);
    SET_IF_NOT_NULL(fn, fln, wifi_get_cached_gscan_results);
    SET_IF_NOT_NULL(fn, fln, wifi_set_bssid_hotlist);
    SET_IF_NOT_NULL(fn, fln, wifi_reset_bssid_hotlist);
    SET_IF_NOT_NULL(fn, fln, wifi_set_significant_change_handler);
    SET_IF_NOT_NULL(fn, fln, wifi_reset_significant_change_handler);
    SET_IF_NOT_NULL(fn, fln, wifi_get_gscan_capabilities);
    SET_IF_NOT_NULL(fn, fln, wifi_set_link_stats);
    SET_IF_NOT_NULL(fn, fln, wifi_get_link_stats);
    SET_IF_NOT_NULL(fn, fln, wifi_clear_link_stats);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_valid_channels, wifi_get_valid_channels_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_rtt_range_request);
#ifndef USE_PRE_U_QPR2_STRUCT
    SET_IF_NOT_NULL(fn, fln, wifi_rtt_range_request_v3);
#ifndef USE_PRE_BAKLAVA_QPR0_STRUCT
    SET_IF_NOT_NULL(fn, fln, wifi_rtt_range_request_v4);
#endif
#endif
    SET_IF_NOT_NULL(fn, fln, wifi_rtt_range_cancel);
    SET_IF_NOT_NULL(fn, fln, wifi_get_rtt_capabilities);
#ifndef USE_PRE_U_QPR2_STRUCT
    SET_IF_NOT_NULL(fn, fln, wifi_get_rtt_capabilities_v3);
#ifndef USE_PRE_BAKLAVA_QPR0_STRUCT
    SET_IF_NOT_NULL(fn, fln, wifi_get_rtt_capabilities_v4);
#endif
#endif
    SET_IF_NOT_NULL(fn, fln, wifi_rtt_get_responder_info);
    SET_IF_NOT_NULL(fn, fln, wifi_enable_responder);
    SET_IF_NOT_NULL(fn, fln, wifi_disable_responder);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_nodfs_flag, wifi_set_nodfs_flag_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_start_logging, wifi_start_logging_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_set_epno_list);
    SET_IF_NOT_NULL(fn, fln, wifi_reset_epno_list);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_country_code, wifi_set_country_code_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_firmware_memory_dump,
                            wifi_get_firmware_memory_dump_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_log_handler, wifi_set_log_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_reset_log_handler, wifi_reset_log_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_alert_handler, wifi_set_alert_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_reset_alert_handler, wifi_reset_alert_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_firmware_version, wifi_get_firmware_version_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_ring_buffers_status,
                            wifi_get_ring_buffers_status_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_logger_supported_feature_set,
                            wifi_get_logger_supported_feature_set_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_ring_data, wifi_get_ring_data_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_enable_tdls);
    SET_IF_NOT_NULL(fn, fln, wifi_disable_tdls);
    SET_IF_NOT_NULL(fn, fln, wifi_get_tdls_status);
    SET_IF_NOT_NULL(fn, fln, wifi_get_tdls_capabilities);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_driver_version, wifi_get_driver_version_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_set_passpoint_list);
    SET_IF_NOT_NULL(fn, fln, wifi_reset_passpoint_list);
    SET_IF_NOT_NULL(fn, fln, wifi_set_lci);
    SET_IF_NOT_NULL(fn, fln, wifi_set_lcr);
    SET_IF_NOT_NULL(fn, fln, wifi_start_sending_offloaded_packet);
    SET_IF_NOT_NULL(fn, fln, wifi_stop_sending_offloaded_packet);
    SET_IF_NOT_NULL(fn, fln, wifi_start_rssi_monitoring);
    SET_IF_NOT_NULL(fn, fln, wifi_stop_rssi_monitoring);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_wake_reason_stats,
                            wifi_get_wake_reason_stats_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_configure_nd_offload);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_driver_memory_dump,
                            wifi_get_driver_memory_dump_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_start_pkt_fate_monitoring,
                            wifi_start_pkt_fate_monitoring_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_tx_pkt_fates, wifi_get_tx_pkt_fates_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_rx_pkt_fates, wifi_get_rx_pkt_fates_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_enable_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_disable_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_publish_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_publish_cancel_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_subscribe_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_subscribe_cancel_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_transmit_followup_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_stats_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_config_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_tca_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_beacon_sdf_payload_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_register_handler);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_get_version);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_get_capabilities);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_data_interface_create);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_data_interface_delete);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_data_request_initiator);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_data_indication_response);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_data_end);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_get_packet_filter_capabilities,
                            wifi_get_packet_filter_capabilities_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_packet_filter, wifi_set_packet_filter_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_read_packet_filter, wifi_read_packet_filter_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_get_roaming_capabilities);
    SET_IF_NOT_NULL(fn, fln, wifi_enable_firmware_roaming);
    SET_IF_NOT_NULL(fn, fln, wifi_configure_roaming);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_select_tx_power_scenario,
                            wifi_select_tx_power_scenario_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_reset_tx_power_scenario,
                            wifi_reset_tx_power_scenario_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_radio_mode_change_handler,
                            wifi_set_radio_mode_change_handler_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_latency_mode, wifi_set_latency_mode_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_set_thermal_mitigation_mode);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_virtual_interface_create,
                            wifi_virtual_interface_create_wrapper);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_virtual_interface_delete,
                            wifi_virtual_interface_delete_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_map_dscp_access_category);
    SET_IF_NOT_NULL(fn, fln, wifi_reset_dscp_mapping);
    SET_IF_NOT_NULL(fn, fln, wifi_set_subsystem_restart_handler);
    SET_IF_NOT_NULL(fn, fln, wifi_get_supported_iface_name);
    SET_IF_NOT_NULL(fn, fln, wifi_early_initialize);
    SET_IF_NOT_NULL(fn, fln, wifi_get_chip_feature_set);
    SET_IF_NOT_NULL(fn, fln, wifi_multi_sta_set_primary_connection);
    SET_IF_NOT_NULL(fn, fln, wifi_multi_sta_set_use_case);
    SET_IF_NOT_NULL(fn, fln, wifi_set_coex_unsafe_channels);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_voip_mode, wifi_set_voip_mode_wrapper);
#ifndef USE_PRE_U_QPR2_STRUCT
    SET_IF_NOT_NULL(fn, fln, wifi_twt_get_capabilities);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_register_events);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_setup);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_update);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_suspend);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_resume);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_teardown);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_session_get_stats);
#endif
    SET_IF_NOT_NULL(fn, fln, wifi_twt_register_handler);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_get_capability);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_setup_request);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_teardown_request);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_info_frame_request);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_get_stats);
    SET_IF_NOT_NULL(fn, fln, wifi_twt_clear_stats);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_dtim_config, wifi_set_dtim_config_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_get_usable_channels);
    SET_IF_NOT_NULL(fn, fln, wifi_trigger_subsystem_restart);
    SET_IF_NOT_NULL(fn, fln, wifi_set_indoor_state);
    SET_IF_NOT_NULL(fn, fln, wifi_get_supported_radio_combinations_matrix);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_rtt_chre_enable_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_rtt_chre_disable_request);
    SET_IF_NOT_NULL(fn, fln, wifi_chre_register_handler);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_enable_tx_power_limits,
                            wifi_enable_tx_power_limits_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_get_cached_scan_results);
    SET_IF_NOT_NULL(fn, fln, wifi_get_chip_capabilities);
    SET_IF_NOT_NULL(fn, fln, wifi_get_supported_iface_concurrency_matrix);
    SET_IF_NOT_NULL(fn, fln, wifi_enable_sta_channel_for_peer_network);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_suspend_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_resume_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_pairing_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_pairing_indication_response);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_bootstrapping_request);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_bootstrapping_indication_response);
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_set_scan_mode, wifi_set_scan_mode_wrapper);
    SET_IF_NOT_NULL(fn, fln, wifi_nan_pairing_end);
    SET_IF_NOT_NULL(fn, fln, wifi_set_mlo_mode);
#ifndef USE_PRE_U_QPR2_STRUCT
    SET_WRAPPER_IF_NOT_NULL(fn, fln, wifi_virtual_interface_create_with_vendor_data,
                            wifi_virtual_interface_create_with_vendor_data_wrapper);
#endif

out:
    return ret;
error:
    free(fln);
    if (lib_handle) dlclose(lib_handle);
    return ret;
}
