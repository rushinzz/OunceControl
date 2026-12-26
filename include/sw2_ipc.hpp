// SPDX-License-Identifier: MIT
// Switch 2 (23.0.1) libounce CMIF IPC Wrappers for bt:sys, btp:dbg, usb:hs, hid:dbg, hid:sys, and hid.

#pragma once

#include <switch.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "ps5_protocol.hpp"

namespace ps5::ipc {

// ============================================================================
// Process ID Helper (prevents bt:sys BLE pid==0 collision with hid sysmodule)
// ============================================================================

inline uint64_t btSelfPid() noexcept {
    static std::atomic<uint64_t> cached{0ULL};
    uint64_t pid = cached.load(std::memory_order_acquire);
    if (pid != 0ULL) {
        return pid;
    }
#if defined(__SWITCH__)
    u64 queried = 0;
    if (R_SUCCEEDED(svcGetProcessId(&queried, CUR_PROCESS_HANDLE)) && queried != 0) {
        cached.store(queried, std::memory_order_release);
        return queried;
    }
#endif
    return 0ULL;
}

// ============================================================================
// Service Handle Utilities
// ============================================================================

struct ScopedService {
    Service srv{};

    ScopedService() = default;
    ~ScopedService() { close(); }

    ScopedService(const ScopedService&) = delete;
    ScopedService& operator=(const ScopedService&) = delete;

    ScopedService(ScopedService&& other) noexcept : srv(other.srv) {
        other.srv = Service{};
    }

    ScopedService& operator=(ScopedService&& other) noexcept {
        if (this != &other) {
            close();
            srv = other.srv;
            other.srv = Service{};
        }
        return *this;
    }

    bool active() const noexcept {
        return serviceIsActive(const_cast<Service*>(&srv));
    }

    void close() noexcept {
        if (active()) {
            serviceClose(&srv);
        }
    }

    Service* get() noexcept { return &srv; }
};

// ============================================================================
// 1. bt:sys CMIF IPC Wrappers (bluetooth.gen2 040000000000000b, 23.0.1)
//    Root Cmd 0 -> Core BT Session (0x10bc0: Classic + BLE Scan/Connect/Bond/GATT Disc)
//    Root Cmd 1 -> HidHandler      (0x20d50: cmd 100, 101, 104, 105, 106)
//    Root Cmd 2 -> IGattClient     (0x22070, vtable 0x3dc7e0: cmd 1..17)
// ============================================================================

inline Result btSysOpenRoot(Service* out_root) noexcept {
    if (!out_root) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    return smGetService(out_root, "bt:sys");
}

// Root Cmd 0: Open Core BT Session
inline Result btSysOpenCoreSession(Service* bt_root, Service* out_core) noexcept {
    if (!bt_root || !out_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_core;
    return serviceDispatchImpl(bt_root, 0, nullptr, 0, nullptr, 0, disp);
}

// Root Cmd 1: Open HidHandler
inline Result btSysOpenHidHandler(Service* bt_root, Service* out_hid_handler) noexcept {
    if (!bt_root || !out_hid_handler) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_hid_handler;
    return serviceDispatchImpl(bt_root, 1, nullptr, 0, nullptr, 0, disp);
}

// Root Cmd 2 (0x10770, meta @0x346784): Open IGattClient (0x22070, vtable 0x3dc7e0)
inline Result btSysOpenGattClient(Service* bt_root, Service* out_gatt_client) noexcept {
    if (!bt_root || !out_gatt_client) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_gatt_client;
    return serviceDispatchImpl(bt_root, 2, nullptr, 0, nullptr, 0, disp);
}

// Core BT Session Cmd 41 (0x12b30): StartGamepadPairing (0B in/out; filters Nintendo names)
inline Result btCoreStartGamepadPairing(Service* core) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(core, 41, nullptr, 0, nullptr, 0, disp);
}

// Core BT Session Cmd 42: StopGamepadPairing (0B in/out)
inline Result btCoreStopGamepadPairing(Service* core) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(core, 42, nullptr, 0, nullptr, 0, disp);
}

// Core BT Session Cmd 63 (0x13670 -> 0xc1510, meta @0x345530): GetWlanMode (read-only)
// Verified metadata @0x345530: InRaw 0x08B {u64 pid} + in_send_pid=true -> OutRaw 0x01B {u8 wlan_mode}
inline Result btCoreGetWlanMode(Service* core, uint8_t* out_mode) noexcept {
    if (!core || !out_mode) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_mode = 0u;
    const uint64_t pid = btSelfPid();
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 63, &pid, sizeof(pid), out_mode, sizeof(*out_mode), disp);
}

// Core BT Session Cmd 64 (0x13820 -> 0xb8640, meta @0x345552): GetMaxConnectedControllerCount (read-only)
// Verified metadata @0x345552: InRaw 0B, in_send_pid=false -> OutRaw 0x04B {u32 max_controllers}
inline Result btCoreGetMaxConnectedControllerCount(Service* core, uint32_t* out_max) noexcept {
    if (!core || !out_max) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_max = 0u;
    SfDispatchParams disp{};
    return serviceDispatchImpl(core, 64, nullptr, 0, out_max, sizeof(*out_max), disp);
}

// Core BT Session Cmd 70 (0x14200 -> 0xc1ef0, meta @0x34561e): GetBredrHidInterval (read-only)
// Verified metadata @0x34561e: InRaw 0x08B {u64 pid} + in_send_pid=true
// -> OutRaw 0x08B {u8 enabled, pad[3], u32 interval}
inline Result btCoreGetBredrHidInterval(Service* core,
                                        uint8_t* out_enabled,
                                        uint32_t* out_interval) noexcept {
    if (!core || !out_enabled || !out_interval) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_enabled = 0u;
    *out_interval = 0u;
    const uint64_t pid = btSelfPid();
    struct {
        uint8_t enabled;
        uint8_t pad[3];
        uint32_t interval;
    } out{};
    static_assert(sizeof(out) == 8);
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    const Result rc = serviceDispatchImpl(core, 70, &pid, sizeof(pid), &out, sizeof(out), disp);
    if (R_SUCCEEDED(rc)) {
        *out_enabled = out.enabled;
        *out_interval = out.interval;
    }
    return rc;
}

// Core BT Session Cmd 200 (0x152d0, meta @0x345772): GetLocalDeviceProperty
// OutRaw 0x0aB BtLocalPropertyInline + OutFixedPointer 0xf9B local name (Type-0x1A)
inline Result btCoreGetLocalDeviceProperty(Service* core,
                                           BtLocalPropertyInline* out_prop,
                                           char out_name[0xf9] = nullptr) noexcept {
    if (!core || !out_prop) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    char scratch_name[0xf9]{};
    char* name_buf = out_name ? out_name : scratch_name;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{name_buf, 0xf9};
    return serviceDispatchImpl(core, 200, nullptr, 0, out_prop, sizeof(*out_prop), disp);
}

// Core BT Session Cmd 212 (0x15690, meta @0x3457b6): RegisterHidPairedDevice
// InFixedPointer 0x113B BtHidPairedDevice (Type-0x19); also pushes 23B link key to BTP table
inline Result btCoreRegisterHidPairedDevice(Service* core,
                                            const BtHidPairedDevice& device) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{&device, sizeof(device)};
    return serviceDispatchImpl(core, 212, nullptr, 0, nullptr, 0, disp);
}

// Core BT Session Cmd 214 (0x15950, meta @0x3457fa): GetHidPairedDevices
// OutPointer N*0x113B (Type-0x0A) + OutRaw u32 count
inline Result btCoreGetHidPairedDevices(Service* core,
                                        BtHidPairedDevice* out_devices,
                                        size_t max_devices,
                                        uint32_t* out_count) noexcept {
    if (!core || !out_devices || max_devices == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_devices, max_devices * sizeof(BtHidPairedDevice)};
    return serviceDispatchImpl(core, 214, nullptr, 0, out_count, sizeof(*out_count), disp);
}

// Core BT Session Cmd 216 (0x15cb0, meta @0x34583e): UnregisterHidPairedDevice (InRaw 6B bd_addr)
inline Result btCoreUnregisterHidPairedDevice(Service* core,
                                              const uint8_t bd_addr[6]) noexcept {
    if (!core || !bd_addr) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t in_addr[6]{};
    std::memcpy(in_addr, bd_addr, 6);
    SfDispatchParams disp{};
    return serviceDispatchImpl(core, 216, in_addr, sizeof(in_addr), nullptr, 0, disp);
}

// Core BT Session Cmd 230 (0x15e00, meta @0x345860): AcquireConnectedDeviceEvent
// InRaw 0x10B {u32 slot_id=0xFFFFFFFF, u32 pad, u64 pid} + in_send_pid=true
// -> OutRaw u32 slot_id + 1 CopyHandle SystemEvent
inline Result btCoreAcquireConnectedDeviceEvent(Service* core,
                                                uint32_t* out_slot_id,
                                                Event* out_event,
                                                uint32_t slot_id = 0xFFFFFFFFu) noexcept {
    if (!core || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint32_t slot_id;
        uint32_t pad;
        uint64_t pid;
    } in{slot_id, 0u, btSelfPid()};
    static_assert(sizeof(in) == 0x10);

    uint32_t assigned_slot = 0;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(core, 230, &in, sizeof(in),
                                    &assigned_slot, sizeof(assigned_slot), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_slot_id != nullptr) {
            *out_slot_id = assigned_slot;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// Core BT Session Cmd 232 (0x16020, meta @0x345882): GetConnectedDeviceList
// OutPointer N*0x110B BtConnectedDevice (Type-0x0A) + OutRaw u32 count
inline Result btCoreGetConnectedDeviceList(Service* core,
                                           BtConnectedDevice* out_devices,
                                           size_t max_devices,
                                           uint32_t* out_count) noexcept {
    if (!core || !out_devices || max_devices == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_devices, max_devices * sizeof(BtConnectedDevice)};
    return serviceDispatchImpl(core, 232, nullptr, 0, out_count, sizeof(*out_count), disp);
}

// Core BT Session Cmd 234 (0x16370, meta @0x3458c6): DisconnectHidDevice (InRaw u64 conn_key)
inline Result btCoreDisconnectHidDevice(Service* core, uint64_t conn_key) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(core, 234, &conn_key, sizeof(conn_key), nullptr, 0, disp);
}

// HidHandler Cmd 100 (0x20d50 case 0x64, meta @0x34660e): GetHidReportBufferShareMemory
// Returns ONLY 1 CopyHandle (SharedMemory, 0x3000B).
// CRITICAL (verified in 000b:0x2c5820 & 0013:0x1709e0): bluetooth.gen2 creates the shmem
// with svcCreateSharedMemory(&h, 0x3000, Perm_Rw, Perm_Rw) and hid maps it with Perm_Rw (3).
// Horizon svcMapSharedMemory requires exact permission equality (map_perm == m_user_perm),
// so Perm_R fails with ResultInvalidNewMemoryPermission; map with Perm_Rw while keeping
// snoopHidReportRing strictly read-only (const uint8_t*).
inline Result btHidGetReportBufferSharedMemory(Service* hid_handler,
                                               SharedMemory* out_shmem) noexcept {
    if (!hid_handler || !out_shmem) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Handle shm_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &shm_handle;

    Result rc = serviceDispatchImpl(hid_handler, 100, nullptr, 0, nullptr, 0, disp);
    if (R_FAILED(rc)) {
        return rc;
    }
    if (shm_handle == INVALID_HANDLE) {
        return MAKERESULT(Module_Libnx, LibnxError_NotFound);
    }

    shmemLoadRemote(out_shmem, shm_handle, kHidReportShmSize, Perm_Rw);
    rc = shmemMap(out_shmem);
    if (R_FAILED(rc)) {
        shmemClose(out_shmem);
        return rc;
    }
    return 0;
}

// HidHandler Cmd 101 (0x20d50 case 0x65, meta @0x346630): RegisterReportReceivedEvent
// Verified NSO metadata @0x346630: InRaw 0x04B {u32 client_id=0xFFFFFFFF}, pid=0
// -> OutRaw u32 client_id + 1 CopyHandle SystemEvent
inline Result btHidRegisterReportReceivedEvent(Service* hid_handler,
                                               uint32_t* out_client_id,
                                               Event* out_event,
                                               uint32_t client_id = 0xFFFFFFFFu) noexcept {
    if (!hid_handler || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint32_t assigned_id = 0;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(hid_handler, 101, &client_id, sizeof(client_id),
                                    &assigned_id, sizeof(assigned_id), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_client_id != nullptr) {
            *out_client_id = assigned_id;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// HidHandler Cmd 104 (0x20d50 case 0x68, meta @0x346696): SetReport
// InRaw 0x0cB BtWriteHidDataIn + InPointer payload buffer (Type-0x09)
inline Result btHidSetReport(Service* hid_handler,
                             uint8_t report_type,
                             uint64_t conn_key,
                             const void* data,
                             size_t size) noexcept {
    if (!hid_handler || !data || size == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtWriteHidDataIn in{};
    in.report_type = report_type;
    in.conn_key = conn_key;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{data, size};
    return serviceDispatchImpl(hid_handler, 104, &in, sizeof(in), nullptr, 0, disp);
}

// HidHandler Cmd 105 (0x20d50 case 0x69, meta @0x3466b8): GetReport
// Verified NSO metadata @0x3466b8: InRaw 0x0cB BtGetReportIn {u8 report_type, u8 report_id, pad[2], u64 conn_key}
inline Result btHidGetReport(Service* hid_handler,
                             uint8_t report_type,
                             uint8_t report_id,
                             uint64_t conn_key) noexcept {
    if (!hid_handler) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtGetReportIn in{};
    in.report_type = report_type;
    in.report_id = report_id;
    in.conn_key = conn_key;

    SfDispatchParams disp{};
    return serviceDispatchImpl(hid_handler, 105, &in, sizeof(in), nullptr, 0, disp);
}

// HidHandler Cmd 106 (0x20d50 case 0x6a, meta @0x3466da): WriteHidData
// InRaw 0x0cB BtWriteHidDataIn + InPointer payload buffer (Type-0x09)
inline Result btHidWriteHidData(Service* hid_handler,
                                uint8_t report_type,
                                uint64_t conn_key,
                                const void* data,
                                size_t size) noexcept {
    if (!hid_handler || !data || size == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtWriteHidDataIn in{};
    in.report_type = report_type;
    in.conn_key = conn_key;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{data, size};
    return serviceDispatchImpl(hid_handler, 106, &in, sizeof(in), nullptr, 0, disp);
}

// ============================================================================
// 1a. bt:sys Core Session (Cmd 0, 0x10bc0) — BLE Scan, Connect, Bond & GATT Discovery
//     Verified against 040000000000000b/main .rodata ServerMessageRuntimeMetadata
// ============================================================================

// Core Cmd 308 (0x17330, meta @0x3459f8): RegisterBleScanTransferMemory
// InRaw 0x10B {u64 size (page-aligned), u64 pid} + in_send_pid=true + 1 CopyHandle (TransferMemory)
inline Result btCoreRegisterBleScanTransferMemory(Service* core,
                                                  const TransferMemory* tmem) noexcept {
    if (!core || !tmem || tmem->handle == INVALID_HANDLE ||
        tmem->size == 0 || (tmem->size & 0xFFFu) != 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint64_t size;
        uint64_t pid;
    } in{static_cast<uint64_t>(tmem->size), btSelfPid()};
    static_assert(sizeof(in) == 0x10);

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.in_num_handles = 1;
    disp.in_handles[0] = tmem->handle;
    return serviceDispatchImpl(core, 308, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 315 (0x17e30, meta @0x345aa2): AcquireBleScanEvent
// InRaw 0x10B {i32 slot_id (-1), u32 pad, u64 pid} + in_send_pid=true -> OutRaw i32 + CopyHandle
inline Result btCoreAcquireBleScanEvent(Service* core,
                                        int32_t* out_slot_id,
                                        Event* out_event,
                                        int32_t slot_id = -1) noexcept {
    if (!core || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        int32_t slot_id;
        uint32_t pad;
        uint64_t pid;
    } in{slot_id, 0u, btSelfPid()};
    static_assert(sizeof(in) == 0x10);

    int32_t assigned_slot = -1;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(core, 315, &in, sizeof(in),
                                    &assigned_slot, sizeof(assigned_slot), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_slot_id != nullptr) {
            *out_slot_id = assigned_slot;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// Core Cmd 306 (0x16ff0, meta @0x3459b4): AddBleServiceUuidFilter (auto-starts LE scan)
// InRaw 0x30B BleScanUuidFilterIn + in_send_pid=true
inline Result btCoreAddBleServiceUuidFilter(Service* core,
                                            const BleUuid& value,
                                            const BleUuid& mask) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleScanUuidFilterIn in{};
    in.val = value;
    in.mask = mask;
    in.pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 306, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 307 (0x17190, meta @0x3459d6): RemoveBleServiceUuidFilter (stops LE scan when empty)
// InRaw 0x30B BleScanUuidFilterIn + in_send_pid=true
inline Result btCoreRemoveBleServiceUuidFilter(Service* core,
                                               const BleUuid& value,
                                               const BleUuid& mask) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleScanUuidFilterIn in{};
    in.val = value;
    in.mask = mask;
    in.pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 307, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 314 (0x17bf0, meta @0x345a80): PopBleScanResults (bank 3 Service UUID filter)
// InRaw 0x30B BleScanUuidFilterIn + in_send_pid=true + OutMapAlias (0x06) N*0x682B -> OutRaw u32 count
inline Result btCorePopBleScanResults(Service* core,
                                      const BleUuid& value,
                                      const BleUuid& mask,
                                      BleScanResult* out_results,
                                      size_t max_results,
                                      uint32_t* out_count) noexcept {
    if (!core || !out_results || max_results == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    BleScanUuidFilterIn in{};
    in.val = value;
    in.mask = mask;
    in.pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_results, max_results * sizeof(BleScanResult)};
    return serviceDispatchImpl(core, 314, &in, sizeof(in), out_count, sizeof(*out_count), disp);
}

// Core Cmd 300 (0x12c, 0x164b0 -> +0x1a8, meta @0x3458e8): AddBleMfgDataFilter
// Registers Manufacturer Specific Data (AD 0xFF) active BLE scan filter (e.g. Palma 0x0553).
// InRaw 0x08B {u64 pid = btSelfPid()} + in_send_pid=true + 2x InPointer (0x09) {value[1..29], mask[1..29]} -> OutRaw 0B.
inline Result btCoreAddBleMfgDataFilter(Service* bt_core,
                                        const uint8_t* value,
                                        size_t value_len,
                                        const uint8_t* mask,
                                        size_t mask_len) noexcept {
    if (!bt_core || !value || !mask ||
        value_len == 0u || value_len > 29u ||
        mask_len == 0u || mask_len > 29u ||
        value_len != mask_len) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const uint64_t pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{value, value_len};
    disp.buffers[1] = SfBuffer{mask, mask_len};
    return serviceDispatchImpl(bt_core, 300, &pid, sizeof(pid), nullptr, 0, disp);
}

// Core Cmd 301 (0x12d, 0x16690 -> +0x1b0, meta @0x34590a): RemoveBleMfgDataFilter
// InRaw 0x08B {u64 pid = btSelfPid()} + in_send_pid=true + 2x InPointer (0x09) {value[1..29], mask[1..29]} -> OutRaw 0B.
inline Result btCoreRemoveBleMfgDataFilter(Service* bt_core,
                                           const uint8_t* value,
                                           size_t value_len,
                                           const uint8_t* mask,
                                           size_t mask_len) noexcept {
    if (!bt_core || !value || !mask ||
        value_len == 0u || value_len > 29u ||
        mask_len == 0u || mask_len > 29u ||
        value_len != mask_len) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const uint64_t pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{value, value_len};
    disp.buffers[1] = SfBuffer{mask, mask_len};
    return serviceDispatchImpl(bt_core, 301, &pid, sizeof(pid), nullptr, 0, disp);
}

// Core Cmd 311 (0x137, 0x17510 -> +0x1f0, meta @0x345a1a): PopBleMfgDataScanResults
// InRaw 0x08B {u64 pid = btSelfPid()} + in_send_pid=true
// + OutMapAlias (0x06) N*0x682B BleScanResult + 2x InPointer (0x09) {value[1..29], mask[1..29]}
// -> OutRaw u32 count.
inline Result btCorePopBleMfgDataScanResults(Service* bt_core,
                                             const uint8_t* value,
                                             size_t value_len,
                                             const uint8_t* mask,
                                             size_t mask_len,
                                             BleScanResult* out_results,
                                             size_t max_results,
                                             uint32_t* out_count) noexcept {
    if (!bt_core || !value || !mask ||
        value_len == 0u || value_len > 29u ||
        mask_len == 0u || mask_len > 29u ||
        value_len != mask_len ||
        !out_results || max_results == 0u || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0u;
    const uint64_t pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_Out;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffer_attrs.attr2 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{out_results, max_results * sizeof(BleScanResult)};
    disp.buffers[1] = SfBuffer{value, value_len};
    disp.buffers[2] = SfBuffer{mask, mask_len};
    return serviceDispatchImpl(bt_core, 311, &pid, sizeof(pid), out_count, sizeof(*out_count), disp);
}

inline constexpr uint8_t kBleApcfAddrTypeAny = 2u; // APCF wildcard address type (used by 0013 on Cmd 316)

inline constexpr bool isValidBleApcfAddrType(uint8_t addr_type) noexcept {
    return addr_type <= kBleApcfAddrTypeAny;
}

// Core Cmd 304 (0x130, 0x16c30 -> +0x1c8 -> 0xcae80, meta @0x345970): AddBleWakeMfgDataFilter
// Registers Manufacturer Specific Data (AD 0xFF) filter in DAT_004227f0 Slot 2 (flags=1, sleep-wake).
// Slot 2 uses feature_selection=0x0021 (BD_ADDR | MfgData) with filter_logic_type=1 (AND) and
// list_logic_type=0 (OR across entries), so Xbox BLE wake requires both Cmd 304 + Cmd 316.
// InRaw 0x08B {u64 pid} + in_send_pid=true + 2x InPointer (0x09) {value[1..29], mask[1..29]} -> OutRaw 0B.
inline Result btCoreAddBleWakeMfgDataFilter(Service* core,
                                            const uint8_t* value,
                                            size_t value_len,
                                            const uint8_t* mask,
                                            size_t mask_len) noexcept {
    if (!core || !value || !mask ||
        value_len == 0u || value_len > 29u ||
        mask_len == 0u || mask_len > 29u ||
        value_len != mask_len) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const uint64_t pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{value, value_len};
    disp.buffers[1] = SfBuffer{mask, mask_len};
    return serviceDispatchImpl(core, 304, &pid, sizeof(pid), nullptr, 0, disp);
}

// Core Cmd 316 (0x13c, 0x18050 -> 0xb89a0 -> 0xcbd40, meta @0x345ac4): AddBleWakeBdAddrFilter
// Registers BD_ADDR in DAT_004227f0 Slot 2 (flags=1, sleep-wake BLE APCF whitelist)
// InRaw 0x10B BleBdAddrFilterIn + in_send_pid=true -> OutRaw 0B
// Note: Unlike ConnectBle (<= 1), Cmd 316 forwards addr_type verbatim to APCF 0xFD57 subcmd 0x02
// (0013 itself passes addr_type=2 = kBleApcfAddrTypeAny).
inline Result btCoreAddBleWakeBdAddrFilter(Service* core,
                                           const uint8_t bd_addr[6],
                                           uint8_t addr_type = 0) noexcept {
    if (!core || !bd_addr || !isValidBleApcfAddrType(addr_type)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleBdAddrFilterIn in{};
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.addr_type = addr_type;
    in.pad = 0u;
    in.pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 316, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 317 (0x13d, 0x181f0 -> 0xb8a30 -> 0xcc280, meta @0x345ae6): RemoveBleWakeBdAddrFilter
// Removes BD_ADDR from DAT_004227f0 Slot 2 (sleep-wake BLE APCF whitelist)
// InRaw 0x10B BleBdAddrFilterIn + in_send_pid=true -> OutRaw 0B
inline Result btCoreRemoveBleWakeBdAddrFilter(Service* core,
                                              const uint8_t bd_addr[6],
                                              uint8_t addr_type = 0) noexcept {
    if (!core || !bd_addr || !isValidBleApcfAddrType(addr_type)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleBdAddrFilterIn in{};
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.addr_type = addr_type;
    in.pad = 0u;
    in.pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 317, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 350 (0x15e, 0x18390 -> 0xb8ac0 -> 0xce650 -> 0x10ece0, meta @0x345b08): GetLocalBleAddresses
// Returns both Switch 2 BT controllers' local LE BD_ADDRs ([0] = ctrl 0, [1] = ctrl 1 = conn_id & 0xFF)
// InRaw 0x08B {u64 pid} + in_send_pid=true + OutPointer (0x0A) N*7B BleLocalAddress -> OutRaw u32 count
inline Result btCoreGetLocalBleAddresses(Service* core,
                                         BleLocalAddress* out_addrs,
                                         size_t max_addrs,
                                         uint32_t* out_count) noexcept {
    if (!core || !out_addrs || max_addrs == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    uint64_t pid = btSelfPid();

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_addrs, max_addrs * sizeof(BleLocalAddress)};
    return serviceDispatchImpl(core, 350, &pid, sizeof(pid), out_count, sizeof(*out_count), disp);
}

// Core Cmd 360 (0x185b0, meta @0x345b2a): AcquireBleConnectionEvent
// InRaw 0x10B {i32 slot_id (-1), u32 pad, u64 pid=0} + in_send_pid=true -> OutRaw i32 + CopyHandle
// Passes pid=0ULL (matching 0013 Joy-Con 2 / Pro 2): 000b:0xce710 registers per-session node pointer,
// never colliding with 0013, and exempts BLE connections from 000b:0x153200 applet-switch disconnect.
inline Result btCoreAcquireBleConnectionEvent(Service* core,
                                              int32_t* out_slot_id,
                                              Event* out_event,
                                              int32_t slot_id = -1) noexcept {
    if (!core || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        int32_t slot_id;
        uint32_t pad;
        uint64_t pid;
    } in{slot_id, 0u, 0ULL};
    static_assert(sizeof(in) == 0x10);

    int32_t assigned_slot = -1;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(core, 360, &in, sizeof(in),
                                    &assigned_slot, sizeof(assigned_slot), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_slot_id != nullptr) {
            *out_slot_id = assigned_slot;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// Core Cmd 361 (0x187d0, meta @0x345b4c): ConnectBle
// InRaw 0x18B BleConnectIn (interval_param must be even and in 2..400, e.g. 6; pid=0ULL) + in_send_pid=true
// CRITICAL (000b:0x153200): pid=0ULL sets slot.owner_pid=0 (matching 0013 Joy-Con 2 / Pro 2) so
// AppletResourceUserEventHandler never sends HCI_Disconnect(0x13) on .nro exit or applet switch.
// Guard: addr_type MUST be <= 1 (000b:0x273120 @ 0x2732fc aborts 2162-0002 if > 1).
inline Result btCoreConnectBle(Service* core,
                               const uint8_t bd_addr[6],
                               uint8_t addr_type,
                               uint16_t interval_param = kBleConnectIntervalDefault) noexcept {
    if (!core || !bd_addr || !isValidBleAddrType(addr_type)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    if (interval_param < kBleConnectIntervalMin ||
        interval_param > kBleConnectIntervalMax ||
        (interval_param & 1u) != 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleConnectIn in{};
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.addr_type = addr_type;
    in.interval_param = interval_param;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 361, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 363 (0x18b30, meta @0x345b90): GetBleConnectionInfoList
// InRaw 0x08B {u64 pid=0} + in_send_pid=true + OutPointer (0x0A) N*0x10B -> OutRaw u32 count
// Note: pid=0ULL also lists 0013 Joy-Con 2 / Pro 2 links — callers MUST strictly filter by bd_addr/conn_id!
inline Result btCoreGetBleConnectionInfoList(Service* core,
                                             BleConnectionInfo* out_list,
                                             size_t max_entries,
                                             uint32_t* out_count) noexcept {
    if (!core || !out_list || max_entries == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    uint64_t pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_list, max_entries * sizeof(BleConnectionInfo)};
    return serviceDispatchImpl(core, 363, &pid, sizeof(pid), out_count, sizeof(*out_count), disp);
}

// Core Cmd 364 (0x18d30, meta @0x345bb2): DisconnectBle
// InRaw 0x10B {u64 connection_id, u64 pid=0} + in_send_pid=true (000b:0x917a0 matches slot.owner_pid == in.pid)
inline Result btCoreDisconnectBle(Service* core, uint64_t connection_id) noexcept {
    if (!core || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint64_t connection_id;
        uint64_t pid;
    } in{connection_id, 0ULL};
    static_assert(sizeof(in) == 0x10);

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 364, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 0x2774 (10100, 0x1f400 -> 0x16e1f0 -> btp +0x6b0 -> 0x278460, meta @0x3463ee):
// EnableBleEncryption (uses pre-stored LTK in DAT_004f6df0; NOT SMP pairing!)
// InRaw 0x10B {u64 connection_id, u64 pid=0} + in_send_pid=true
inline Result btCoreEnableBleEncryption(Service* core, uint64_t connection_id) noexcept {
    if (!core || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint64_t connection_id;
        uint64_t pid;
    } in{connection_id, 0ULL};
    static_assert(sizeof(in) == 0x10);

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 0x2774, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 0x2775 (10101, 0x1f590 -> 0xd3320, meta @0x346410): IsBleEncrypted
// Returns entry+0x1a8 == 1 (verified against hid 0013:0x95ce0)
// InRaw 0x10B {u64 connection_id, u64 pid=0} + in_send_pid=true -> OutRaw u8 bool
inline Result btCoreIsBleEncrypted(Service* core,
                                   uint64_t connection_id,
                                   bool* out_encrypted) noexcept {
    if (!core || !out_encrypted || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint64_t connection_id;
        uint64_t pid;
    } in{connection_id, 0ULL};
    static_assert(sizeof(in) == 0x10);

    uint8_t encrypted = 0;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    Result rc = serviceDispatchImpl(core, 0x2775, &in, sizeof(in), &encrypted, sizeof(encrypted), disp);
    if (R_SUCCEEDED(rc)) {
        *out_encrypted = (encrypted != 0);
    }
    return rc;
}

// Core Cmd 0x2776 (10102, 0x1f740 -> 0xd3800, meta @0x346432): IsBleEncryptionInProgress
// Returns (entry+0x199 == 1) || pending_start
// InRaw 0x10B {u64 connection_id, u64 pid=0} + in_send_pid=true -> OutRaw u8 bool
inline Result btCoreIsBleEncryptionInProgress(Service* core,
                                              uint64_t connection_id,
                                              bool* out_in_progress) noexcept {
    if (!core || !out_in_progress || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint64_t connection_id;
        uint64_t pid;
    } in{connection_id, 0ULL};
    static_assert(sizeof(in) == 0x10);

    uint8_t in_prog = 0;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    Result rc = serviceDispatchImpl(core, 0x2776, &in, sizeof(in), &in_prog, sizeof(in_prog), disp);
    if (R_SUCCEEDED(rc)) {
        *out_in_progress = (in_prog != 0);
    }
    return rc;
}

// Note: Core Cmd 0x2777 (10103) is unimplemented in Switch 2 23.0.1 (0x10bc0 returns 0x1ba0a).
// BLE bonds are persisted in RAM (DAT_004414b8) and on SD at /kaihen/controllers/ble_bonds.bin,
// then restored into RAM on boot via Cmd 0x2778 (10104).

// Core Cmd 0x2778 (10104, 0x1f8f0, meta @0x346454): RestoreBleBond
// InRaw 0x30B BleRestoreBondIn {BleBondRecord (0x28B), u64 pid=0} + in_send_pid=true
inline Result btCoreRestoreBleBond(Service* core, const BleBondRecord& record) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleRestoreBondIn in{};
    in.record = record;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 0x2778, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 0x2779 (10105, 0x1fa80, meta @0x346476): RemoveBleBond
// InRaw 0x10B {u8 bd_addr[6], u8 pad[2], u64 pid=0} + in_send_pid=true
inline Result btCoreRemoveBleBond(Service* core, const uint8_t bd_addr[6]) noexcept {
    if (!core || !bd_addr) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        uint8_t bd_addr[6];
        uint8_t pad[2];
        uint64_t pid;
    } in{};
    static_assert(sizeof(in) == 0x10);
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 0x2779, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 0x277a (10106, 0x1fc10, meta @0x346498): ClearBleBonds
// InRaw 0x08B {u64 pid=0} + in_send_pid=true
inline Result btCoreClearBleBonds(Service* core) noexcept {
    if (!core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint64_t pid = 0ULL;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 0x277a, &pid, sizeof(pid), nullptr, 0, disp);
}

// Core Cmd 0x277b (10107, 0x1fd90, meta @0x3464ba): AcquireBleSecurityEvent
// InRaw 0x10B {i32 slot_id (-1), u32 pad, u64 pid=0} + in_send_pid=true -> OutRaw i32 + CopyHandle
inline Result btCoreAcquireBleSecurityEvent(Service* core,
                                            int32_t* out_slot_id,
                                            Event* out_event,
                                            int32_t slot_id = -1) noexcept {
    if (!core || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        int32_t slot_id;
        uint32_t pad;
        uint64_t pid;
    } in{slot_id, 0u, 0ULL};
    static_assert(sizeof(in) == 0x10);

    int32_t assigned_slot = -1;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(core, 0x277b, &in, sizeof(in),
                                    &assigned_slot, sizeof(assigned_slot), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_slot_id != nullptr) {
            *out_slot_id = assigned_slot;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// Core Cmd 402 (0x192, 0x19b70 -> 0xedd40 -> 0x294330, meta @0x345cc2): ExchangeGattMtu
// InRaw 0x20B BleGattExchangeMtuIn (pid=0) + in_send_pid=true -> OutRaw 0B
// Without Cmd 402, 000b:0x2a1e80 clamps incoming ATT notifications to 20 bytes.
inline Result btCoreExchangeGattMtu(Service* core,
                                    uint64_t connection_id,
                                    uint16_t mtu = kBleGattDefaultMtu,
                                    uint64_t timeout_ns = kBleGattMtuTimeoutNs) noexcept {
    if (!core || connection_id == 0 || connection_id == kBleGattEmptyConnectionId || mtu < 23u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    if (timeout_ns == 0ULL) {
        timeout_ns = kBleGattMtuTimeoutNs;
    } else if (timeout_ns > kBleGattDiscoverMaxTimeoutNs) {
        timeout_ns = kBleGattDiscoverMaxTimeoutNs;
    }
    BleGattExchangeMtuIn in{};
    in.mtu = mtu;
    in.conn_id = connection_id;
    in.timeout_ns = timeout_ns;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 402, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 403 (0x19d10, meta @0x345ce4): AcquireGattDiscoveryEvent
// InRaw 0x10B {i32 slot_id (-1), u32 pad, u64 pid=0} + in_send_pid=true -> OutRaw i32 + CopyHandle
inline Result btCoreAcquireGattDiscoveryEvent(Service* core,
                                              int32_t* out_slot_id,
                                              Event* out_event,
                                              int32_t slot_id = -1) noexcept {
    if (!core || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    struct {
        int32_t slot_id;
        uint32_t pad;
        uint64_t pid;
    } in{slot_id, 0u, 0ULL};
    static_assert(sizeof(in) == 0x10);

    int32_t assigned_slot = -1;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(core, 403, &in, sizeof(in),
                                    &assigned_slot, sizeof(assigned_slot), disp);
    if (R_SUCCEEDED(rc)) {
        if (out_slot_id != nullptr) {
            *out_slot_id = assigned_slot;
        }
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// Core Cmd 405 (0x1a0e0 -> 0xb8c30 -> 0xede00 -> 0x294a80, meta @0x345d28): DiscoverGattServices
// InRaw 0x18B {u64 conn_id, u64 timeout_ns, u64 pid=0} + in_send_pid=true
// CRITICAL: +0x08 is the ATT response timeout in nanoseconds (passed to 0x212f80 -> 0x9c000).
// Passing 0ULL arms a 0-ns timer that expires immediately, wipes discovered services (0x2991c0),
// and signals gatt_disc_event with count=0! Clamp 0ULL -> kBleGattDiscoverDefaultTimeoutNs (5 s).
inline Result btCoreDiscoverGattServices(Service* core,
                                         uint64_t connection_id,
                                         uint64_t timeout_ns = kBleGattDiscoverDefaultTimeoutNs) noexcept {
    if (!core || connection_id == 0 || connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    if (timeout_ns == 0ULL) {
        timeout_ns = kBleGattDiscoverDefaultTimeoutNs;
    } else if (timeout_ns > kBleGattDiscoverMaxTimeoutNs) {
        timeout_ns = kBleGattDiscoverMaxTimeoutNs;
    }
    struct {
        uint64_t conn_id;
        uint64_t timeout_ns;
        uint64_t pid;
    } in{connection_id, timeout_ns, 0ULL};
    static_assert(sizeof(in) == 0x18);

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(core, 405, &in, sizeof(in), nullptr, 0, disp);
}

// Core Cmd 406 (0x1a270, meta @0x345d4a): GetGattServices
// InRaw 0x18B BleGattGetServicesIn (pid=0) + in_send_pid=true + OutPointer (0x0A) N*0x18B -> OutRaw u32 count
inline Result btCoreGetGattServices(Service* core,
                                    uint64_t connection_id,
                                    int32_t start_idx,
                                    BleGattService* out_services,
                                    size_t max_services,
                                    uint32_t* out_count) noexcept {
    if (!core || !out_services || max_services == 0 || !out_count ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId || start_idx < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    BleGattGetServicesIn in{};
    in.conn_id = connection_id;
    in.start_idx = start_idx;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_services, max_services * sizeof(BleGattService)};
    return serviceDispatchImpl(core, 406, &in, sizeof(in), out_count, sizeof(*out_count), disp);
}

// Core Cmd 407 (0x1a4a0, meta @0x345d6c): GetGattCharacteristics
// InRaw 0x18B BleGattGetCharsIn (pid=0) + in_send_pid=true + OutPointer (0x0A) N*0x1cB -> OutRaw u32 count
inline Result btCoreGetGattCharacteristics(Service* core,
                                           uint64_t connection_id,
                                           uint16_t svc_start_handle,
                                           int32_t start_idx,
                                           BleGattCharacteristic* out_chars,
                                           size_t max_chars,
                                           uint32_t* out_count) noexcept {
    if (!core || !out_chars || max_chars == 0 || !out_count ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId || start_idx < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    BleGattGetCharsIn in{};
    in.svc_start_handle = svc_start_handle;
    in.conn_id = connection_id;
    in.start_idx = start_idx;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_chars, max_chars * sizeof(BleGattCharacteristic)};
    return serviceDispatchImpl(core, 407, &in, sizeof(in), out_count, sizeof(*out_count), disp);
}

// Core Cmd 408 (0x1a6e0, meta @0x345d8e): GetGattDescriptors
// InRaw 0x18B BleGattGetDescsIn (pid=0) + in_send_pid=true + OutPointer (0x0A) N*0x18B -> OutRaw u32 count
inline Result btCoreGetGattDescriptors(Service* core,
                                       uint64_t connection_id,
                                       uint16_t char_decl_handle,
                                       int32_t start_idx,
                                       BleGattDescriptor* out_descs,
                                       size_t max_descs,
                                       uint32_t* out_count) noexcept {
    if (!core || !out_descs || max_descs == 0 || !out_count ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId || start_idx < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    BleGattGetDescsIn in{};
    in.char_decl_handle = char_decl_handle;
    in.conn_id = connection_id;
    in.start_idx = start_idx;
    in.pid = 0ULL;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_descs, max_descs * sizeof(BleGattDescriptor)};
    return serviceDispatchImpl(core, 408, &in, sizeof(in), out_count, sizeof(*out_count), disp);
}

// ============================================================================
// 1a-2. bt:sys IGattClient (Cmd 2, 0x22070, vtable 0x3dc7e0) — GATT I/O & Notify
//       Verified against 040000000000000b/main .rodata ServerMessageRuntimeMetadata
// ============================================================================

// IGattClient Cmd 1 (0x22070, meta @0x3467a6): RegisterClient
// InRaw 0x04B {i32 client_id (-1 to alloc)} -> OutRaw i32 client_id + 1 CopyHandle SystemEvent
inline Result btGattRegisterClient(Service* gatt,
                                   int32_t* out_client_id,
                                   Event* out_event,
                                   int32_t client_id = -1) noexcept {
    if (!gatt || !out_client_id || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    int32_t assigned_id = -1;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(gatt, 1, &client_id, sizeof(client_id),
                                    &assigned_id, sizeof(assigned_id), disp);
    if (R_SUCCEEDED(rc)) {
        *out_client_id = assigned_id;
        if (ev_handle != INVALID_HANDLE) {
            eventLoadRemote(out_event, ev_handle, true);
        }
    }
    return rc;
}

// IGattClient Cmd 3 (0x22070, meta @0x3467ea): UnregisterClient
// InRaw 0x04B {i32 client_id} -> OutRaw i32 (-1)
inline Result btGattUnregisterClient(Service* gatt,
                                     int32_t client_id,
                                     int32_t* out_status = nullptr) noexcept {
    if (!gatt || client_id < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    int32_t res_id = -1;
    SfDispatchParams disp{};
    Result rc = serviceDispatchImpl(gatt, 3, &client_id, sizeof(client_id),
                                    &res_id, sizeof(res_id), disp);
    if (R_SUCCEEDED(rc) && out_status != nullptr) {
        *out_status = res_id;
    }
    return rc;
}

// IGattClient Cmd 4 (0x22070, meta @0x34680c): SetServiceUuidFilter (MANDATORY before Cmd 5/14)
// InRaw 0x1cB BleGattSetServiceFilterIn -> OutRaw 0B
inline Result btGattSetServiceUuidFilter(Service* gatt,
                                         int32_t client_id,
                                         const BleUuid& service_uuid,
                                         bool enable = true) noexcept {
    if (!gatt || client_id < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattSetServiceFilterIn in{};
    in.enable = enable ? 1u : 0u;
    in.client_id = client_id;
    in.service_uuid = service_uuid;

    SfDispatchParams disp{};
    return serviceDispatchImpl(gatt, 4, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 5 (0x22070 -> 0x2273c mov w8, #0x210, meta @0x34682e): PopGattEvent
// InRaw 0x04B {i32 client_id} + OutFixedPointer (0x1A) 0x210B BleGattEvent -> OutRaw 0B
inline Result btGattPopGattEvent(Service* gatt,
                                 int32_t client_id,
                                 BleGattEvent* out_event) noexcept {
    if (!gatt || !out_event || client_id < 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_event = BleGattEvent{};
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{out_event, sizeof(*out_event)};
    return serviceDispatchImpl(gatt, 5, &client_id, sizeof(client_id), nullptr, 0, disp);
}

// IGattClient Cmd 6 (0x22070 -> 0x186450 -> 0x29ec00, meta @0x346850): ReadCharacteristic
// InRaw 0x24B BleGattReadCharIn -> OutRaw 0B (result arrives async as kBleGattEventCharRead)
inline Result btGattReadCharacteristic(Service* gatt,
                                       uint64_t connection_id,
                                       const BleGattCharacteristic& characteristic) noexcept {
    if (!gatt || connection_id == 0 || connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattReadCharIn in{};
    in.conn_id = connection_id;
    in.characteristic = characteristic;

    SfDispatchParams disp{};
    return serviceDispatchImpl(gatt, 6, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 7 (0x22070 case 7 @0x22a70 -> 0x186710 -> 0x29eec0, meta @0x346872): ReadLongCharacteristic
// InRaw 0x28B packed BleGattReadLongCharIn {u16 offset@+0x00, u16 pad, u64 conn_id@+0x04, ch@+0x0c} -> OutRaw 0B.
// Note: 000b:0x2a1040 automatically loops ATT Read Blob (0x0C) and delivers from byte 0; ALWAYS pass offset = 0.
inline Result btGattReadLongCharacteristic(Service* bt_gatt,
                                           uint64_t conn_id,
                                           const BleGattCharacteristic& ch,
                                           uint16_t offset = 0u) noexcept {
    if (!bt_gatt || conn_id == 0 || conn_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattReadLongCharIn in{};
    in.offset = offset;
    in.pad = 0u;
    in.conn_id = conn_id;
    in.characteristic = ch;

    SfDispatchParams disp{};
    return serviceDispatchImpl(bt_gatt, 7, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 8 (0x22070 -> 0x186820 -> 0x29f060, meta @0x346894): ReadDescriptor
// InRaw 0x20B BleGattReadDescIn -> OutRaw 0B (result arrives async as kBleGattEventDescRead)
inline Result btGattReadDescriptor(Service* gatt,
                                   uint64_t connection_id,
                                   const BleGattDescriptor& descriptor) noexcept {
    if (!gatt || connection_id == 0 || connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattReadDescIn in{};
    in.conn_id = connection_id;
    in.descriptor = descriptor;

    SfDispatchParams disp{};
    return serviceDispatchImpl(gatt, 8, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 10 (0x22070, meta @0x3468d8): WriteCharacteristic
// InRaw 0x28B BleGattWriteCharIn + InPointer (0x09) payload (1..512B) -> OutRaw 0B
inline Result btGattWriteCharacteristic(Service* gatt,
                                        uint64_t connection_id,
                                        const BleGattCharacteristic& characteristic,
                                        const void* data,
                                        size_t size,
                                        bool with_response = false,
                                        bool sync_no_rsp = true) noexcept {
    if (!gatt || !data || size == 0 || size > 512 || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattWriteCharIn in{};
    in.with_response = with_response ? 1u : 0u;
    in.sync_no_rsp = sync_no_rsp ? 1u : 0u;
    in.conn_id = connection_id;
    in.characteristic = characteristic;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{data, size};
    return serviceDispatchImpl(gatt, 10, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 12 (0x22070, meta @0x34691c): WriteDescriptor (e.g. CCCD 0x2902)
// InRaw 0x20B BleGattWriteDescIn + InPointer (0x09) payload (1..512B) -> OutRaw 0B
inline Result btGattWriteDescriptor(Service* gatt,
                                    uint64_t connection_id,
                                    const BleGattDescriptor& descriptor,
                                    const void* data,
                                    size_t size) noexcept {
    if (!gatt || !data || size == 0 || size > 512 || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattWriteDescIn in{};
    in.conn_id = connection_id;
    in.descriptor = descriptor;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{data, size};
    return serviceDispatchImpl(gatt, 12, &in, sizeof(in), nullptr, 0, disp);
}

// IGattClient Cmd 14 (0x22070, meta @0x346960): SetNotificationSubscription (local routing filter)
// InRaw 0x2cB BleGattSetNotifySubIn -> OutRaw 0B
inline Result btGattSetNotificationSubscription(Service* gatt,
                                                int32_t client_id,
                                                uint64_t connection_id,
                                                const BleGattCharacteristic& characteristic,
                                                bool enable = true) noexcept {
    if (!gatt || client_id < 0 || connection_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BleGattSetNotifySubIn in{};
    in.enable = enable ? 1u : 0u;
    in.client_id = client_id;
    in.conn_id = connection_id;
    in.characteristic = characteristic;

    SfDispatchParams disp{};
    return serviceDispatchImpl(gatt, 14, &in, sizeof(in), nullptr, 0, disp);
}

// ============================================================================
// 1b. btp:dbg CMIF IPC Wrappers (bluetooth.gen2 040000000000000b, 23.0.1)
//     Root Cmd 0 (0x169950 -> 0x17cc10) -> BTP Core Session (0x26050, JT 0x342cc0)
//     Verified cmd_ids & ServerMessageRuntimeMetadata:
//       Cmd 105 (0x069, 0x28f40, @0x347268): SendRawHciCommand     (InRaw 1B ctrl + OutFixedMapAlias 0x408B + InFixedMapAlias 0x408B)
//       Cmd 120 (0x078, 0x29c40, @0x3473bc): AcquireHciEvent       (InRaw u32=0xFFFFFFFF -> OutRaw u32 id + 1 CopyHandle)
//       Cmd 122 (0x07a, 0x29fa0, @0x347400): ReleaseHciEvent       (InRaw u32 id -> OutRaw u32 id)
//       Cmd 123 (0x07b, 0x2a110, @0x347422): AddHciEventCodeFilter (InRaw u32 id + InPointer u8 codes[N])
//       Cmd 128 (0x080, 0x2a900, @0x3474cc): ReadHciEvent          (InRaw 16B BtpReadHciEventIn + OutFixedMapAlias 0x408B -> OutRaw u64 seq)
//       Cmd 445 (0x1bd, 0x3a5d0, @0x348b60): RemoveBleLtk          (InRaw 6B bd_addr -> OutRaw 0B)
//       Cmd 612 (0x264, 0x3f5f0, @0x34926a): StartInquiry          (InRaw 0x06B)
//       Cmd 613 (0x265, 0x3f740, @0x34928c): StopInquiry           (InRaw 0x01B)
//       Cmd 614 (0x266, 0x3f880, @0x3492ae): IsInquiryActive       (InRaw 0x01B -> OutRaw 0x01B)
//       Cmd 615 (0x267, 0x3fa00, @0x3492d0): ReadDiscoveryResults  (InRaw 0x01B + OutMapAlias 0x204B*N -> OutRaw u32)
//       Cmd 651 (0x28b, 0x41340, @0x349512): CreateAclConnection   (InRaw 0x18B)
//       Cmd 696 (0x2b8, 0x447e0, @0x3499fc): WriteLinkKey          (InRaw 0x17B)
//       Cmd 697 (0x2b9, 0x44930, @0x349a1e): DeleteLinkKey         (InRaw 0x06B)
//       Cmd 698 (0x2ba, 0x44a80, @0x349a40): ReadLinkKeys          (OutPointer 0x17B*N -> OutRaw u32)
//       Cmd 736 (0x2e0, 0x45940, @0x349bb6): ClearEventFilter      (InRaw 0x01B controller_id)
//       Cmd 906 (0x38a, 0x49970, @0x34a1b0): OpenClassicHid        (InRaw 0x08B)
//       Cmd 907 (0x38b, 0x49ab0, @0x34a1d2): IsClassicHidOpened    (InRaw 0x08B -> OutRaw 0x01B)
//       Cmd 908 (0x38c, 0x49c20, @0x34a1f4): CloseClassicHid       (InRaw 0x08B)
//       Cmd 909 (0x38d, 0x49d60, @0x34a216): ConnectClassicHid     (InRaw 0x08B)
//       Cmd 910 (0x38e, 0x49ea0, @0x34a238): DisconnectClassicHid  (InRaw 0x08B)
// ============================================================================

inline Result btpDbgOpenRoot(Service* out_root) noexcept {
    if (!out_root) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    return smGetService(out_root, "btp:dbg");
}

// Root Cmd 0 (0x169950 -> 0x17cc10): Open BTP Core Session (639-entry vtable)
inline Result btpDbgOpenCoreSession(Service* btp_root, Service* out_core) noexcept {
    if (!btp_root || !out_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_core;
    return serviceDispatchImpl(btp_root, 0, nullptr, 0, nullptr, 0, disp);
}

// BTP Core Cmd 105 (0x069, 0x28f40 -> +0x108 -> 0xea450 -> 0x189350 -> 0x2baea0, meta @0x347268):
// SendRawHciCommand — transmits an HCI Command packet on ctrl=0 or ctrl=1 and awaits CC/CS/Loopback.
// InRaw 1B {u8 controller_id}, OutRaw 0B,
// Buf[0] = OutFixedMapAlias (0x16) 0x408B out_pkt, Buf[1] = InFixedMapAlias (0x15) 0x408B in_pkt.
// Guard: controller_id < 2, in_pkt.type == 0x01, 3 <= in_pkt.length <= 258 (000b:0x189350 aborts with udf #0x8006 otherwise!).
inline Result btpCoreSendRawHciCommand(Service* btp_core,
                                       uint8_t controller_id,
                                       const BtpRawHciPacket& in_pkt,
                                       BtpRawHciPacket* out_pkt) noexcept {
    if (!btp_core || !out_pkt || controller_id >= 2u ||
        in_pkt.type != kBtpRawHciPacketTypeCommand ||
        in_pkt.length < kBtpRawHciCmdMinLength ||
        in_pkt.length > kBtpRawHciCmdMaxLength) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_pkt = BtpRawHciPacket{};
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_Out | SfBufferAttr_FixedSize;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcMapAlias | SfBufferAttr_In | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{out_pkt, sizeof(*out_pkt)};
    disp.buffers[1] = SfBuffer{&in_pkt, sizeof(in_pkt)};
    return serviceDispatchImpl(btp_core, 105, &controller_id, sizeof(controller_id), nullptr, 0, disp);
}

// BTP Core Cmd 120 (0x078, 0x29c40 -> +0x158 -> 0xea500 -> 0x189600, meta @0x3473bc):
// AcquireHciEvent — allocates an HCI EventClientList slot (3 free slots on FW 23.0.1).
// InRaw 4B {u32 id = 0xFFFFFFFFu} -> OutRaw 4B {u32 assigned_id} + 1 CopyHandle SystemEvent (no in_send_pid).
inline Result btpCoreAcquireHciEvent(Service* btp_core,
                                     uint32_t* out_client_id,
                                     Handle* out_event_handle) noexcept {
    if (!btp_core || !out_client_id || !out_event_handle) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_client_id = 0xFFFFFFFFu;
    *out_event_handle = INVALID_HANDLE;

    const uint32_t in_id = 0xFFFFFFFFu;
    uint32_t assigned_id = 0xFFFFFFFFu;
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    const Result rc = serviceDispatchImpl(btp_core, 120, &in_id, sizeof(in_id),
                                          &assigned_id, sizeof(assigned_id), disp);
    if (R_SUCCEEDED(rc)) {
        *out_client_id = assigned_id;
        *out_event_handle = ev_handle;
    }
    return rc;
}

// BTP Core Cmd 122 (0x07a, 0x29fa0 -> +0x168 -> 0xea520 -> 0x189dc0, meta @0x347400):
// ReleaseHciEvent — frees an EventClientList slot acquired via Cmd 120 (ALWAYS call on exit/error/sleep!).
// InRaw 4B {u32 client_id} -> OutRaw 4B {u32 out_id}.
inline Result btpCoreReleaseHciEvent(Service* btp_core,
                                     uint32_t client_id,
                                     uint32_t* out_client_id = nullptr) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint32_t out_id = 0xFFFFFFFFu;
    SfDispatchParams disp{};
    const Result rc = serviceDispatchImpl(btp_core, 122, &client_id, sizeof(client_id),
                                          &out_id, sizeof(out_id), disp);
    if (R_SUCCEEDED(rc) && out_client_id != nullptr) {
        *out_client_id = out_id;
    }
    return rc;
}

// BTP Core Cmd 123 (0x07b, 0x2a110 -> +0x170 -> 0xea530 -> 0x18a010, meta @0x347422):
// AddHciEventCodeFilter — subscribes an HCI event client to specific HCI event codes.
// InRaw 4B {u32 client_id} + Buf[0] = InPointer (0x09) u8 codes[count] -> OutRaw 0B.
// Guard: codes != nullptr && count > 0 (000b:0x18a010 aborts with udf #0x8006 otherwise!).
inline Result btpCoreAddHciEventCodeFilter(Service* btp_core,
                                           uint32_t client_id,
                                           const uint8_t* codes,
                                           size_t count) noexcept {
    if (!btp_core || !codes || count == 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{codes, count};
    return serviceDispatchImpl(btp_core, 123, &client_id, sizeof(client_id), nullptr, 0, disp);
}

// BTP Core Cmd 128 (0x080, 0x2a900 -> +0x198 -> 0xea580 -> 0x18a380, meta @0x3474cc):
// ReadHciEvent — drains one matching HCI event packet from `controller_id`'s ring.
// InRaw 16B BtpReadHciEventIn -> OutRaw 8B {u64 next_seq} + Buf[0] = OutFixedMapAlias (0x16) 0x408B out_pkt.
// Returns kResultBtpHciEventEmpty (0x1f4aec) when ring has no unread matching events.
// Guard: controller_id < 2, out_next_seq != nullptr, out_pkt != nullptr (000b:0x18a380 aborts otherwise!).
inline Result btpCoreReadHciEvent(Service* btp_core,
                                  uint8_t controller_id,
                                  uint32_t client_id,
                                  uint64_t seq,
                                  uint64_t* out_next_seq,
                                  BtpRawHciPacket* out_pkt) noexcept {
    if (!btp_core || controller_id >= 2u || !out_next_seq || !out_pkt) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_pkt = BtpRawHciPacket{};
    BtpReadHciEventIn in{};
    in.controller_id = controller_id;
    in.client_id = client_id;
    in.seq = seq;

    uint64_t next_seq = seq;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_Out | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{out_pkt, sizeof(*out_pkt)};
    const Result rc = serviceDispatchImpl(btp_core, 128, &in, sizeof(in),
                                          &next_seq, sizeof(next_seq), disp);
    if (R_SUCCEEDED(rc)) {
        *out_next_seq = next_seq;
    }
    return rc;
}

// BTP Core Cmd 319 (0x13f, 0x2f570 -> +0x330 -> 0x1947c0 -> 0x2804e0, meta @0x347b92):
// ApcfSetFilteringParameters — configures MT3681 APCF slot (0..15; 000b only touches 0..3).
// InRaw 0x10B {u8 ctrl_idx, u8 rssi_high, u16 feature_selection, u16 list_logic_type, u16 pad,
//              u32 filter_index, u32 filter_logic_type} -> OutRaw u32 avail.
struct BtpApcfSetFilterParamsIn {
    uint8_t ctrl_idx{0};           // +0x00 (MUST be < 2; 000b:0x1947c0 aborts if >= 2)
    uint8_t rssi_high{0x80u};      // +0x01 (signed dBm threshold, 0x80 = -128)
    uint16_t feature_selection{0}; // +0x02 (0x0001 = Broadcaster BD_ADDR only)
    uint16_t list_logic_type{0};   // +0x04 (0x0000 = OR across entries)
    uint16_t pad{0};               // +0x06
    uint32_t filter_index{0};      // +0x08 (0..15; slot 4 is untouched by 000b)
    uint32_t filter_logic_type{0}; // +0x0c (0 = OR, 1 = AND)
};
static_assert(sizeof(BtpApcfSetFilterParamsIn) == 0x10, "BtpApcfSetFilterParamsIn must be 0x10 bytes");
static_assert(offsetof(BtpApcfSetFilterParamsIn, ctrl_idx) == 0x00);
static_assert(offsetof(BtpApcfSetFilterParamsIn, rssi_high) == 0x01);
static_assert(offsetof(BtpApcfSetFilterParamsIn, feature_selection) == 0x02);
static_assert(offsetof(BtpApcfSetFilterParamsIn, list_logic_type) == 0x04);
static_assert(offsetof(BtpApcfSetFilterParamsIn, filter_index) == 0x08);
static_assert(offsetof(BtpApcfSetFilterParamsIn, filter_logic_type) == 0x0c);

inline Result btpCoreApcfSetFilteringParameters(Service* btp_core,
                                                uint8_t ctrl_idx,
                                                uint32_t filter_index,
                                                uint16_t feature_selection,
                                                uint16_t list_logic_type,
                                                uint32_t filter_logic_type,
                                                uint8_t rssi_high,
                                                uint32_t* out_avail = nullptr) noexcept {
    if (!btp_core || ctrl_idx >= 2u || filter_index > 15u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpApcfSetFilterParamsIn in{};
    in.ctrl_idx = ctrl_idx;
    in.rssi_high = rssi_high;
    in.feature_selection = feature_selection;
    in.list_logic_type = list_logic_type;
    in.pad = 0u;
    in.filter_index = filter_index;
    in.filter_logic_type = filter_logic_type;

    uint32_t avail = 0;
    SfDispatchParams disp{};
    const Result rc = serviceDispatchImpl(btp_core, 319, &in, sizeof(in), &avail, sizeof(avail), disp);
    if (R_SUCCEEDED(rc) && out_avail) {
        *out_avail = avail;
    }
    return rc;
}

// BTP Core Cmd 320 (0x140, 0x2f6f0 -> +0x338 -> 0x194940 -> 0x2807e0 -> 0x2809c0, meta @0x347bb4):
// ApcfDeleteFilteringParameters — sends HCI 0xFD57 subcmd 0x01 Action=0x01 (Delete) for MT3681 APCF slot.
// InRaw 0x08B {u8 ctrl_idx, u8 pad[3], u32 filter_index} -> OutRaw u32 status/avail.
struct BtpApcfDeleteFilterParamsIn {
    uint8_t ctrl_idx{0};      // +0x00 (MUST be < 2; 000b:0x194940 aborts if >= 2)
    uint8_t pad[3]{};         // +0x01..+0x03
    uint32_t filter_index{0}; // +0x04 (0..15)
};
static_assert(sizeof(BtpApcfDeleteFilterParamsIn) == 0x08, "BtpApcfDeleteFilterParamsIn must be 0x08 bytes");
static_assert(offsetof(BtpApcfDeleteFilterParamsIn, ctrl_idx) == 0x00);
static_assert(offsetof(BtpApcfDeleteFilterParamsIn, filter_index) == 0x04);

inline Result btpCoreApcfDeleteFilteringParameters(Service* btp_core,
                                                   uint8_t ctrl_idx,
                                                   uint32_t filter_index,
                                                   uint32_t* out_status = nullptr) noexcept {
    if (!btp_core || ctrl_idx >= 2u || filter_index > 15u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpApcfDeleteFilterParamsIn in{};
    in.ctrl_idx = ctrl_idx;
    in.filter_index = filter_index;

    uint32_t status = 0;
    SfDispatchParams disp{};
    const Result rc = serviceDispatchImpl(btp_core, 320, &in, sizeof(in), &status, sizeof(status), disp);
    if (R_SUCCEEDED(rc) && out_status) {
        *out_status = status;
    }
    return rc;
}

// BTP Core Cmd 323 / 324 (0x143 / 0x144, 0x2fb70 / 0x2fcf0 -> +0x350 / +0x358 -> 0x194d40 -> 0x281620,
// meta @0x347c1a / @0x347c3c): ApcfAddBroadcasterAddress / ApcfRemoveBroadcasterAddress.
// InRaw 0x10B {u8 ctrl_idx, u8 bd_addr[6] (MSB-first; 0x281620 reverses onto HCI wire), u8 pad,
//              u32 filter_index, u32 addr_type (0=Public, 1=Random, 2=Any)} -> OutRaw u32 avail.
struct BtpApcfBroadcasterAddrIn {
    uint8_t ctrl_idx{0};      // +0x00 (MUST be < 2; 000b:0x194d40 aborts if >= 2)
    uint8_t bd_addr[6]{};     // +0x01..+0x06 (MSB-first)
    uint8_t pad{0};           // +0x07
    uint32_t filter_index{0}; // +0x08 (0..15)
    uint32_t addr_type{0};    // +0x0c (0=Public, 1=Random, 2=Any)
};
static_assert(sizeof(BtpApcfBroadcasterAddrIn) == 0x10, "BtpApcfBroadcasterAddrIn must be 0x10 bytes");
static_assert(offsetof(BtpApcfBroadcasterAddrIn, ctrl_idx) == 0x00);
static_assert(offsetof(BtpApcfBroadcasterAddrIn, bd_addr) == 0x01);
static_assert(offsetof(BtpApcfBroadcasterAddrIn, filter_index) == 0x08);
static_assert(offsetof(BtpApcfBroadcasterAddrIn, addr_type) == 0x0c);

inline Result btpCoreApcfAddBroadcasterAddress(Service* btp_core,
                                               uint8_t ctrl_idx,
                                               uint32_t filter_index,
                                               const uint8_t bd_addr[6],
                                               uint32_t addr_type,
                                               uint32_t* out_avail = nullptr) noexcept {
    if (!btp_core || !bd_addr || ctrl_idx >= 2u || filter_index > 15u || addr_type > 2u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpApcfBroadcasterAddrIn in{};
    in.ctrl_idx = ctrl_idx;
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.pad = 0u;
    in.filter_index = filter_index;
    in.addr_type = addr_type;

    uint32_t avail = 0;
    SfDispatchParams disp{};
    const Result rc = serviceDispatchImpl(btp_core, 323, &in, sizeof(in), &avail, sizeof(avail), disp);
    if (R_SUCCEEDED(rc) && out_avail) {
        *out_avail = avail;
    }
    return rc;
}

inline Result btpCoreApcfRemoveBroadcasterAddress(Service* btp_core,
                                                  uint8_t ctrl_idx,
                                                  uint32_t filter_index,
                                                  const uint8_t bd_addr[6],
                                                  uint32_t addr_type,
                                                  uint32_t* out_avail = nullptr) noexcept {
    if (!btp_core || !bd_addr || ctrl_idx >= 2u || filter_index > 15u || addr_type > 2u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpApcfBroadcasterAddrIn in{};
    in.ctrl_idx = ctrl_idx;
    std::memcpy(in.bd_addr, bd_addr, 6);
    in.pad = 0u;
    in.filter_index = filter_index;
    in.addr_type = addr_type;

    uint32_t avail = 0;
    SfDispatchParams disp{};
    const Result rc = serviceDispatchImpl(btp_core, 324, &in, sizeof(in), &avail, sizeof(avail), disp);
    if (R_SUCCEEDED(rc) && out_avail) {
        *out_avail = avail;
    }
    return rc;
}

// BTP Core Cmd 331 (0x14b, 0x30890 -> +0x390 -> 0x195bc0 -> 0x282b40 -> 0x282d30, meta @0x347d2a):
// ApcfAddManufacturerData — sends HCI 0xFD57 subcmd 0x06 Action=0x00 for MT3681 APCF slot.
// InRaw 0x08B {u8 ctrl_idx, u8 pad[3], u32 filter_index} (in_send_pid=false)
// + 2x InPointer (0x09) {val[1..29], mask[1..29]} (val_len == mask_len) -> OutRaw u32 avail.
// Guard: ctrl_idx < 2 && filter_index <= 15 && 1 <= val_len <= 29 && val_len == mask_len (000b:0x195bc0 aborts otherwise!).
struct BtpApcfMfgDataIn {
    uint8_t ctrl_idx{0};      // +0x00 (MUST be < 2)
    uint8_t pad[3]{};         // +0x01..+0x03
    uint32_t filter_index{0}; // +0x04 (0..15)
};
static_assert(sizeof(BtpApcfMfgDataIn) == 0x08, "BtpApcfMfgDataIn must be 0x08 bytes");
static_assert(offsetof(BtpApcfMfgDataIn, ctrl_idx) == 0x00);
static_assert(offsetof(BtpApcfMfgDataIn, filter_index) == 0x04);

inline Result btpCoreApcfAddManufacturerData(Service* btp_core,
                                             uint8_t ctrl_idx,
                                             uint32_t filter_index,
                                             const uint8_t* val,
                                             size_t val_len,
                                             const uint8_t* mask,
                                             size_t mask_len,
                                             uint32_t* out_avail = nullptr) noexcept {
    if (!btp_core || ctrl_idx >= 2u || filter_index > 15u ||
        !val || !mask ||
        val_len < 1u || val_len > 29u ||
        val_len != mask_len) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpApcfMfgDataIn in{};
    in.ctrl_idx = ctrl_idx;
    in.filter_index = filter_index;

    uint32_t avail = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffer_attrs.attr1 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{val, val_len};
    disp.buffers[1] = SfBuffer{mask, mask_len};
    const Result rc = serviceDispatchImpl(btp_core, 331, &in, sizeof(in), &avail, sizeof(avail), disp);
    if (R_SUCCEEDED(rc) && out_avail != nullptr) {
        *out_avail = avail;
    }
    return rc;
}

// BTP Core Cmd 347 (0x15b, 0x31fe0 -> +0x408 -> 0x1973c0 -> 0x268700 -> 0x2694e0 -> 0x261590,
// meta @0x347f28): CreateLeConnection (Legacy HCI 0x200d; supports ctrl=0 a0 and ctrl=1 a1).
// InRaw 0x1aB BtpCreateLeConnectionIn (bd_addr MSB-first, own_addr_type=0 Public) -> OutRaw 0B.
inline Result btpCoreConnectBleCtrl0(Service* btp_core,
                                     const uint8_t bd_addr[6],
                                     uint8_t peer_addr_type,
                                     uint8_t own_addr_type = 0u) noexcept {
    if (!btp_core || !bd_addr || peer_addr_type > 1u || own_addr_type > 1u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const BtpCreateLeConnectionIn in =
        makeBtpCreateLeConnectionIn(0u, bd_addr, peer_addr_type, own_addr_type);
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 347, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 348 (0x15c, 0x32150 -> +0x410 -> 0x197540 -> 0x269d00, meta @0x347f4a):
// CancelCreateLeConnection — cancels an in-flight Legacy HCI 0x200d Create Connection on ctrl=0.
// InRaw 0B -> OutRaw 0B.
inline Result btpCoreCancelConnectBle(Service* btp_core) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 348, nullptr, 0, nullptr, 0, disp);
}

// BTP Core Cmd 349 (0x15d, 0x32260 -> +0x418 -> 0x197660 -> 0x26a5c0 -> 0x26aba0, meta @0x347f6c):
// DisconnectLe — sends HCI 0x0406 Disconnect on ctrl=0 or ctrl=1 BLE connection_id.
// InRaw 0x0cB BtpDisconnectLeIn (+0x00 u8 reason, +0x04 u64 conn_id) -> OutRaw 0B.
inline Result btpCoreDisconnectBle(Service* btp_core,
                                   uint64_t conn_id,
                                   uint8_t reason = 0x13u) noexcept {
    if (!btp_core || conn_id == 0 || conn_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const BtpDisconnectLeIn in = makeBtpDisconnectLeIn(conn_id, reason);
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 349, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 350 (0x15e, 0x323a0 -> +0x420 -> 0x197790 -> 0x26aca0, meta @0x347f8e):
// GetLeConnectionList — OutPointer (0x0A) N*0x10B BtpLeConnectionInfo (both ctrl=0 and ctrl=1) -> OutRaw u32 count.
// Guard: out_list != nullptr && max_entries >= 1 (000b:0x197790 aborts with 0x8006 on null/zero!).
inline Result btpCoreGetLeConnectionList(Service* btp_core,
                                         BtpLeConnectionInfo* out_list,
                                         size_t max_entries,
                                         uint32_t* out_count) noexcept {
    if (!btp_core || !out_list || max_entries == 0u || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0u;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_list, max_entries * sizeof(BtpLeConnectionInfo)};
    return serviceDispatchImpl(btp_core, 350, nullptr, 0, out_count, sizeof(*out_count), disp);
}

// BTP Core Cmd 435 (0x1b3, 0x39b80 -> +0x6b0 -> 0x278460, meta @0x348a72): EnableBleEncryption
// InRaw 0x08B {u64 conn_id} -> OutRaw 0B (encrypts using LTK stored in DAT_004f6df0)
inline Result btpCoreEnableBleEncryption(Service* btp_core, uint64_t connection_id) noexcept {
    if (!btp_core || connection_id == 0 || connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 435, &connection_id, sizeof(connection_id), nullptr, 0, disp);
}

// BTP Core Cmd 437 (0x1b5, 0x39cc0 -> +0x6b8 -> 0x279ae0, meta @0x348a94): IsBleEncrypted
// InRaw 0x08B {u64 conn_id} -> OutRaw u8 bool
inline Result btpCoreIsBleEncrypted(Service* btp_core,
                                    uint64_t connection_id,
                                    bool* out_encrypted) noexcept {
    if (!btp_core || !out_encrypted || connection_id == 0 ||
        connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t encrypted = 0;
    SfDispatchParams disp{};
    Result rc = serviceDispatchImpl(btp_core, 437, &connection_id, sizeof(connection_id),
                                    &encrypted, sizeof(encrypted), disp);
    if (R_SUCCEEDED(rc)) {
        *out_encrypted = (encrypted != 0);
    }
    return rc;
}

// BTP Core Cmd 444 (0x1bc, 0x3a470 -> +0x6e0 -> 0x2641a0, meta @0x348b3e): AddBleLtk
// InRaw 0x28B BleBondRecord -> OutRaw 0B (writes synchronously into DAT_004f6df0)
inline Result btpCoreAddBleLtk(Service* btp_core, const BleBondRecord& record) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 444, &record, sizeof(record), nullptr, 0, disp);
}

// BTP Core Cmd 445 (0x1bd, 0x3a5d0 -> +0x6e8 -> 0xebdf0 -> 0x2645c0, meta @0x348b60): RemoveBleLtk
// InRaw 6B bd_addr -> OutRaw 0B (removes matching LTK entry from 21-slot DAT_004f6df0)
inline Result btpCoreRemoveBleLtk(Service* btp_core, const uint8_t bd_addr[6]) noexcept {
    if (!btp_core || !bd_addr) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t in_addr[6]{};
    std::memcpy(in_addr, bd_addr, 6);
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 445, in_addr, sizeof(in_addr), nullptr, 0, disp);
}

// BTP Core Cmd 451 (0x1c3, 0x3add0 -> +0x718 -> 0xebf10 -> 0x278e20, meta @0x348c2c):
// EnableBleEncryptionWithKey — sends HCI_LE_Enable_Encryption (0x2019) directly with LTK/STK
// InRaw 0x28B BtpEnableBleEncWithKeyIn -> OutRaw 0B
inline Result btpCoreEnableBleEncryptionWithKey(Service* btp_core,
                                                uint64_t connection_id,
                                                uint64_t rand_val,
                                                uint16_t ediv,
                                                const uint8_t ltk_le[16]) noexcept {
    if (!btp_core || !ltk_le || connection_id == 0 ||
        connection_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpEnableBleEncWithKeyIn in{};
    std::memcpy(in.ltk, ltk_le, 16);
    in.ediv = ediv;
    in.conn_id = connection_id;
    in.rand = rand_val;

    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 451, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 512 (0x200, 0x3d050 -> +0x7c8 -> 0x191b60 -> 0x2e1ef0, meta @0x348f18):
// OpenFixedL2capChannel (CID 1..8; CID 0x0006 = BLE SMP)
// InRaw 0x20B BtpOpenFixedL2capIn + 2 CopyHandles (tx_tmem, rx_tmem, MUST be Perm_None & page-aligned!)
inline Result btpCoreOpenFixedL2capChannel(Service* btp_core,
                                           uint64_t connection_id,
                                           uint16_t cid,
                                           const TransferMemory* tx_tmem,
                                           const TransferMemory* rx_tmem) noexcept {
    if (!btp_core || !tx_tmem || !rx_tmem ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId ||
        cid < 1u || cid > 8u ||
        tx_tmem->handle == INVALID_HANDLE || rx_tmem->handle == INVALID_HANDLE ||
        tx_tmem->size < 0x1000u || (tx_tmem->size & 0xFFFu) != 0u ||
        rx_tmem->size < 0x1000u || (rx_tmem->size & 0xFFFu) != 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpOpenFixedL2capIn in{};
    in.cid = cid;
    in.conn_id = connection_id;
    in.tx_tmem_size = static_cast<uint64_t>(tx_tmem->size);
    in.rx_tmem_size = static_cast<uint64_t>(rx_tmem->size);

    SfDispatchParams disp{};
    disp.in_num_handles = 2;
    disp.in_handles[0] = tx_tmem->handle;
    disp.in_handles[1] = rx_tmem->handle;
    return serviceDispatchImpl(btp_core, 512, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 514 (0x202, 0x3d4a0 -> +0x7d8 -> 0x191ed0, meta @0x348f5c): CloseL2capChannel
// InRaw 0x0cB BtpL2capChannelIn -> OutRaw 0B (MUST call before tmemClose!)
inline Result btpCoreCloseL2capChannel(Service* btp_core,
                                       uint64_t connection_id,
                                       uint16_t cid) noexcept {
    if (!btp_core || connection_id == 0 || connection_id == kBleGattEmptyConnectionId || cid == 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpL2capChannelIn in{};
    in.cid = cid;
    in.conn_id = connection_id;

    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 514, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 519 (0x207, 0x3db80 -> +0x800 -> 0x192470 -> 0x2e3de0, meta @0x349006): SendL2capData
// InRaw 0x0cB BtpL2capChannelIn + InPointer (0x09) payload (1..1024B) -> OutRaw 0B
inline Result btpCoreSendL2capData(Service* btp_core,
                                   uint64_t connection_id,
                                   uint16_t cid,
                                   const void* data,
                                   size_t size) noexcept {
    if (!btp_core || !data || size == 0 || size > 1024 ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId || cid == 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpL2capChannelIn in{};
    in.cid = cid;
    in.conn_id = connection_id;

    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{data, size};
    return serviceDispatchImpl(btp_core, 519, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 520 (0x208, 0x3dd20 -> +0x808 -> 0x192710 -> 0x2d9db0, meta @0x349028): ReadL2capData
// InRaw 0x0cB BtpL2capChannelIn + OutPointer (0x0A) buf -> OutRaw 0x06B BtpReadL2capOut
inline Result btpCoreReadL2capData(Service* btp_core,
                                   uint64_t connection_id,
                                   uint16_t cid,
                                   void* out_buf,
                                   size_t max_size,
                                   uint16_t* out_bytes_read,
                                   uint32_t* out_meta = nullptr) noexcept {
    if (!btp_core || !out_buf || max_size == 0 || !out_bytes_read ||
        connection_id == 0 || connection_id == kBleGattEmptyConnectionId || cid == 0u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_bytes_read = 0;
    BtpL2capChannelIn in{};
    in.cid = cid;
    in.conn_id = connection_id;

    BtpReadL2capOut out{};
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_buf, max_size};
    Result rc = serviceDispatchImpl(btp_core, 520, &in, sizeof(in), &out, sizeof(out), disp);
    if (R_SUCCEEDED(rc)) {
        *out_bytes_read = out.bytes_read;
        if (out_meta != nullptr) {
            *out_meta = out.meta;
        }
    }
    return rc;
}

// BTP Core Cmd 612 (0x264, 0x3f5f0, meta @0x34926a): StartInquiry (InRaw 0x06B, OutRaw 0B)
// Byte 0 is controller_id: 0 = BT Audio, 1 = Classic HID Gamepad radio (000b:0x31dd40).
inline Result btpCoreStartInquiry(Service* btp_core,
                                  uint8_t controller_id = kBtpControllerIdGamepad,
                                  uint8_t filter_mode = 0,
                                  uint32_t service_mask = 0) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpStartInquiryIn in{};
    in.transport = controller_id;
    in.filter_mode = filter_mode;
    in.service_mask = service_mask;

    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 612, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 613 (0x265, 0x3f740, meta @0x34928c): StopInquiry (InRaw 0x01B, OutRaw 0B)
inline Result btpCoreStopInquiry(Service* btp_core,
                                 uint8_t controller_id = kBtpControllerIdGamepad) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 613, &controller_id, sizeof(controller_id), nullptr, 0, disp);
}

// BTP Core Cmd 614 (0x266, 0x3f880, meta @0x3492ae): IsInquiryActive (InRaw 0x01B -> OutRaw 0x01B)
inline Result btpCoreIsInquiryActive(Service* btp_core,
                                     uint8_t controller_id,
                                     bool* out_active) noexcept {
    if (!btp_core || !out_active) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t active = 0;
    SfDispatchParams disp{};
    Result rc = serviceDispatchImpl(btp_core, 614, &controller_id, sizeof(controller_id),
                                    &active, sizeof(active), disp);
    if (R_SUCCEEDED(rc)) {
        *out_active = (active != 0);
    }
    return rc;
}

inline Result btpCoreIsInquiryActive(Service* btp_core, bool* out_active) noexcept {
    return btpCoreIsInquiryActive(btp_core, kBtpControllerIdGamepad, out_active);
}

// BTP Core Cmd 615 (0x267, 0x3fa00, meta @0x3492d0): ReadDiscoveryResults
// InRaw 0x01B controller_id + OutMapAlias (0x06) N*0x204B BtpDiscoveryEntry -> OutRaw u32 count
inline Result btpCoreReadDiscoveryResults(Service* btp_core,
                                          uint8_t controller_id,
                                          BtpDiscoveryEntry* out_entries,
                                          size_t max_entries,
                                          uint32_t* out_count) noexcept {
    if (!btp_core || !out_entries || max_entries == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_entries, max_entries * sizeof(BtpDiscoveryEntry)};
    return serviceDispatchImpl(btp_core, 615, &controller_id, sizeof(controller_id),
                               out_count, sizeof(*out_count), disp);
}

inline Result btpCoreReadDiscoveryResults(Service* btp_core,
                                          BtpDiscoveryEntry* out_entries,
                                          size_t max_entries,
                                          uint32_t* out_count) noexcept {
    return btpCoreReadDiscoveryResults(btp_core, kBtpControllerIdGamepad,
                                       out_entries, max_entries, out_count);
}

// BTP Core Cmd 651 (0x28b, 0x41340, meta @0x349512): CreateAclConnection (InRaw 0x18B, OutRaw 0B)
inline Result btpCoreCreateAclConnection(Service* btp_core,
                                         const uint8_t bd_addr[6],
                                         uint8_t controller_id = kBtpControllerIdGamepad) noexcept {
    if (!btp_core || !bd_addr) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    BtpCreateAclConnectionIn in{};
    in.transport = controller_id;
    std::memcpy(in.bd_addr, bd_addr, 6);

    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 651, &in, sizeof(in), nullptr, 0, disp);
}

// BTP Core Cmd 696 (0x2b8, 0x447e0, meta @0x3499fc): WriteLinkKey (InRaw 0x17B, OutRaw 0B)
inline Result btpCoreWriteLinkKey(Service* btp_core, const BtpLinkKeyRecord& record) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 696, &record, sizeof(record), nullptr, 0, disp);
}

// BTP Core Cmd 697 (0x2b9, 0x44930 -> +0xa60 -> 0xecdc0 -> 0x239a60, meta @0x349a1e): DeleteLinkKey
// InRaw 6B bd_addr -> OutRaw 0B (removes stale Classic BT link key from DAT_00484c40)
inline Result btpCoreDeleteLinkKey(Service* btp_core, const uint8_t bd_addr[6]) noexcept {
    if (!btp_core || !bd_addr) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t in_addr[6]{};
    std::memcpy(in_addr, bd_addr, 6);
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 697, in_addr, sizeof(in_addr), nullptr, 0, disp);
}

// BTP Core Cmd 698 (0x2ba, 0x44a80, meta @0x349a40): ReadLinkKeys
// OutPointer (0x0A) N*0x17B BtpLinkKeyRecord -> OutRaw u32 count
inline Result btpCoreReadLinkKeys(Service* btp_core,
                                  BtpLinkKeyRecord* out_records,
                                  size_t max_records,
                                  uint32_t* out_count) noexcept {
    if (!btp_core || !out_records || max_records == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_records, max_records * sizeof(BtpLinkKeyRecord)};
    return serviceDispatchImpl(btp_core, 698, nullptr, 0, out_count, sizeof(*out_count), disp);
}

// BTP Core Cmd 736 (0x2e0, 0x45940 -> +0xac0 -> 0xecf70 -> 0x17b3a0, meta @0x349bb6): ClearEventFilter
// InRaw 1B {u8 controller_id} -> OutRaw 0B.
// Guard: controller_id < 2 (000b:0x17b3a0 aborts with udf #0x8006 at 0x17b4c4 otherwise!).
inline Result btpCoreClearEventFilter(Service* btp_core,
                                      uint8_t controller_id = kBtpControllerIdGamepad) noexcept {
    if (!btp_core || controller_id >= 2u) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 736, &controller_id, sizeof(controller_id), nullptr, 0, disp);
}

// BTP Core Cmd 906 (0x38a, 0x49970, meta @0x34a1b0): OpenClassicHid (InRaw 0x08B, OutRaw 0B)
// Allocates local L2CAP HID structs only; follow with Cmd 909 (ConnectClassicHid) to initiate PSM 0x11/0x13 + SSP.
inline Result btpCoreOpenClassicHid(Service* btp_core, uint64_t conn_key) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 906, &conn_key, sizeof(conn_key), nullptr, 0, disp);
}

// BTP Core Cmd 907 (0x38b, 0x49ab0 -> +0xc30, meta @0x34a1d2): IsClassicHidOpened
// InRaw 0x08B {u64 conn_key} -> OutRaw u8 bool (NO in_send_pid)
inline Result btpCoreIsClassicHidOpened(Service* btp_core,
                                        uint64_t conn_key,
                                        bool* out_opened) noexcept {
    if (!btp_core || !out_opened) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    uint8_t opened = 0;
    SfDispatchParams disp{};
    Result rc = serviceDispatchImpl(btp_core, 907, &conn_key, sizeof(conn_key),
                                    &opened, sizeof(opened), disp);
    if (R_SUCCEEDED(rc)) {
        *out_opened = (opened != 0);
    }
    return rc;
}

// BTP Core Cmd 908 (0x38c, 0x49c20 -> +0xc38, meta @0x34a1f4): CloseClassicHid
// InRaw 0x08B {u64 conn_key} -> OutRaw 0B (NO in_send_pid)
inline Result btpCoreCloseClassicHid(Service* btp_core, uint64_t conn_key) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 908, &conn_key, sizeof(conn_key), nullptr, 0, disp);
}

// BTP Core Cmd 909 (0x38d, 0x49d60 -> +0xc40 -> 0x2c7600, meta @0x34a216): ConnectClassicHid
// Connects L2CAP PSM 0x11/0x13 and initiates HCI_Authentication_Requested + SSP Just Works + Encryption.
// InRaw 0x08B {u64 conn_key} -> OutRaw 0B (NO in_send_pid)
inline Result btpCoreConnectClassicHid(Service* btp_core, uint64_t conn_key) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 909, &conn_key, sizeof(conn_key), nullptr, 0, disp);
}

// BTP Core Cmd 910 (0x38e, 0x49ea0 -> +0xc48, meta @0x34a238): DisconnectClassicHid
// InRaw 0x08B {u64 conn_key} -> OutRaw 0B (NO in_send_pid)
inline Result btpCoreDisconnectClassicHid(Service* btp_core, uint64_t conn_key) noexcept {
    if (!btp_core) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 910, &conn_key, sizeof(conn_key), nullptr, 0, disp);
}

// BTP Core Cmd 1002 (0x3ea, 0x4a6f0 -> +0xc80 -> 0xed9f0 -> 0x292bb0, meta @0x34a326):
// OpenGatt — attaches 000b's internal GATT/ATT engine (DAT_004b4b80 + CID 0x0004) to `conn_id`
// (required for ctrl=0 links opened via BtpCore Cmd 347 so bt:sys IGattClient can drive HOGP).
// InRaw 0x08B {u64 conn_id} -> OutRaw 0B (NO in_send_pid).
inline Result btpCoreOpenGatt(Service* btp_core, uint64_t conn_id) noexcept {
    if (!btp_core || conn_id == 0 || conn_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 1002, &conn_id, sizeof(conn_id), nullptr, 0, disp);
}

// BTP Core Cmd 1003 (0x3eb, 0x4a830 -> +0xc88 -> 0xeda60 -> 0x293460 -> 0x2e32b0(conn, 4), meta @0x34a348):
// CloseGatt — cleanly detaches 000b's internal GATT/ATT engine and closes fixed L2CAP CID 0x0004 on `conn_id`
// so caller can open raw ATT via btpCoreOpenFixedL2capChannel(conn_id, 0x0004) without 0x00025CEC.
// InRaw 0x08B {u64 conn_id} -> OutRaw 0B (NO in_send_pid).
inline Result btpCoreCloseGatt(Service* btp_core, uint64_t conn_id) noexcept {
    if (!btp_core || conn_id == 0 || conn_id == kBleGattEmptyConnectionId) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(btp_core, 1003, &conn_id, sizeof(conn_id), nullptr, 0, disp);
}

// BTP Core Cmd 0x2706 (9990, 0x5e9b0 -> 0xf1c60 -> 0x17c290 -> 0x245740, meta @0x34c190):
// GetAclConnectionList — OutPointer (0x0A) N*0x28B BtpAclConnectionInfo -> OutRaw u32 count
inline Result btpCoreGetAclConnectionList(Service* btp_core,
                                          BtpAclConnectionInfo* out_list,
                                          size_t max_entries,
                                          uint32_t* out_count) noexcept {
    if (!btp_core || !out_list || max_entries == 0 || !out_count) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_count = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out;
    disp.buffers[0] = SfBuffer{out_list, max_entries * sizeof(BtpAclConnectionInfo)};
    return serviceDispatchImpl(btp_core, 0x2706, nullptr, 0, out_count, sizeof(*out_count), disp);
}

// ============================================================================
// 2. usb:hs CMIF IPC Wrappers (usb.gen2 0400000000000006, 23.0.1)
//    Root Cmd 0 (CreateFilterSession) -> FilterSession Cmd 0/1/2
//    -> IClientIfSession Cmd 1/2/3/4 -> IClientEpSession Cmd 0/1/2
// ============================================================================

// Mandatory on Switch 2 23.0.1: usb.gen2 (0400000000000006) registers usb:hs with
// max_sessions = 6 (0x700d0 / 0x6da80 / 0x6dc10) and 0x300 (768) domain object slots.
// Non-domain subservice creation invokes SetOutObjects (0x37bc0) -> AllocateSession (0x6dc10)
// -> R_ABORT_UNLESS(0xCC0B) / Error 2011-0102 at 0x37cc8 once all 6 sessions are occupied.
inline Result usbHsOpenRoot(Service* out_root) noexcept {
    if (!out_root) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Result rc = smGetService(out_root, "usb:hs");
    if (R_SUCCEEDED(rc)) {
        rc = serviceConvertToDomain(out_root);
        if (R_FAILED(rc)) {
            serviceClose(out_root);
            *out_root = Service{};
        }
    }
    return rc;
}

// Root Cmd 0 (0x6e6f0, meta @0x0beda4): CreateFilterSession
// InRaw 0x28B UsbHsCreateFilterIn (Switch 2 per-field has_* + client_name[8])
// + 1 input CopyHandle (CUR_PROCESS_HANDLE = 0xFFFF8001) -> FilterSession
inline Result usbHsCreateFilterSession(Service* usb_root,
                                       const UsbHsCreateFilterIn& filter,
                                       Service* out_filter_session) noexcept {
    if (!usb_root || !out_filter_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }

    SfDispatchParams disp{};
    disp.in_num_handles = 1;
    disp.in_handles[0] = CUR_PROCESS_HANDLE;
    disp.out_num_objects = 1;
    disp.out_objects = out_filter_session;
    return serviceDispatchImpl(usb_root, 0, &filter, sizeof(filter), nullptr, 0, disp);
}

// FilterSession Cmd 0 (0x6ea40, meta @0x0bedc6): Get interface-available event handle
inline Result usbHsFilterGetAvailableEvent(Service* filter_session,
                                           Event* out_event) noexcept {
    if (!filter_session || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(filter_session, 0, nullptr, 0, nullptr, 0, disp);
    if (R_SUCCEEDED(rc) && ev_handle != INVALID_HANDLE) {
        eventLoadRemote(out_event, ev_handle, false);
    }
    return rc;
}

// FilterSession Cmd 1 (0x6ea40, meta @0x0bede8): Query available matching USB interface
// Switch 2 returns a 0x128B UsbHsInterfaceInfo (interface_id @+0x00, VID/PID @+0x20/+0x22,
// bInterfaceNumber @+0x2c, 30x8B optional endpoint slots @+0x36..+0x125)
// via Type-0x1A OutFixedPointer (SfBufferAttr_HipcPointer | SfBufferAttr_Out | SfBufferAttr_FixedSize), 0B out_raw
inline Result usbHsFilterQueryAvailableInterface(Service* filter_session,
                                                 UsbHsInterfaceInfo* out_interface) noexcept {
    if (!filter_session || !out_interface) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_interface = UsbHsInterfaceInfo{};
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_Out | SfBufferAttr_FixedSize;
    disp.buffers[0] = SfBuffer{out_interface, sizeof(*out_interface)};
    return serviceDispatchImpl(filter_session, 1, nullptr, 0, nullptr, 0, disp);
}

// FilterSession Cmd 2 (0x6ea40, meta @0x0bee0a): Acquire USB interface -> IClientIfSession
inline Result usbHsFilterAcquireInterface(Service* filter_session,
                                          uint32_t interface_id,
                                          Service* out_if_session) noexcept {
    if (!filter_session || !out_if_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_if_session;
    return serviceDispatchImpl(filter_session, 2, &interface_id, sizeof(interface_id),
                               nullptr, 0, disp);
}

// IClientIfSession Cmd 1 (0x6ef70, meta @0x0bee4e): Get CtrlXfer completion event
inline Result usbHsIfGetCtrlXferEvent(Service* if_session, Event* out_event) noexcept {
    if (!if_session || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(if_session, 1, nullptr, 0, nullptr, 0, disp);
    if (R_SUCCEEDED(rc) && ev_handle != INVALID_HANDLE) {
        eventLoadRemote(out_event, ev_handle, false);
    }
    return rc;
}

// IClientIfSession Cmd 2 (0x6ef70 case 2, meta @0x0bee70): Post async USB control request
// InRaw 0x18B UsbHsCtrlReqIn -> OutRaw 0B
inline Result usbHsIfPostCtrlXferAsync(Service* if_session,
                                       const UsbHsCtrlReqIn& req) noexcept {
    if (!if_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(if_session, 2, &req, sizeof(req), nullptr, 0, disp);
}

// IClientIfSession Cmd 3 (0x6ef70 case 3, meta @0x0bee92): GetCtrlXferReport
// InRaw 0B -> OutRaw 0x18B UsbHsCtrlXferReport inline (no OutBuf, no count)
inline Result usbHsIfGetCtrlXferReport(Service* if_session,
                                       UsbHsCtrlXferReport* out_report) noexcept {
    if (!if_session || !out_report) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_report = UsbHsCtrlXferReport{};
    SfDispatchParams disp{};
    return serviceDispatchImpl(if_session, 3, nullptr, 0, out_report, sizeof(*out_report), disp);
}

// IClientIfSession Cmd 4 (0x6ef70 case 4, meta @0x0beeb4): Open USB endpoint -> IClientEpSession
// InRaw 8B {u8 bEndpointAddress, u8 pad[3], u32 max_urbs}
inline Result usbHsIfOpenEndpoint(Service* if_session,
                                  uint8_t endpoint_address,
                                  uint32_t max_urbs,
                                  Service* out_ep_session) noexcept {
    if (!if_session || !out_ep_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    UsbHsOpenEndpointIn in{};
    in.bEndpointAddress = endpoint_address;
    in.max_urbs = max_urbs;

    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_ep_session;
    return serviceDispatchImpl(if_session, 4, &in, sizeof(in), nullptr, 0, disp);
}

// IClientIfSession Cmd 10 (0x6ef70 case 10 -> vtable +0x70, meta @0x0bf008): CancelCtrlXfer
// InRaw 0B, OutRaw 0B, 0 buffers, 0 handles — cancels an in-flight control transfer so xHCI
// releases the client DMA page and clears the single-in-flight *(if+0x28) latch (0006:0x518e0).
inline Result usbHsIfCancelCtrlXfer(Service* if_session) noexcept {
    if (!if_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(if_session, 10, nullptr, 0, nullptr, 0, disp);
}

// IClientEpSession Cmd 0 (0x6fa60 case 0, 0x77a80, meta @0x0beed6): PopulateRing
// InRaw 0x10B {u32 buffer_size, u32 transfer_mem_size, u64 client_va} + CopyHandle TransferMemory
// Verified in usb.gen2 0x77a80 & hid 0x1a4080:
//   - dma_buf / dma_buf_size: 4 KiB-aligned DMA data buffer for USB packet transfers
//   - ring_tmem: 4 KiB-aligned Perm_Rw TransferMemory for 0x18B UsbHsEpCompletionEntry ring
inline Result usbHsEpPopulateRing(Service* ep_session,
                                  void* dma_buf,
                                  uint32_t dma_buf_size,
                                  const TransferMemory* ring_tmem) noexcept {
    const uint64_t dma_va = reinterpret_cast<uint64_t>(dma_buf);
    if (!ep_session || !dma_buf || !ring_tmem || ring_tmem->handle == INVALID_HANDLE ||
        dma_buf_size == 0 || (dma_buf_size & 0xFFFu) != 0 || (dma_va & 0xFFFu) != 0 ||
        ring_tmem->size == 0 || (ring_tmem->size & 0xFFFu) != 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    UsbHsEpPopulateRingIn in{};
    in.buffer_size = dma_buf_size;
    in.transfer_mem_size = static_cast<uint32_t>(ring_tmem->size);
    in.client_va = dma_va;

    SfDispatchParams disp{};
    disp.in_num_handles = 1;
    disp.in_handles[0] = ring_tmem->handle;
    return serviceDispatchImpl(ep_session, 0, &in, sizeof(in), nullptr, 0, disp);
}

// IClientEpSession Cmd 1 (0x6fa60 case 1, meta @0x0beef8): GetCompletionEvent (1 CopyHandle)
inline Result usbHsEpGetCompletionEvent(Service* ep_session, Event* out_event) noexcept {
    if (!ep_session || !out_event) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Handle ev_handle = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = &ev_handle;

    Result rc = serviceDispatchImpl(ep_session, 1, nullptr, 0, nullptr, 0, disp);
    if (R_SUCCEEDED(rc) && ev_handle != INVALID_HANDLE) {
        eventLoadRemote(out_event, ev_handle, false);
    }
    return rc;
}

// IClientEpSession Cmd 2 (0x6fa60 case 2, 0x77f00, meta @0x0bef1a): PostBufferAsync
// InRaw 8B {u32 buffer_offset, u32 flags} + InPointer u32 urb_sizes[] -> OutRaw u32 first_xfer_id
// DCache rules (verified in hid 0013:0x1a4bc0 & 0x1a48e0):
//   - IN EP:  armDCacheFlush BEFORE post AND AFTER completion (result == 0 && transferred > 0).
//   - OUT EP: armDCacheClean BEFORE post; no flush needed after completion.
inline Result usbHsEpPostBufferAsync(Service* ep_session,
                                     uint32_t buffer_offset,
                                     const uint32_t* urb_sizes,
                                     size_t urb_count,
                                     uint32_t flags,
                                     uint32_t* out_first_xfer_id) noexcept {
    if (!ep_session || !urb_sizes || urb_count == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    UsbHsEpPostBufferAsyncIn in{};
    in.buffer_offset = buffer_offset;
    in.flags = flags;

    uint32_t first_xfer_id = 0;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{urb_sizes, urb_count * sizeof(uint32_t)};
    Result rc = serviceDispatchImpl(ep_session, 2, &in, sizeof(in),
                                    &first_xfer_id, sizeof(first_xfer_id), disp);
    if (R_SUCCEEDED(rc) && out_first_xfer_id != nullptr) {
        *out_first_xfer_id = first_xfer_id;
    }
    return rc;
}

// IClientEpSession Cmd 3 (0x6fa60 case 3 -> 0x77340 -> 0x781b0, meta @0x0bef3c): Cancel
// InRaw 0B, OutRaw 0B, 0 buffers, 0 handles — cancels pending URBs on an IN or OUT endpoint.
inline Result usbHsEpCancel(Service* ep_session) noexcept {
    if (!ep_session) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(ep_session, 3, nullptr, 0, nullptr, 0, disp);
}

// Synchronous helper on top of IClientIfSession Cmd 1/2/3 for HID USB control transfers
// Performs DCache maintenance matching hid (0400000000000013) 0x1a3c80 around DMA.
inline Result usbHsIfCtrlXferSync(Service* if_session,
                                  Event* ctrl_event,
                                  uint8_t bmRequestType,
                                  uint8_t bRequest,
                                  uint16_t wValue,
                                  uint16_t wIndex,
                                  uint16_t wLength,
                                  void* aligned_page_buf,
                                  uint32_t* out_transferred,
                                  uint64_t timeout_ns = 2'000'000'000ULL) noexcept {
    if (!if_session || !ctrl_event || !aligned_page_buf) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const bool is_dev_to_host = (bmRequestType & 0x80u) != 0u;
    if (wLength > 0) {
        if (is_dev_to_host) {
            armDCacheFlush(aligned_page_buf, wLength);
        } else {
            armDCacheClean(aligned_page_buf, wLength);
        }
    }

    UsbHsCtrlReqIn req{};
    req.packed_setup = packUsbSetupPacket(bmRequestType, bRequest, wValue, wIndex, wLength);
    req.client_va = reinterpret_cast<uint64_t>(aligned_page_buf);
    req.reserved = 0;

    eventClear(ctrl_event);
    Result rc = usbHsIfPostCtrlXferAsync(if_session, req);
    if (R_FAILED(rc)) {
        return rc;
    }
    rc = eventWait(ctrl_event, timeout_ns);
    if (R_FAILED(rc)) {
        // 0006:0x518e0 latches *(if+0x28)=1 and leaves xHCI holding live DMA to aligned_page_buf
        // until CancelCtrlXfer (Cmd 10) + GetCtrlXferReport (Cmd 3) complete.
        (void)usbHsIfCancelCtrlXfer(if_session);
        (void)eventWait(ctrl_event, 200'000'000ULL);
        eventClear(ctrl_event);
        UsbHsCtrlXferReport cancel_report{};
        (void)usbHsIfGetCtrlXferReport(if_session, &cancel_report);
        return rc;
    }
    eventClear(ctrl_event);

    UsbHsCtrlXferReport report{};
    rc = usbHsIfGetCtrlXferReport(if_session, &report);
    if (R_FAILED(rc)) {
        return rc;
    }
    if (is_dev_to_host && report.transferred > 0) {
        armDCacheFlush(aligned_page_buf, report.transferred);
    }
    if (out_transferred != nullptr) {
        *out_transferred = report.transferred;
    }
    return static_cast<Result>(report.result);
}

// ============================================================================
// 3. hid:dbg CMIF IPC Wrappers (HDLS Virtual Controller Injection, 0400000000000013)
//    Note: Cmd 321/322 do not exist on Switch 2 23.0.1 (0x4e980 returns 0x1ba0a);
//          attach directly via Cmd 330 and send state via Cmd 332.
//    Cmd 324: AttachHdlsWorkBuffer            (u64 size + Perm_Rw tmem handle -> u64 session_id)
//    Cmd 325: ReleaseHdlsWorkBuffer           (u64 session_id)
//    Cmd 326: DumpHdlsNpadAssignmentState     (u64 session_id -> writes HiddbgHdlsNpadAssignmentList to work buf)
//    Cmd 328: ApplyHdlsNpadAssignmentAndState (0x10B HiddbgApplyHdlsAssignmentIn: force_overwrite + Cmd 324 session_id)
//    Cmd 330: AttachHdlsVirtualDevice         (0x14B HiddbgHdlsDeviceInfo -> u64 handle)
//    Cmd 331: DetachHdlsVirtualDevice         (u64 handle)
//    Cmd 332: SetHdlsState                    (0x48B HiddbgSetHdlsStateIn)
// ============================================================================

inline Result hidDbgOpenRoot(Service* out_hiddbg) noexcept {
    if (!out_hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    return smGetService(out_hiddbg, "hid:dbg");
}

// Cmd 324 (0x144, 0x59650 -> 0xcdbf0 -> 0xc56e0, meta @0x362dfe): AttachHdlsWorkBuffer
// InRaw 0x08B {u64 tmem_size >= 0x1000} + 1 CopyHandle (Perm_Rw TransferMemory — NEVER Perm_None!)
// -> OutRaw 0x08B {u64 session_id}, send_pid=false
inline Result hidDbgAttachHdlsWorkBufferRaw(Service* hid_dbg,
                                            Handle tmem_handle,
                                            uint64_t tmem_size,
                                            uint64_t* out_session_id) noexcept {
    if (!hid_dbg || !out_session_id || tmem_handle == INVALID_HANDLE ||
        tmem_size < 0x1000ULL || (tmem_size & 0xFFFu) != 0ULL) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_session_id = 0;
    SfDispatchParams disp{};
    disp.in_num_handles = 1;
    disp.in_handles[0] = tmem_handle;
    return serviceDispatchImpl(hid_dbg, 324, &tmem_size, sizeof(tmem_size),
                               out_session_id, sizeof(*out_session_id), disp);
}

// Cmd 325 (0x145, 0x59820 -> 0xcdd70 -> 0xc55b0, meta @0x362e20): ReleaseHdlsWorkBuffer
// InRaw 0x08B {u64 session_id}, OutRaw 0B, send_pid=false. Call before tmemClose!
inline Result hidDbgReleaseHdlsWorkBufferRaw(Service* hid_dbg, uint64_t session_id) noexcept {
    if (!hid_dbg || session_id == 0ULL) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hid_dbg, 325, &session_id, sizeof(session_id), nullptr, 0, disp);
}

// Cmd 326 (0x146, 0x59960 -> 0xcde80 -> 0xc3100, meta @0x362e42): DumpHdlsNpadAssignmentState
// InRaw 0x08B {u64 session_id}, OutRaw 0B, send_pid=false.
// Populates HiddbgHdlsNpadAssignmentList in the attached work buffer with LIVE assigned pads only.
inline Result hidDbgDumpHdlsNpadAssignmentStateRaw(Service* hid_dbg, uint64_t session_id) noexcept {
    if (!hid_dbg || session_id == 0ULL) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hid_dbg, 326, &session_id, sizeof(session_id), nullptr, 0, disp);
}

// Cmd 328 (0x148, 0x59be0 -> 0xce0a0 -> 0xc4540, meta @0x362e86): ApplyHdlsNpadAssignmentAndState
// InRaw 0x10B HiddbgApplyHdlsAssignmentIn (Cmd 324 work-buffer hdls_session_id, NOT Cmd 330 hdls_handle),
// OutRaw 0B, send_pid=false
inline Result hidDbgApplyHdlsNpadAssignment(Service* hiddbg,
                                            uint64_t hdls_session_id,
                                            bool force_overwrite = true) noexcept {
    if (!hiddbg || hdls_session_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    HiddbgApplyHdlsAssignmentIn in{};
    in.force_overwrite = force_overwrite ? 1u : 0u;
    in.hdls_session_id = hdls_session_id;

    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 328, &in, sizeof(in), nullptr, 0, disp);
}

// Cmd 330 (0x59e70, meta @0x362eca): AttachHdlsVirtualDevice
inline Result hidDbgAttachHdlsVirtualDeviceRaw(Service* hiddbg,
                                               const HiddbgHdlsDeviceInfo& info,
                                               uint64_t* out_handle) noexcept {
    if (!hiddbg || !out_handle) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 330, &info, sizeof(info),
                               out_handle, sizeof(*out_handle), disp);
}

// Cmd 331 (0x59ff0, meta @0x362eec): DetachHdlsVirtualDevice
inline Result hidDbgDetachHdlsVirtualDeviceRaw(Service* hiddbg, uint64_t handle) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 331, &handle, sizeof(handle), nullptr, 0, disp);
}

// Cmd 332 (0x5a130, meta @0x362f0e): SetHdlsState
inline Result hidDbgSetHdlsStateRaw(Service* hiddbg,
                                    uint64_t handle,
                                    const HiddbgHdlsState& state) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    HiddbgSetHdlsStateIn in{};
    in.hdls_handle = handle;
    in.state = state;

    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 332, &in, sizeof(in), nullptr, 0, disp);
}

// ============================================================================
// 3b. hid:dbg Mouse & TouchScreen AutoPilot Wrappers (0400000000000013, 23.0.1)
//     Re-export structs/constants from namespace ps5 so both ps5:: and ps5::ipc:: work.
//     Cmd 11 (0x4fbb0): SetTouchScreenAutoPilotState   (InMapAlias 0..16 x 0x28B contacts)
//     Cmd 12 (0x4fd20): UnsetTouchScreenAutoPilotState (0B raw)
//     Cmd 20 (0x506b0): DeactivateMouse                (0B raw)
//     Cmd 21 (0x507c0): SetMouseAutoPilotState         (InRaw 0x1CB HiddbgMouseAutoPilotState)
//     Cmd 22 (0x50920): UnsetMouseAutoPilotState       (0B raw)
// ============================================================================

using ps5::HiddbgMouseAutoPilotState;
using ps5::HiddbgTouchAutoPilotContact;
using ps5::kMouseBtnLeft;
using ps5::kMouseBtnRight;
using ps5::kMouseBtnMiddle;
using ps5::kMouseBtnForward;
using ps5::kMouseBtnBack;
using ps5::kMouseAttrTransferable;
using ps5::kMouseAttrIsConnected;
using ps5::kMouseWheelDetent;
using ps5::kResultHidMouseNotActivated;
using ps5::kHidMaxTouchAutoPilotContacts;
using ps5::kResultHidTouchNotActivated;

// hid:dbg Cmd 11 (0x4fbb0 -> 0xc5c60 -> 0x2f6c20, meta @0x361efc): SetTouchScreenAutoPilotState
// InRaw 0B, OutRaw 0B, send_pid=false, 1x InMapAlias (0x05) packed HiddbgTouchAutoPilotContact[0..16].
// When count == 0, sends a 0-byte buffer (nullptr, 0) to cleanly lift all fingers (emits End frames).
inline Result hidDbgSetTouchScreenAutoPilotState(Service* hiddbg,
                                                 const HiddbgTouchAutoPilotContact* contacts,
                                                 size_t count) noexcept {
    if (!hiddbg || count > kHidMaxTouchAutoPilotContacts || (count > 0u && !contacts)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_In | SfBufferAttr_HipcMapAlias;
    disp.buffers[0] = (count > 0u)
                          ? SfBuffer{contacts, count * sizeof(HiddbgTouchAutoPilotContact)}
                          : SfBuffer{nullptr, 0u};
    return serviceDispatchImpl(hiddbg, 11, nullptr, 0, nullptr, 0, disp);
}

// hid:dbg Cmd 12 (0x4fd20 -> 0xc5f20, meta @0x361f1e): UnsetTouchScreenAutoPilotState
// InRaw 0B, OutRaw 0B, send_pid=false
inline Result hidDbgUnsetTouchScreenAutoPilotState(Service* hiddbg) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 12, nullptr, 0, nullptr, 0, disp);
}

// hid:dbg Cmd 20 (0x506b0 -> 0xc6d00 -> 0x2d3ac0): DeactivateMouse
// InRaw 0B, OutRaw 0B, send_pid=false (balance only if plugin called hidActivateMouseRaw)
inline Result hidDbgDeactivateMouse(Service* hiddbg) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 20, nullptr, 0, nullptr, 0, disp);
}

// hid:dbg Cmd 21 (0x507c0 -> 0xc6dd0, meta @0x36202e): SetMouseAutoPilotState
// InRaw 0x1CB HiddbgMouseAutoPilotState, OutRaw 0B, send_pid=false
inline Result hidDbgSetMouseAutoPilotState(Service* hiddbg,
                                           const HiddbgMouseAutoPilotState& state) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 21, &state, sizeof(state), nullptr, 0, disp);
}

// hid:dbg Cmd 22 (0x50920 -> 0xc6f70, meta @0x362050): UnsetMouseAutoPilotState
// InRaw 0B, OutRaw 0B, send_pid=false
inline Result hidDbgUnsetMouseAutoPilotState(Service* hiddbg) noexcept {
    if (!hiddbg) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(hiddbg, 22, nullptr, 0, nullptr, 0, disp);
}

// ============================================================================
// 4. hid CMIF IPC Wrappers (0x1e120, Cmd 11/21/202)
// ============================================================================

inline Result hidOpenRoot(Service* out_hid) noexcept {
    if (!out_hid) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    return smGetService(out_hid, "hid");
}

// Cmd 11 (0x1f4c0 -> 0xd4610, meta @0x35dc1e): ActivateTouchScreen
// InRaw 0x08B {u64 aruid = 0} + in_send_pid=true -> OutRaw 0B
inline Result hidActivateTouchScreenRaw(Service* hid_srv) noexcept {
    if (!hid_srv) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const uint64_t aruid = 0ULL;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(hid_srv, 11, &aruid, sizeof(aruid), nullptr, 0, disp);
}

// Cmd 21 (0x1f640 -> 0xd47d0 -> 0x2d3a20, meta @0x35dc40): ActivateMouse
// InRaw 0x08B {u64 aruid = 0} + in_send_pid=true -> OutRaw 0B
inline Result hidActivateMouseRaw(Service* hid_srv) noexcept {
    if (!hid_srv) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    const uint64_t aruid = 0ULL;
    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(hid_srv, 21, &aruid, sizeof(aruid), nullptr, 0, disp);
}

// Cmd 202 (0x26240, meta @0x35e526): GetActualVibrationValue
// InRaw 0x10B HidGetActualVibrationIn + in_send_pid=true -> OutRaw 0x10B HidVibrationValue
inline Result hidGetActualVibrationValueRaw(Service* hid,
                                            uint32_t vibration_handle,
                                            HidVibrationValue* out_value) noexcept {
    if (!hid || !out_value) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    HidGetActualVibrationIn in{};
    in.handle = vibration_handle;
    in.pad = 0;
    in.aruid = 0;

    SfDispatchParams disp{};
    disp.in_send_pid = true;
    return serviceDispatchImpl(hid, 202, &in, sizeof(in), out_value, sizeof(*out_value), disp);
}

// ============================================================================
// 5. hid:sys CMIF IPC Wrappers (IHidSystemServer, 0400000000000013, 23.0.1)
//    Cmd 328 (0x148, 0x388f0 -> 0xe8280 -> 0x11a5a0(..., 1), meta @0x35fe26): AssignUniquePadToNpad
//    Cmd 832 (0x340, 0x41740 -> 0xefde0 -> 0x102fc0 -> 0x119e40, meta @0x360b4c): SetKeepUniquePadIds
// ============================================================================

inline Result hidSysOpenRoot(Service* out_hidsys) noexcept {
    if (!out_hidsys) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    return smGetService(out_hidsys, "hid:sys");
}

// Cmd 328 (0x148, 0x388f0 -> 0xe8280 -> 0x11a5a0(..., 1), meta @0x35fe26): AssignUniquePadToNpad
// InRaw 0x10B HidSysAssignUniquePadToNpadIn, OutRaw 1B bool, send_pid=false
inline Result hidSysAssignUniquePadToNpad(Service* hidsys,
                                          uint32_t npad_id,
                                          uint64_t unique_pad_id,
                                          bool* out_assigned = nullptr) noexcept {
    if (!hidsys || unique_pad_id == 0) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    HidSysAssignUniquePadToNpadIn in{};
    in.npad_id = npad_id;
    in.pad = 0u;
    in.unique_pad_id = unique_pad_id;

    uint8_t assigned = 0;
    SfDispatchParams disp{};
    Result rc = serviceDispatchImpl(hidsys, 328, &in, sizeof(in),
                                    &assigned, sizeof(assigned), disp);
    if (R_SUCCEEDED(rc) && out_assigned != nullptr) {
        *out_assigned = (assigned != 0);
    }
    return rc;
}

// Cmd 832 (0x340, 0x41740 -> 0xefde0 -> 0x102fc0 -> 0x119e40, meta @0x360b4c): SetKeepUniquePadIds
// Type-X (SfBufferAttr_HipcPointer | SfBufferAttr_In, attr 0x09) u64[] UniquePadIds, 0B raw in/out
// Hard cap at kHidSysMaxKeepUniquePadIds (10): hid 0x102fc0 writes 6B/entry into a fixed 0x44B stack buffer.
inline Result hidSysSetKeepUniquePadIds(Service* hidsys,
                                        const uint64_t* unique_pad_ids,
                                        size_t count) noexcept {
    if (!hidsys || count > kHidSysMaxKeepUniquePadIds || (count > 0 && !unique_pad_ids)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcPointer | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{unique_pad_ids, count * sizeof(uint64_t)};
    return serviceDispatchImpl(hidsys, 832, nullptr, 0, nullptr, 0, disp);
}

// ============================================================================
// 6. psc:m Raw-CMIF IPC Wrappers (0400000000000021, 23.0.1)
//    STRICT FW 23.0.1 SAFETY:
//      - Close root "psc:m" IMMEDIATELY after cmd 0 (GetPmModule); hold only IPmModule.
//      - ALWAYS call cmd 4 (AcknowledgeEx) — NEVER legacy cmd 2 or libounce psc.o (traps 0021:0x0e60!).
// ============================================================================

inline Result pscOpenPmModule(Service* out_pm_mod) noexcept {
    if (!out_pm_mod) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    Service root{};
    Result rc = smGetService(&root, "psc:m");
    if (R_FAILED(rc)) {
        return rc;
    }
    SfDispatchParams disp{};
    disp.out_num_objects = 1;
    disp.out_objects = out_pm_mod;
    rc = serviceDispatchImpl(&root, kPscSrvCmdGetPmModule, nullptr, 0, nullptr, 0, disp);
    serviceClose(&root); // Release root "psc:m" slot immediately!
    return rc;
}

inline Result pscPmModuleInitialize(Service* pm_mod,
                                    uint32_t module_id,
                                    const uint32_t* deps,
                                    size_t dep_count,
                                    Handle* out_event) noexcept {
    if (!pm_mod || !out_event || (dep_count > 0u && !deps)) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_event = INVALID_HANDLE;
    SfDispatchParams disp{};
    disp.buffer_attrs.attr0 = SfBufferAttr_HipcMapAlias | SfBufferAttr_In;
    disp.buffers[0] = SfBuffer{deps, dep_count * sizeof(uint32_t)};
    disp.out_handle_attrs.attr0 = SfOutHandleAttr_HipcCopy;
    disp.out_handles = out_event;
    return serviceDispatchImpl(pm_mod, kPscModCmdInitialize, &module_id, sizeof(module_id),
                               nullptr, 0, disp);
}

inline Result pscPmModuleGetRequest(Service* pm_mod, PscGetRequestOutWire* out_req) noexcept {
    if (!pm_mod || !out_req) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    *out_req = PscGetRequestOutWire{};
    SfDispatchParams disp{};
    return serviceDispatchImpl(pm_mod, kPscModCmdGetRequest, nullptr, 0,
                               out_req, sizeof(*out_req), disp);
}

inline Result pscPmModuleFinalize(Service* pm_mod) noexcept {
    if (!pm_mod) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(pm_mod, kPscModCmdFinalize, nullptr, 0, nullptr, 0, disp);
}

inline Result pscPmModuleAcknowledgeEx(Service* pm_mod, uint32_t state) noexcept {
    if (!pm_mod) {
        return MAKERESULT(Module_Libnx, LibnxError_BadInput);
    }
    SfDispatchParams disp{};
    return serviceDispatchImpl(pm_mod, kPscModCmdAcknowledgeEx, &state, sizeof(state),
                               nullptr, 0, disp);
}

} // namespace ps5::ipc
