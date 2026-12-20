// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 gfgerard and the Gyro4All contributors
// Additional permissions under GNU GPL version 3 section 7: see COPYING.md

// Metal Gear Solid V: The Phantom Pain (Fox Engine), mgsvtpp.exe, x64 (games/MGSV/MODDING_PLAN.md, 2026-12-20).
// The gyro is given to the game as right-stick input (the core's blind stick fallback, EngineFrame::no_camera), so
// the game's own camera controller keeps the character in frame, its pitch limits, aiming and menus, and no camera
// memory is written. (Writing the camera quaternion at +0xF0 turned the view without moving the orbit; writing the
// camera controller's orientation quaternions at +0xb0/+0xc0 kept the character in frame but limited the turn to the
// menu camera's small arc.)
//
// The render camera copy (verified at mgsvtpp.exe+0x44E960 on EN 1.0.15.4) is hooked read-only for the FOV:
//   movaps xmm0,[rdx]         ; source quaternion (x,y,z,w)
//   movaps [rcx+0xF0],xmm0    ; camera_struct + 0xF0 = view quaternion
//   movaps xmm1,[rdx+0x10]    ; source position (x,y,z)
//   movaps [rcx+0x100],xmm1   ; camera_struct + 0x100 = position
//   ret
// camera_struct + 0x0C holds the focal length of a 24 x 36 mm lens (higher = more zoomed).
//
// MGSV pumps messages with GetMessageW (not PeekMessageW), so the core's PeekMessageW frame hook never fires: this
// module drives the gyro frame itself (Engine::frame_source), on a thread of its own (frame_thread). GyroLib needs one
// thread for its lifetime (a second thread's SDL pump fails with -1 and disables the gyro for the session).
// Offline single-player only: never use in MGO / FOB (online).
#include "tpp.hpp"

#include "engine.hpp"
#include "fov.hpp"
#include "hooks.hpp"
#include "log.hpp"
#include "mem.hpp"
#include "writewatch.hpp"

#include <windows.h>

#include <algorithm>
#include <cstring>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace gyro4all::tpp {

namespace {

constexpr const char* kCopyPattern = "0F 28 02 0F 29 81 F0 00 00 00 0F 28 4A 10 0F 29 89 00 01 00 00 C3";
constexpr uintptr_t kFovOff = 0x0C;  // focal length (float; FOV of a 24 x 36 mm lens, horizontal)

// Player2CameraController::UpdateCamera (+0x1115ED0), hooked read-only for diagnostics: its this pointer and the
// look-input delta quaternion at +0x1B0 (which the game composes into the orientation states at +0xB0/+0xC0).
constexpr const char* kUpdatePattern = "4C 8B DC 49 89 5B 18 55 56 57 41 54 41 57 49 8D AB F8 FA FF FF 48 81 EC";
constexpr uintptr_t kDeltaOff = 0x1B0;
using UpdateFn = void(__fastcall*)(void* self);
UpdateFn g_original_update = nullptr;
uintptr_t g_update_addr = 0;
std::atomic<uintptr_t> g_controller{0};
std::atomic<ULONGLONG> g_next_update_log{0};
std::atomic<ULONGLONG> g_next_b0_request{0};

void __fastcall hooked_update(void* self) {
    const uintptr_t ctrl = reinterpret_cast<uintptr_t>(self);
    if (g_controller.exchange(ctrl) != ctrl) {
        log("tpp: camera update controller %p on thread %lu", self, GetCurrentThreadId());
    }
    const ULONGLONG now = GetTickCount64();
    float d0[4] = {}, b0[4] = {}, c0[4] = {};
    if (ctrl) {
        mem::rd(ctrl + kDeltaOff, d0);
        mem::rd(ctrl + 0xB0, b0);
        mem::rd(ctrl + 0xC0, c0);
    }
    g_original_update(self);
    if (!ctrl) return;
    float d1[4] = {}, b1[4] = {}, c1[4] = {};
    mem::rd(ctrl + kDeltaOff, d1);
    mem::rd(ctrl + 0xB0, b1);
    mem::rd(ctrl + 0xC0, c1);
    const auto diff = [](const float* a, const float* b) {
        float m = 0;
        for (int i = 0; i < 4; ++i) m = std::max(m, std::fabs(a[i] - b[i]));
        return m;
    };
    const float db = diff(b0, b1), dc = diff(c0, c1), dd = diff(d0, d1);
    // Watch the input manager's normalized cursor position (listener+0x40): whatever reads it each frame is the
    // consumer of the mouse input.
    ULONGLONG req = g_next_b0_request.load(std::memory_order_relaxed);
    if (g_listener.load(std::memory_order_relaxed) && now >= req &&
        g_next_b0_request.compare_exchange_strong(req, now + 25000))
        writewatch::request("input+40", 30, "tpp: who reads the mouse cursor input");
    ULONGLONG next = g_next_update_log.load(std::memory_order_relaxed);
    if ((db > 1e-6f || dc > 1e-6f || dd > 1e-6f) && now >= next &&
        g_next_update_log.compare_exchange_strong(next, now + 500)) {
        log("tpp: changed self=%p db0=%.5f dc0=%.5f d1b0=%.5f | 1b0 in=(%.3f %.3f %.3f %.3f) out=(%.3f %.3f %.3f %.3f) b0 in=(%.3f %.3f %.3f %.3f) out=(%.3f %.3f %.3f %.3f)",
            self, db, dc, dd, d0[0], d0[1], d0[2], d0[3], d1[0], d1[1], d1[2], d1[3], b0[0], b0[1], b0[2], b0[3],
            b1[0], b1[1], b1[2], b1[3]);
    }
}

// FOV model: horizontal_fov = 2 * atan(18 / focal_length) (18 = 36 mm frame / 2).
constexpr double kFrameHalf = 18.0;
constexpr double kDefaultFocal = 21.0;  // unzoomed third-person focal length

std::atomic<uintptr_t> g_camera{0};  // the render camera struct, captured by the copy hook

Engine::FrameFn g_frame = nullptr;

using CopyFn = void(__fastcall*)(void* camera, void* transform);
CopyFn g_original = nullptr;

// Read-only: lets the game write the render camera, then remembers the struct for its FOV.
void __fastcall hooked_copy(void* camera, void* transform) {
    g_original(camera, transform);
    g_camera.store(reinterpret_cast<uintptr_t>(camera), std::memory_order_relaxed);
}

// The one thread that runs the gyro frame (Engine::frame_source).
DWORD WINAPI frame_thread(void*) {
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    log("tpp: gyro frame thread %lu (%s timer)", GetCurrentThreadId(), timer ? "high-resolution" : "Sleep");
    LARGE_INTEGER due{};
    due.QuadPart = -20000;  // 2 ms, in 100 ns units (the gyro samples ~160 times a second)
    for (;;) {
        if (timer && SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(timer, INFINITE);
        else Sleep(2);
        g_frame();
    }
}

// UpdateCamera's own store of +0xB0 (movaps [rcx+0xB0], xmm0 at +0x16C) writes the same value back while +0x1B0
// is identity; NOP it so a hardware write watch on +0xB0 only sees the real input code.
bool patch_b0_store() {
    constexpr size_t kStoreOff = 0x16C;  // 0x111603C - 0x1115ED0
    constexpr uint8_t kExpected[] = {0x0F, 0x29, 0x81, 0xB0, 0x00, 0x00, 0x00};
    auto* at = reinterpret_cast<uint8_t*>(g_update_addr + kStoreOff);
    if (std::memcmp(at, kExpected, sizeof kExpected) != 0) {
        log("tpp: +0xB0 store not patched (unexpected bytes at %s)", mem::module_offset(g_update_addr + kStoreOff).c_str());
        return false;
    }
    DWORD old = 0;
    if (!VirtualProtect(at, sizeof kExpected, PAGE_EXECUTE_READWRITE, &old)) return false;
    std::memset(at, 0x90, sizeof kExpected);
    VirtualProtect(at, sizeof kExpected, old, &old);
    FlushInstructionCache(GetCurrentProcess(), at, sizeof kExpected);
    log("tpp: +0xB0 store NOPed at %s (a write watch now sees only the input writer)",
        mem::module_offset(g_update_addr + kStoreOff).c_str());
    return true;
}

bool find_and_hook_update() {
    std::vector<uint8_t> bytes, mask;
    mem::parse_pattern(kUpdatePattern, bytes, mask);
    const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
    const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
    if (hits.size() != 1) {
        log("tpp: camera update %s: no diagnostics", hits.empty() ? "not found" : "not unique");
        return false;
    }
    if (!hooks::hook_function(reinterpret_cast<void*>(hits[0]), reinterpret_cast<void*>(&hooked_update),
                              reinterpret_cast<void**>(&g_original_update))) {
        log("tpp: camera update hook failed at %s", mem::module_offset(hits[0]).c_str());
        return false;
    }
    g_update_addr = hits[0];
    log("tpp: camera update hooked at %s (diagnostic)", mem::module_offset(hits[0]).c_str());
    return true;
}

// Input event dispatch (FUN_140031af0): walks the registered input listeners and calls vtable[0x28] on each with
// the event struct. Hooking it names the listeners (one of them turns the camera from the mouse/stick).
constexpr const char* kDispatchPattern =
    "40 53 48 83 EC 40 48 C7 44 24 20 FE FF FF FF 48 8B D9 8B 05 58 8B B2 02 A8 01 75 22";
constexpr uintptr_t kDispatchRva = 0x31AF0;
constexpr uintptr_t kListRangeRva = 0x25110;   // FUN_140025110(list, out {head, begin})
constexpr uintptr_t kInputListRva = 0x2B5A5F0;  // DAT_142b5a5f0
using DispatchFn = void(__fastcall*)(void* event);
DispatchFn g_original_dispatch = nullptr;
uintptr_t g_image_base = 0;
std::atomic<uintptr_t> g_listener{0};
std::atomic<ULONGLONG> g_next_listener_log{0};

void __fastcall hooked_dispatch(void* event) {
    const ULONGLONG now = GetTickCount64();
    ULONGLONG next = g_next_listener_log.load(std::memory_order_relaxed);
    if (now >= next && g_next_listener_log.compare_exchange_strong(next, now + 5000)) {
        uintptr_t range[2] = {};
        auto list_range = reinterpret_cast<void(__fastcall*)(void*, void*)>(g_image_base + kListRangeRva);
        list_range(reinterpret_cast<void*>(g_image_base + kInputListRva), range);
        uintptr_t node = range[1];
        const uintptr_t head = range[0] + 0x20;
        for (int n = 0; node != head && n < 32; ++n) {
            const uintptr_t obj = mem::rdp(node + 0x14);
            const uintptr_t vt = obj ? mem::rdp(obj) : 0;
            const uintptr_t fn = vt ? mem::rdp(vt + 0x28) : 0;
            g_listener.store(obj, std::memory_order_relaxed);
            log("tpp: input listener %p vtable %p handler %s (event %p)", reinterpret_cast<void*>(obj),
                reinterpret_cast<void*>(vt), mem::module_offset(fn).c_str(), event);
            node = mem::rdp(node + 8);
        }
    }
    g_original_dispatch(event);
}

bool find_and_hook_dispatch() {
    std::vector<uint8_t> bytes, mask;
    mem::parse_pattern(kDispatchPattern, bytes, mask);
    const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
    const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
    if (hits.size() != 1) {
        log("tpp: input dispatch %s: no listener names", hits.empty() ? "not found" : "not unique");
        return false;
    }
    g_image_base = hits[0] - kDispatchRva;
    if (!hooks::hook_function(reinterpret_cast<void*>(hits[0]), reinterpret_cast<void*>(&hooked_dispatch),
                              reinterpret_cast<void**>(&g_original_dispatch))) {
        log("tpp: input dispatch hook failed at %s", mem::module_offset(hits[0]).c_str());
        return false;
    }
    log("tpp: input dispatch hooked at %s (diagnostic)", mem::module_offset(hits[0]).c_str());
    return true;
}

bool find_and_hook_copy() {
    std::vector<uint8_t> bytes, mask;
    mem::parse_pattern(kCopyPattern, bytes, mask);
    const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
    const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
    if (hits.size() != 1) {
        log("tpp: camera copy %s (another build?): no FOV, gyro still as right stick",
            hits.empty() ? "not found" : "not unique");
        return false;
    }
    if (!hooks::hook_function(reinterpret_cast<void*>(hits[0]), reinterpret_cast<void*>(&hooked_copy),
                              reinterpret_cast<void**>(&g_original))) {
        log("tpp: camera copy hook failed at %s: no FOV, gyro still as right stick",
            mem::module_offset(hits[0]).c_str());
        return false;
    }
    log("tpp: camera copy hooked at %s (FOV only)", mem::module_offset(hits[0]).c_str());
    return true;
}

class TppEngine final : public Engine {
public:
    const char* name() const override { return "Tpp"; }

    bool detect(const std::wstring& exe_path) const override {
        const size_t slash = exe_path.find_last_of(L"\\/");
        return _wcsicmp(exe_path.c_str() + slash + 1, L"mgsvtpp.exe") == 0;
    }

    void configure() override {
        zoom_reference_ = fov::reference_setting();
        find_and_hook_copy();  // in DllMain: the copy hook only reads the camera's FOV
        find_and_hook_update();
        find_and_hook_dispatch();
        writewatch::provide("cam", [] { return g_controller.load(); });
        writewatch::provide("input", [] { return g_listener.load(); });
    }
    void settings_changed() override { zoom_reference_ = fov::reference_setting(); }

    std::vector<ViewInfo> views() const override { return {{1, "Default", 0, true}}; }

    // MGSV uses GetMessageW, so the core's PeekMessageW hook never fires: this module drives the frame on frame_thread.
    bool frame_source(FrameFn frame) override {
        g_frame = frame;
        if (HANDLE thread = CreateThread(nullptr, 0, &frame_thread, nullptr, 0, nullptr)) {
            CloseHandle(thread);
            return true;
        }
        log("tpp: can't start the gyro frame thread (error %lu); no gyro frame", GetLastError());
        return false;
    }

    EngineFrame read_frame() override {
        EngineFrame f;
        f.in_game = true;
        f.view_id = 1;
        f.no_camera = true;  // gyro as right-stick input: the game's own camera moves it
        f.target = "right stick (no camera writes)";
        f.zoom_fov = zoom_fov(g_camera.load(std::memory_order_relaxed));
        return f;
    }

    bool apply(double, double) override { return false; }  // no direct writes; the stick fallback sends the turn

    std::string status_scene() const override {
        return std::format("view=default camera={} (gyro as right stick)", mem::module_offset(g_camera.load()).c_str());
    }

    void status_details() override {
        const uintptr_t cam = g_camera.load();
        float fl = 0;
        if (cam && mem::rd(cam + kFovOff, fl) && fl > 0.01f) {
            log("tpp: focal length %.1f (horizontal fov %.1f)",
                fl, 2 * std::atan(kFrameHalf / fl) * 180 / std::numbers::pi);
        }
    }

    // No menu/pause signal yet: GyroLib calibrates "any time".
    bool sees_menus() const override { return false; }

private:
    std::optional<ZoomFov> zoom_fov(uintptr_t cam) {
        float fl = 0;
        if (!cam || !mem::rd(cam + kFovOff, fl) || !(fl > 0.01f)) return std::nullopt;
        const double horizontal = 2 * std::atan(kFrameHalf / fl) * 180 / std::numbers::pi;
        const double aspect = fov::game_window_aspect();
        if (aspect <= 0) return std::nullopt;
        ZoomFov z;
        z.current_vertical = fov::vertical_from_horizontal(horizontal, aspect);
        const double ref = zoom_reference_ > 0
                               ? zoom_reference_
                               : 2 * std::atan(kFrameHalf / kDefaultFocal) * 180 / std::numbers::pi;
        z.reference_vertical = fov::vertical_from_horizontal(ref, aspect);
        if (!fov::is_valid(z.current_vertical) || !fov::is_valid(z.reference_vertical)) return std::nullopt;
        return z;
    }

    double zoom_reference_ = 0;  // ZoomReferenceFOV= (horizontal degrees), 0: the default (focal 21)
};

}  // namespace

Engine& engine() {
    static TppEngine e;
    return e;
}

}  // namespace gyro4all::tpp
