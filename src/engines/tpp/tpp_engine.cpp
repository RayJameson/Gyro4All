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
// The camera's look quaternion for the frame: FUN_14101c3f0(outer, quat) composes it into the orientation states
// (outer+0x90 = camera+0xB0, from outer+0xC0). It is the input delta itself, so adding the gyro here survives the
// per-frame recomputation that overwrote direct writes to +0xB0/+0xC0.
constexpr const char* kLookPattern =
    "48 83 EC 58 0F 29 74 24 40 0F 29 7C 24 30 44 0F 29 44 24 20 48 8B 05 25 CF B2 01 48 33 C4 48 89 44 24 10 "
    "0F 28 A9 C0 00 00 00 0F 28 32";
using LookFn = void(__fastcall*)(void* outer, float* q);
LookFn g_original_look = nullptr;
std::atomic<uintptr_t> g_outer{0};
std::atomic<float> g_pending_yaw{0};
std::atomic<float> g_pending_pitch{0};
std::atomic<ULONGLONG> g_next_look_log{0};
std::atomic<uintptr_t> g_seen_outer[8];  // diagnostic: every distinct outer the look function is called for

// A unit rotation quaternion (x,y,z,w) around the axis (ax,ay,az) by `angle` radians.
void quat_axis(float ax, float ay, float az, float angle, float q[4]) {
    const float h = angle * 0.5f;
    const float s = std::sin(h);
    q[0] = ax * s;
    q[1] = ay * s;
    q[2] = az * s;
    q[3] = std::cos(h);
}

// Hamilton product a * b.
void quat_mul(const float a[4], const float b[4], float out[4]) {
    out[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    out[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    out[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    out[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

// Yaw (right, radians) around the world up axis, then pitch (up, radians) around the local right axis.
void gyro_delta(float yaw, float pitch, float q[4]) {
    float qy[4], qp[4];
    quat_axis(0, 1, 0, -yaw, qy);
    quat_axis(1, 0, 0, pitch, qp);
    quat_mul(qp, qy, q);
}

void __fastcall hooked_look(void* outer, float* q) {
    const uintptr_t o = reinterpret_cast<uintptr_t>(outer);
    // Accumulate every distinct outer the look function is called with
    bool found = false;
    for (std::atomic<uintptr_t>& slot : g_seen_outer) {
        uintptr_t cur = slot.load(std::memory_order_relaxed);
        if (cur == o) { found = true; break; }
        if (cur == 0 && slot.compare_exchange_strong(cur, o)) { found = true; break; }
    }
    if (!found) {
        for (std::atomic<uintptr_t>& slot : g_seen_outer) {
            uintptr_t cur = slot.load(std::memory_order_relaxed);
            if (cur == 0) { slot.store(o, std::memory_order_relaxed); break; }
        }
    }

    const float yaw = g_pending_yaw.exchange(0, std::memory_order_relaxed);
    const float pitch = g_pending_pitch.exchange(0, std::memory_order_relaxed);
    if ((yaw != 0 || pitch != 0)) {
        float delta[4], out[4], in[4];
        for (int i = 0; i < 4; ++i) in[i] = q[i];
        gyro_delta(yaw, pitch, delta);
        quat_mul(delta, in, out);
        for (int i = 0; i < 4; ++i) q[i] = out[i];
        // Write the turned quaternion to every known camera outer's +0x90 state
        for (std::atomic<uintptr_t>& slot : g_seen_outer) {
            uintptr_t tgt = slot.load(std::memory_order_relaxed);
            if (tgt != 0) {
                mem::wr(tgt + 0x90, out[0]);
                mem::wr(tgt + 0x94, out[1]);
                mem::wr(tgt + 0x98, out[2]);
                mem::wr(tgt + 0x9C, out[3]);
            }
        }
        const ULONGLONG now = GetTickCount64();
        ULONGLONG next = g_next_look_log.load(std::memory_order_relaxed);
        if (now >= next && g_next_look_log.compare_exchange_strong(next, now + 1000)) {
            log("tpp: look injected yaw=%.2f pitch=%.2f q=(%.3f %.3f %.3f %.3f) -> (%.3f %.3f %.3f %.3f) to %d cameras", yaw, pitch,
                in[0], in[1], in[2], in[3], out[0], out[1], out[2], out[3], (int)g_seen_outer.size());
        }
    }
    g_original_look(outer, q);
}
using UpdateFn = void(__fastcall*)(void* self);
UpdateFn g_original_update = nullptr;
std::atomic<uintptr_t> g_controller{0};
std::atomic<ULONGLONG> g_next_update_log{0};
std::atomic<ULONGLONG> g_next_b0_request{0};
std::atomic<uintptr_t> g_listener{0};  // the input manager listener object (hooked_dispatch)

void __fastcall hooked_update(void* self) {
    const uintptr_t ctrl = reinterpret_cast<uintptr_t>(self);
    if (g_controller.exchange(ctrl) != ctrl) {
        g_outer.store(ctrl + 0x20, std::memory_order_relaxed);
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
    if (now >= next && g_next_update_log.compare_exchange_strong(next, now + 2000)) {
        float acc = 0, yaw_rate = 0, idx = 0, flag = 0, aim = 0, ang = 0;
        mem::rd(ctrl + 0x348, acc);       // outer+0x328: the stick look accumulator
        mem::rd(ctrl + 0x2EC, yaw_rate);  // outer+0x2cc: this call's turn
        mem::rd(ctrl + 0x3A0, idx);      // outer+0x380: stick curve index
        mem::rd(ctrl + 0x344, flag);     // outer+0x324
        mem::rd(ctrl + 0x2C4, aim);      // outer+0x2a4
        mem::rd(ctrl + 0x2C0, ang);      // outer+0x2a0: the atan2f angle
        log("tpp: fields acc=%.4f rate=%.5f idx=%.1f flag=%.3f aim=%.3f ang=%.3f b0=%.3f c0=%.3f",
            acc, yaw_rate, idx, flag, aim, ang, b0[3], c0[3]);
    }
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
            // The input manager's own mouse listeners (walked by FUN_140031900 on every mouse move): these get the
            // cursor position and the dx/dy, so one of them turns the camera.
            const uintptr_t head = obj + 0x68;
            uintptr_t m = mem::rdp(head);
            for (int i = 0; m && m != head && i < 32; ++i) {
                const uintptr_t o = mem::rdp(m + 0x14);
                const uintptr_t v = o ? mem::rdp(o) : 0;
                const uintptr_t h = v ? mem::rdp(v + 0x18) : 0;
                const uintptr_t flag = o ? mem::rdp(o + 0x18) : 0;
                log("tpp: mouse listener %p vtable %p handler %s position=%s", reinterpret_cast<void*>(o),
                    reinterpret_cast<void*>(v), mem::module_offset(h).c_str(), flag ? "clamped" : "normalized");
                m = mem::rdp(m);
            }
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
        {
            std::vector<uint8_t> bytes, mask;
            mem::parse_pattern(kLookPattern, bytes, mask);
            const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
            const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
            if (hits.size() == 1 && hooks::hook_function(reinterpret_cast<void*>(hits[0]),
                                                        reinterpret_cast<void*>(&hooked_look),
                                                        reinterpret_cast<void**>(&g_original_look)))
                log("tpp: look quaternion hooked at %s", mem::module_offset(hits[0]).c_str());
            else
                log("tpp: look quaternion %s: no gyro injection",
                    hits.empty() ? "not found" : hits.size() > 1 ? "not unique" : "hook failed");
        }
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
        f.no_camera = false;
        f.target = "look quaternion";
        f.zoom_fov = zoom_fov(g_camera.load(std::memory_order_relaxed));
        return f;
    }

    // The gyro's turn is added to the camera's look quaternion in hooked_look (radians).
    bool apply(double pitch, double yaw) override {
        constexpr double kDegToRad = 3.14159265358979 / 180.0;
        g_pending_yaw.fetch_add(float(yaw * kDegToRad), std::memory_order_relaxed);
        g_pending_pitch.fetch_add(float(pitch * kDegToRad), std::memory_order_relaxed);
        return true;
    }

    std::string status_scene() const override {
        return std::format("view=default camera={} input={} (gyro into the look quaternion)",
                           mem::module_offset(g_camera.load()).c_str(), mem::module_offset(g_listener.load()).c_str());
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
