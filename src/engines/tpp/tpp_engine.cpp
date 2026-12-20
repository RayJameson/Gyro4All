// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 gfgerard and the Gyro4All contributors
// Additional permissions under GNU GPL version 3 section 7: see COPYING.md

// Metal Gear Solid V: The Phantom Pain (Fox Engine), mgsvtpp.exe, x64 (games/MGSV/MODDING_PLAN.md, 2026-12-20).
// The Fox Engine keeps the camera orientation as a quaternion, not yaw/pitch floats. Gameplay: the gyro delta is
// appended to the view-input delta quaternion (+0x1b0) at the start of Player2CameraController::UpdateCamera
// (mgsvtpp.exe+0x1115ED0), which the game composes into the camera orientation (+0xb0/+0xc0) and uses to compute
// both the camera position/arm and the view. (Rotating the final render quaternion at +0xF0 afterwards turned the
// view without moving the camera's orbit, so the character drifted out of frame.)
// Menu/ACC: UpdateCamera doesn't run there; the copy hook below turns the menu camera instead.
//
// The render camera copy (verified at mgsvtpp.exe+0x44E960 on EN 1.0.15.4):
//   movaps xmm0,[rdx]         ; source quaternion (x,y,z,w)
//   movaps [rcx+0xF0],xmm0    ; camera_struct + 0xF0 = view quaternion
//   movaps xmm1,[rdx+0x10]    ; source position (x,y,z)
//   movaps [rcx+0x100],xmm1   ; camera_struct + 0x100 = position
//   ret
// Its struct holds the FOV at +0x0C: focal length of a 24 x 36 mm lens (higher = more zoomed).
//
// MGSV pumps messages with GetMessageW (not PeekMessageW), so the core's PeekMessageW frame hook never fires: this
// module drives the gyro frame itself (Engine::frame_source), on a thread of its own (frame_thread). The hooks run
// on several game threads (the menu camera on the game thread, reflection cameras on render workers), so they must
// not run the frame: GyroLib needs one thread for its lifetime (a second thread's SDL pump fails with -1 and disables
// the gyro for the session).
// Offline single-player only: never use in MGO / FOB (online).
#include "tpp.hpp"

#include "engine.hpp"
#include "fov.hpp"
#include "hooks.hpp"
#include "log.hpp"
#include "mem.hpp"

#include <windows.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cwchar>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace gyro4all::tpp {

namespace {

constexpr const char* kCopyPattern = "0F 28 02 0F 29 81 F0 00 00 00 0F 28 4A 10 0F 29 89 00 01 00 00 C3";
constexpr uintptr_t kQuatOff = 0xF0;  // view quaternion (float x,y,z,w)
constexpr uintptr_t kFovOff = 0x0C;   // focal length (float; FOV of a 24 x 36 mm lens, horizontal)

// FOV model: horizontal_fov = 2 * atan(18 / focal_length) (18 = 36 mm frame / 2).
constexpr double kFrameHalf = 18.0;
constexpr double kDefaultFocal = 21.0;  // unzoomed third-person focal length

std::atomic<uintptr_t> g_camera{0};  // the render camera struct, captured by the hook
std::atomic<double> g_yaw{0};    // radians, the gyro's total turn (the menu copy-hook fallback's offset)
std::atomic<double> g_pitch{0};
std::atomic<double> g_dyaw{0};   // radians, the gyro's turn since the last UpdateCamera call
std::atomic<double> g_dpitch{0};

Engine::FrameFn g_frame = nullptr;

// Diagnostic: which threads call the copy hook and how often (logged every 10 s).
struct ThreadStats {
    std::atomic<DWORD> thread{0};
    std::atomic<uint32_t> calls{0};
};
ThreadStats g_threads[8];
std::atomic<ULONGLONG> g_next_report{0};

void note_call() {
    const DWORD self = GetCurrentThreadId();
    ThreadStats* slot = nullptr;
    for (ThreadStats& t : g_threads) {
        DWORD cur = t.thread.load(std::memory_order_relaxed);
        if (cur == self) {
            slot = &t;
            break;
        }
        if (cur == 0 && t.thread.compare_exchange_strong(cur, self)) {
            slot = &t;
            break;
        }
    }
    if (slot) slot->calls.fetch_add(1, std::memory_order_relaxed);
    const ULONGLONG now = GetTickCount64();
    ULONGLONG next = g_next_report.load(std::memory_order_relaxed);
    if (now < next || !g_next_report.compare_exchange_strong(next, now + 10000)) return;
    std::string line;
    for (ThreadStats& t : g_threads)
        if (const DWORD tid = t.thread.load())
            line += std::format(" {}:{}", tid, t.calls.exchange(0));
    log("tpp: camera copy calls in the last 10 s (thread:calls):%s", line.c_str());
}

using CopyFn = void(__fastcall*)(void* camera, void* transform);
CopyFn g_original = nullptr;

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

// Rotate the camera quaternion `q` (x,y,z,w) by yaw (right, rad) and pitch (up, rad).
//
// shortcut: the axis assignment and signs assume the standard "camera looks down -Z, up +Y" convention; they are the
// first thing to flip in game if the view turns on the wrong axis or the wrong way (yaw around +Y by -yaw, pitch
// around +X by +pitch). Verify on hardware.
void gyro_delta(float yaw, float pitch, float q[4]) {
    float qy[4], qp[4];
    quat_axis(0, 1, 0, -yaw, qy);
    quat_axis(1, 0, 0, pitch, qp);
    quat_mul(qp, qy, q);
}

void rotate_camera(float q[4], float yaw, float pitch) {
    float delta[4], out[4];
    gyro_delta(yaw, pitch, delta);
    quat_mul(delta, q, out);
    for (int i = 0; i < 4; ++i) q[i] = out[i];
}

// Player2CameraController::UpdateCamera (+0x1115ED0): at entry it composes the look-input delta quaternion at
// this+0x1b0 into its two persistent orientation states (+0xb0 and +0xc0), and everything after (camera arm, target,
// final view) derives from those. Right-multiply the gyro delta into +0xb0/+0xc0 before calling the game's update,
// so the game computes position and view with it. (+0x1b0 itself may persist across frames: writing there re-applied
// the delta every frame and tumbled the camera.)
constexpr const char* kUpdatePattern = "4C 8B DC 49 89 5B 18 55 56 57 41 54 41 57 49 8D AB F8 FA FF FF 48 81 EC";
constexpr uintptr_t kOrientOff = 0xB0;  // camera orientation quaternion (float x,y,z,w)
constexpr uintptr_t kBasisOff = 0xC0;   // second orientation state the input delta also turns
constexpr uintptr_t kDeltaOff = 0x1B0;  // look-input delta quaternion (diagnostic only)
std::atomic<ULONGLONG> g_last_update{0};  // GetTickCount64 of the last UpdateCamera call (gameplay camera active)
std::atomic<uintptr_t> g_last_self{0};
std::atomic<ULONGLONG> g_next_update_log{0};

using UpdateFn = void(__fastcall*)(void* self);
UpdateFn g_original_update = nullptr;

void log_update(void* self, uintptr_t ctrl) {
    const ULONGLONG now = GetTickCount64();
    ULONGLONG next = g_next_update_log.load(std::memory_order_relaxed);
    if (now < next || !g_next_update_log.compare_exchange_strong(next, now + 2000)) return;
    float d0[4] = {}, b0[4] = {}, c0[4] = {};
    mem::rd(ctrl + kDeltaOff, d0);
    mem::rd(ctrl + kOrientOff, b0);
    mem::rd(ctrl + kBasisOff, c0);
    log("tpp: update self=%p tid=%lu | delta=(%.3f %.3f %.3f %.3f) b0=(%.3f %.3f %.3f %.3f) c0=(%.3f %.3f %.3f %.3f)",
        self, GetCurrentThreadId(), d0[0], d0[1], d0[2], d0[3], b0[0], b0[1], b0[2], b0[3], c0[0], c0[1], c0[2], c0[3]);
}

void __fastcall hooked_update(void* self) {
    g_last_update.store(GetTickCount64(), std::memory_order_relaxed);
    const uintptr_t ctrl = reinterpret_cast<uintptr_t>(self);
    if (g_last_self.exchange(ctrl) != ctrl)
        log("tpp: camera update controller %p on thread %lu", self, GetCurrentThreadId());
    const double yaw = g_dyaw.exchange(0.0);
    const double pitch = g_dpitch.exchange(0.0);
    if (ctrl && (yaw != 0.0 || pitch != 0.0)) {
        float delta[4], q[4], out[4];
        gyro_delta(static_cast<float>(yaw), static_cast<float>(pitch), delta);
        for (const uintptr_t off : {kOrientOff, kBasisOff}) {
            if (mem::rd(ctrl + off, q)) {
                quat_mul(q, delta, out);  // right-multiply: the input delta is in the camera's local frame
                mem::guarded_store(ctrl + off, out, sizeof out);
            }
        }
    }
    if (ctrl) log_update(self, ctrl);
    g_original_update(self);
}

// __fastcall: rcx = camera struct, rdx = source transform. Runs once per frame per camera. Lets the game write the
// base quaternion, then applies the gyro's total turn on top of it.
void __fastcall hooked_copy(void* camera, void* transform) {
    note_call();
    g_original(camera, transform);
    const uintptr_t cam = reinterpret_cast<uintptr_t>(camera);
    g_camera.store(cam, std::memory_order_relaxed);
    // Gameplay drives the camera through UpdateCamera (which positions it as well); the copy hook only turns the
    // menu/ACC camera, where UpdateCamera isn't running.
    if (GetTickCount64() - g_last_update.load(std::memory_order_relaxed) < 500) return;
    const double yaw = g_yaw.load(std::memory_order_relaxed);
    const double pitch = g_pitch.load(std::memory_order_relaxed);
    if ((yaw != 0.0 || pitch != 0.0) && cam) {
        float q[4];
        if (mem::rd(cam + kQuatOff, q)) {
            rotate_camera(q, static_cast<float>(yaw), static_cast<float>(pitch));
            mem::guarded_store(cam + kQuatOff, q, sizeof q);
        }
    }
}

bool find_and_hook(const char* pattern, void* replacement, void** original, const char* label) {
    std::vector<uint8_t> bytes, mask;
    mem::parse_pattern(pattern, bytes, mask);
    const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
    const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
    if (hits.size() != 1) {
        log("tpp: %s %s (another build?): no gyro", label, hits.empty() ? "not found" : "not unique");
        return false;
    }
    if (!hooks::hook_function(reinterpret_cast<void*>(hits[0]), replacement, original)) {
        log("tpp: %s hook failed at %s", label, mem::module_offset(hits[0]).c_str());
        return false;
    }
    log("tpp: %s hooked at %s", label, mem::module_offset(hits[0]).c_str());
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
        // In DllMain: the copy hook reads the FOV and drives the menu camera (the gyro frame runs on frame_thread).
        hooked_ = find_and_hook(kUpdatePattern, reinterpret_cast<void*>(&hooked_update),
                                reinterpret_cast<void**>(&g_original_update), "camera update");
        const bool copy = find_and_hook(kCopyPattern, reinterpret_cast<void*>(&hooked_copy),
                                        reinterpret_cast<void**>(&g_original), "camera copy");
        if (!copy) log("tpp: no FOV source (camera copy not hooked): zoom compensation off");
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
        if (!hooked_) {
            f.in_game = true;
            f.view_id = 1;
            f.no_camera = true;
            f.target = "no camera hook (gyro as right stick)";
            return f;
        }
        f.in_game = true;
        f.view_id = 1;
        f.zoom_fov = zoom_fov(g_camera.load(std::memory_order_relaxed));
        return f;
    }

    // Degrees, the gyro's senses (pitch up, yaw right); the UpdateCamera hook injects them into the camera's input
    // delta (gameplay), the copy hook turns the menu camera.
    bool apply(double pitch, double yaw) override {
        constexpr double kRad = std::numbers::pi / 180;
        g_yaw.fetch_add(yaw * kRad);
        g_pitch.fetch_add(pitch * kRad);
        g_dyaw.fetch_add(yaw * kRad);
        g_dpitch.fetch_add(pitch * kRad);
        return true;
    }

    std::string status_scene() const override {
        if (!hooked_) return "view=default (Tpp: no camera hook, gyro as right stick)";
        return std::format("view=default camera={}", mem::module_offset(g_camera.load()).c_str());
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

    bool hooked_ = false;
    double zoom_reference_ = 0;  // ZoomReferenceFOV= (horizontal degrees), 0: the default (focal 21)
};

}  // namespace

Engine& engine() {
    static TppEngine e;
    return e;
}

}  // namespace gyro4all::tpp
