// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 gfgerard and the Gyro4All contributors
// Additional permissions under GNU GPL version 3 section 7: see COPYING.md

// Metal Gear Solid V: The Phantom Pain (Fox Engine), mgsvtpp.exe, x64 (games/MGSV/MODDING_PLAN.md, 2026-12-20).
// The Fox Engine keeps the camera orientation as a quaternion, not yaw/pitch floats, so there is no single angle to
// add to (as MGS4's module does). The gyro is applied as a quaternion rotation to the gameplay camera's orientation,
// inside tpp::gamecore::camera::Player2CameraController::UpdateCamera (verified at mgsvtpp.exe+0x1115ed0 on EN
// 1.0.15.4): its orientation quaternion at this+0xb0 is read first, updated by the stick's delta (+0x1b0), and written
// back. Rotating +0xb0 before the game's update bakes the gyro into the camera's own state, so the whole pipeline
// (smoothing, clamps, the derived +0xc0/+0xf30 orientations) applies to it.
//
// MGSV pumps messages with GetMessageW (not PeekMessageW), so the core's frame hook never fires: this module drives
// the gyro frame itself (Engine::frame_source) from the UpdateCamera hook, on its thread.
//
// The FOV (focal length of a 24 x 36 mm lens, higher = more zoomed) is read from the render camera struct that a
// second, per-frame copy function fills (mgsvtpp.exe+0x44E960, quat +0xF0 / pos +0x100 / FOV +0x0C).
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

// Player2CameraController::UpdateCamera (mgsvtpp.exe+0x1115ed0): reads this+0xb0 (orientation) and this+0x1b0 (delta),
// quaternion-multiplies, writes this+0xb0 back, then derives this+0xc0 and this+0xf30.
constexpr const char* kUpdatePattern = "4C 8B DC 49 89 5B 18 55 56 57 41 54 41 57 49 8D AB F8 FA FF FF 48 81 EC";
constexpr uintptr_t kQuatOff = 0xb0;  // orientation quaternion on the controller (float x,y,z,w)

// The render camera copy (mgsvtpp.exe+0x44E960): movaps [rcx+0xF0]<-quat, [rcx+0x100]<-pos; the same struct holds the
// FOV (focal length) at +0x0C.
constexpr const char* kCopyPattern = "0F 28 02 0F 29 81 F0 00 00 00 0F 28 4A 10 0F 29 89 00 01 00 00 C3";
constexpr uintptr_t kFovOff = 0x0C;  // focal length (float)

// FOV model: horizontal_fov = 2 * atan(18 / focal_length) (18 = 36 mm frame / 2).
constexpr double kFrameHalf = 18.0;
constexpr double kDefaultFocal = 21.0;  // unzoomed third-person focal length

std::atomic<uintptr_t> g_camera{0};  // the render camera struct (FOV), captured by the copy hook
std::atomic<double> g_yaw{0};        // radians, the gyro's turn since the hook last applied it
std::atomic<double> g_pitch{0};

Engine::FrameFn g_frame = nullptr;               // set by frame_source(): the core's run_frame
std::atomic<DWORD> g_frame_thread{0};            // the thread the gyro frame runs on
std::atomic<bool> g_other_thread_logged{false};

using CopyFn = void(__fastcall*)(void* camera, void* transform);
using UpdateFn = void(__fastcall*)(void* self);
CopyFn g_original_copy = nullptr;
UpdateFn g_original_update = nullptr;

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

// Rotate the camera quaternion `q` (x,y,z,w) by yaw (right, rad) and pitch (up, rad), in world axes.
//
// shortcut: the axis assignment and signs assume the standard "camera looks down -Z, up +Y" convention; they are the
// first thing to flip in game if the view turns on the wrong axis or the wrong way (yaw around world +Y by -yaw,
// pitch around world +X by +pitch). Verify on hardware.
void rotate_camera(float q[4], float yaw, float pitch) {
    float qy[4], qp[4], delta[4], out[4];
    quat_axis(0, 1, 0, -yaw, qy);
    quat_axis(1, 0, 0, pitch, qp);
    quat_mul(qp, qy, delta);
    quat_mul(delta, q, out);
    for (int i = 0; i < 4; ++i) q[i] = out[i];
}

// The render camera copy (runs for the menu camera, and for the final render): capture the struct for its FOV.
void __fastcall hooked_copy(void* camera, void* transform) {
    g_original_copy(camera, transform);
    g_camera.store(reinterpret_cast<uintptr_t>(camera), std::memory_order_relaxed);
}

// The gameplay camera update, once per frame: drive the gyro frame, then rotate the orientation by the gyro before
// the game applies its own stick delta on top.
void __fastcall hooked_update(void* self) {
    const DWORD thread = GetCurrentThreadId();
    DWORD expected = 0;
    if (g_frame_thread.compare_exchange_strong(expected, thread)) {
        log("tpp: first gyro frame on thread %lu", thread);
        expected = thread;
    }
    if (expected == thread && g_frame) {
        g_frame();  // read_frame -> GyroLib -> apply (accumulates g_yaw/g_pitch)
    } else if (!g_other_thread_logged.exchange(true)) {
        log("tpp: camera update also runs on thread %lu (gyro thread %lu); no gyro frame there", thread, expected);
    }

    const uintptr_t ctrl = reinterpret_cast<uintptr_t>(self);
    const double yaw = g_yaw.exchange(0.0);
    const double pitch = g_pitch.exchange(0.0);
    if ((yaw != 0.0 || pitch != 0.0) && ctrl) {
        float q[4];
        if (mem::rd(ctrl + kQuatOff, q)) {
            rotate_camera(q, static_cast<float>(yaw), static_cast<float>(pitch));
            mem::guarded_store(ctrl + kQuatOff, q, sizeof q);
        }
    }
    g_original_update(self);
}

bool hook_by_pattern(const char* pattern, void* replacement, void** original, const char* label) {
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
        // In DllMain: the hooks drive the gyro frame, so they can't wait for the first frame.
        hooked_ = hook_by_pattern(kUpdatePattern, reinterpret_cast<void*>(&hooked_update),
                                  reinterpret_cast<void**>(&g_original_update), "camera update");
        const bool fov_hooked = hook_by_pattern(kCopyPattern, reinterpret_cast<void*>(&hooked_copy),
                                                reinterpret_cast<void**>(&g_original_copy), "camera copy");
        if (!fov_hooked) log("tpp: no FOV source (camera copy not hooked): zoom compensation off");
    }
    void settings_changed() override { zoom_reference_ = fov::reference_setting(); }

    std::vector<ViewInfo> views() const override { return {{1, "Default", 0, true}}; }

    // MGSV uses GetMessageW, so the core's PeekMessageW hook never fires: this module drives the frame from the
    // camera update hook.
    bool frame_source(FrameFn frame) override {
        g_frame = frame;
        return true;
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

    // Degrees, the gyro's senses (pitch up, yaw right); applied to the camera quaternion by the hook.
    bool apply(double pitch, double yaw) override {
        constexpr double kRad = std::numbers::pi / 180;
        g_yaw.fetch_add(yaw * kRad);
        g_pitch.fetch_add(pitch * kRad);
        return true;
    }

    std::string status_scene() const override {
        if (!hooked_) return "view=default (Tpp: no camera hook, gyro as right stick)";
        return "view=default (Tpp camera)";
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
