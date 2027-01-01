// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 gfgerard and the Gyro4All contributors
// Additional permissions under GNU GPL version 3 section 7: see COPYING.md

// Metal Gear Solid V: The Phantom Pain (Fox Engine), mgsvtpp.exe, x64 (found on EN 1.0.15.4).
//
// The player camera adds the look input to its own pitch and yaw in one function (+0x11115A0), for the mouse and the
// stick alike: void look(camera, x, y, dt, pad). The gyro's turn is added to those two angles right before it runs, so
// it is 1:1 (no stick curve, no smoothing), the game's own pitch and yaw limits apply to it, and the game still sees
// the gamepad as the active device (its button prompts stay).
// In a car or tank the gyro has a view of its own: L2, a usual aim button for the gyro on foot, is the brake there.
// The game doesn't call it while something else has the camera (cutscenes, loading, scripted turns), and flags the look
// axes as masked while a menu has the stick: that is the gyro's gate.
//
// MGSV pumps messages with GetMessageW, so the core's PeekMessageW frame hook never fires: this module runs the gyro
// frame on a thread of its own (GyroLib needs one thread for its lifetime).
// Offline single-player only: never use in MGO / FOB (online).
#include "mgsv_tpp.hpp"

#include "engine.hpp"
#include "fov.hpp"
#include "hooks.hpp"
#include "log.hpp"
#include "mem.hpp"

#include <windows.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace gyro4all::mgsvTpp {

namespace {

constexpr const char* kLookPattern =
    "48 8B C4 F3 0F 11 58 20 53 48 81 EC C0 00 00 00 0F 29 70 E8 0F 29 78 D8 44 0F 29 50 A8 8B 81 14 08 00 00 48 8B D9";
// Loads the pointer to the script variables (Lua's `vars`), then adds playerVehicleGameObjectId's offset.
constexpr const char* kVehicleIdPattern = "4C 8B 05 ?? ?? ?? ?? 49 81 C0 10 01 00 00 8B 15";
constexpr uintptr_t kVehicleIdOff = 0x110;  // uint16, what the player rides
// The player camera.
constexpr uintptr_t kFlagsOff = 0x224;      // bit 5: the player turned the camera (set by the game for any look input)
constexpr uintptr_t kPitchOff = 0x290;      // float, radians, down positive
constexpr uintptr_t kYawOff = 0x294;        // float, radians, left positive
constexpr uintptr_t kLensOff = 0x380;       // render camera
constexpr uintptr_t kLookMaskOff = 0x814;   // bits 0 and 1: look X / Y masked
constexpr uintptr_t kFocalOff = 0x0C;       // in the render camera: focal length (float, 36 mm wide frame)
constexpr double kFrameHalf = 18.0;
constexpr double kDefaultFocal = 21.0;      // the game's own reference: it scales look input by 21 / focal length
constexpr ULONGLONG kLookTimeoutMs = 250;   // no look update for this long: the player doesn't have the camera

constexpr uint32_t kVehicleView = 2;        // GyroLib settings context

// A game object id is its type << 9 | its index. 50: GAME_OBJECT_TYPE_VEHICLE, the cars and tanks.
constexpr bool is_vehicle(uint16_t id) { return id >> 9 == 50; }
static_assert(is_vehicle(0x6400) && is_vehicle(0x6404));  // a tank and a car, read in game
static_assert(!is_vehicle(0x5800) && !is_vehicle(0x1A00) && !is_vehicle(0xFFFF));  // D-Walker, D-Horse, on foot

using LookFn = void(__fastcall*)(uintptr_t camera, float x, float y, float dt, void* pad);
LookFn g_original_look = nullptr;
std::atomic<float> g_pending_pitch{0}, g_pending_yaw{0};  // radians, in the camera's senses
std::atomic<float> g_pitch{0}, g_yaw{0}, g_focal{0};      // after the last look update
std::atomic<ULONGLONG> g_last_look{0};

Engine::FrameFn g_frame = nullptr;

void __fastcall hooked_look(uintptr_t camera, float x, float y, float dt, void* pad) {
    float& pitch = *reinterpret_cast<float*>(camera + kPitchOff);
    float& yaw = *reinterpret_cast<float*>(camera + kYawOff);
    if (!(*reinterpret_cast<uint32_t*>(camera + kLookMaskOff) & 3)) {
        const float turn_pitch = g_pending_pitch.exchange(0), turn_yaw = g_pending_yaw.exchange(0);
        if (turn_pitch != 0 || turn_yaw != 0) {
            pitch += turn_pitch;
            yaw += turn_yaw;
            *reinterpret_cast<uint32_t*>(camera + kFlagsOff) |= 0x20;
        }
        if (g_last_look.exchange(GetTickCount64()) == 0)
            log("mgsv_tpp: player camera %p on thread %lu", reinterpret_cast<void*>(camera), GetCurrentThreadId());
    }
    g_original_look(camera, x, y, dt, pad);  // adds the stick or mouse, wraps and limits both angles
    g_pitch = pitch;
    g_yaw = yaw;
    if (const uintptr_t lens = *reinterpret_cast<uintptr_t*>(camera + kLensOff))
        g_focal = *reinterpret_cast<float*>(lens + kFocalOff);
}

bool player_has_camera() {
    const ULONGLONG last = g_last_look.load();
    return last && GetTickCount64() - last < kLookTimeoutMs;
}

// The one thread that runs the gyro frame (Engine::frame_source).
DWORD WINAPI frame_thread(void*) {
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    log("mgsv_tpp: gyro frame thread %lu (%s timer)", GetCurrentThreadId(), timer ? "high-resolution" : "Sleep");
    LARGE_INTEGER due{};
    due.QuadPart = -20000;  // 2 ms, in 100 ns units
    for (;;) {
        if (timer && SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(timer, INFINITE);
        else Sleep(2);
        g_frame();
    }
}

double horizontal_fov(double focal) { return 2 * std::atan(kFrameHalf / focal) * 180 / std::numbers::pi; }

class MgsvTppEngine final : public Engine {
public:
    const char* name() const override { return "MgsvTpp"; }

    bool detect(const std::wstring& exe_path) const override {
        const size_t slash = exe_path.find_last_of(L"\\/");
        return _wcsicmp(exe_path.c_str() + slash + 1, L"mgsvtpp.exe") == 0;
    }

    void configure() override {
        zoom_reference_ = fov::reference_setting();
        std::vector<uint8_t> bytes, mask;
        mem::parse_pattern(kLookPattern, bytes, mask);
        const auto sections = mem::code_sections(reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr)));
        const auto hits = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
        if (hits.size() != 1) {
            log("mgsv_tpp: camera look update %s (another build?): no gyro", hits.empty() ? "not found" : "not unique");
        } else if (!hooks::hook_function(reinterpret_cast<void*>(hits[0]), reinterpret_cast<void*>(&hooked_look),
                                         reinterpret_cast<void**>(&g_original_look))) {
            log("mgsv_tpp: camera look update hook failed at %s: no gyro", mem::module_offset(hits[0]).c_str());
        } else {
            log("mgsv_tpp: camera look update hooked at %s", mem::module_offset(hits[0]).c_str());
        }
        bytes.clear();
        mask.clear();
        mem::parse_pattern(kVehicleIdPattern, bytes, mask);
        const auto vars = mem::find_pattern(sections, bytes.data(), mask.data(), bytes.size());
        int32_t rel = 0;
        if (vars.size() == 1 && mem::rd(vars[0] + 3, rel)) vars_ptr_ = vars[0] + 7 + rel;
        log("mgsv_tpp: vehicle id %s", vars_ptr_ ? "found" : "not found (another build?): the on-foot view in vehicles too");
    }
    void settings_changed() override { zoom_reference_ = fov::reference_setting(); }

    std::vector<ViewInfo> views() const override {
        // Hold R1, the binoculars.
        return {{1, "Default", 0, true}, {kVehicleView, "Vehicle", 0, true, {{"gyro.activation", 3}, {"activation.button", 11}}}};
    }

    bool frame_source(FrameFn frame) override {
        g_frame = frame;
        if (HANDLE thread = CreateThread(nullptr, 0, &frame_thread, nullptr, 0, nullptr)) {
            CloseHandle(thread);
            return true;
        }
        log("mgsv_tpp: can't start the gyro frame thread (error %lu); no gyro frame", GetLastError());
        return false;
    }

    EngineFrame read_frame() override {
        EngineFrame f;
        f.in_game = player_has_camera();
        const bool vehicle = in_vehicle();
        f.view_id = !f.in_game ? 0 : vehicle ? kVehicleView : 1;
        f.target = vehicle ? "player camera, in a vehicle" : "player camera";
        // A turn the camera never took must not jump in when the player gets it back.
        if (!f.in_game) g_pending_pitch = g_pending_yaw = 0;
        f.zoom_fov = zoom_fov();
        return f;
    }

    bool apply(double pitch, double yaw) override {
        if (!player_has_camera()) return false;
        constexpr double kDegToRad = std::numbers::pi / 180.0;
        g_pending_pitch.fetch_sub(float(pitch * kDegToRad));
        g_pending_yaw.fetch_sub(float(yaw * kDegToRad));
        return true;
    }

    std::string status_scene() const override {
        return std::format("view={} pitch={:.1f} yaw={:.1f} focal={:.1f}", !player_has_camera() ? "none" : in_vehicle() ? "vehicle" : "player camera",
                           g_pitch.load() * 180 / std::numbers::pi, g_yaw.load() * 180 / std::numbers::pi, g_focal.load());
    }

private:
    bool in_vehicle() const {
        uint16_t id = 0;
        const uintptr_t vars = vars_ptr_ ? mem::rdp(vars_ptr_) : 0;
        return vars && mem::rd(vars + kVehicleIdOff, id) && is_vehicle(id);
    }

    std::optional<ZoomFov> zoom_fov() const {
        const double focal = g_focal.load();
        const double aspect = fov::game_window_aspect();
        if (!(focal > 0.01) || aspect <= 0) return std::nullopt;
        ZoomFov z;
        z.current_vertical = fov::vertical_from_horizontal(horizontal_fov(focal), aspect);
        z.reference_vertical = fov::vertical_from_horizontal(
            zoom_reference_ > 0 ? zoom_reference_ : horizontal_fov(kDefaultFocal), aspect);
        if (!fov::is_valid(z.current_vertical) || !fov::is_valid(z.reference_vertical)) return std::nullopt;
        return z;
    }

    uintptr_t vars_ptr_ = 0;     // where the pointer to the script variables is, 0: not found
    double zoom_reference_ = 0;  // ZoomReferenceFOV= (horizontal degrees), 0: the default (focal 21)
};

}  // namespace

Engine& engine() {
    static MgsvTppEngine e;
    return e;
}

}  // namespace gyro4all::mgsvTpp
