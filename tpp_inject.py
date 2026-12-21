#!/usr/bin/env python3
"""One-shot: rewrite hooked_look to accumulate all seen camera outers
and inject the turned quaternion to each +0x90 state."""
import re

p = '/home/ray/.local/share/gyro4all-source/src/engines/tpp/tpp_engine.cpp'
with open(p, 'r') as f:
    s = f.read()

old = '''void __fastcall hooked_look(void* outer, float* q) {
    const float yaw = g_pending_yaw.exchange(0, std::memory_order_relaxed);
    const float pitch = g_pending_pitch.exchange(0, std::memory_order_relaxed);
    if ((yaw != 0 || pitch != 0)) {
        float delta[4], out[4], in[4];
        for (int i = 0; i < 4; ++i) in[i] = q[i];
        gyro_delta(yaw, pitch, delta);
        quat_mul(delta, in, out);
        for (int i = 0; i < 4; ++i) q[i] = out[i];
        uintptr_t tgt = reinterpret_cast<uintptr_t>(outer) + 0x90;
        mem::wr(tgt, out[0]);
        mem::wr(tgt + 4, out[1]);
        mem::wr(tgt + 8, out[2]);
        mem::wr(tgt + 12, out[3]);
        const ULONGLONG now = GetTickCount64();
        ULONGLONG next = g_next_look_log.load(std::memory_order_relaxed);
        if (now >= next && g_next_look_log.compare_exchange_strong(next, now + 1000)) {
            log("tpp: look injected yaw=%.2f pitch=%.2f q=(%.3f %.3f %.3f %.3f) -> (%.3f %.3f %.3f %.3f) wrote to outer+0x90", yaw, pitch,
                in[0], in[1], in[2], in[3], out[0], out[1], out[2], out[3]);
        }
    } else {
        g_original_look(outer, q);
    }'''

new = '''void __fastcall hooked_look(void* outer, float* q) {
    const uintptr_t o = reinterpret_cast<uintptr_t>(outer);
    // Accumulate every distinct outer the look function is called with
    bool new_older = false;
    for (std::atomic<uintptr_t>& slot : g_seen_outer) {
        uintptr_t cur = slot.load(std::memory_order_relaxed);
        if (cur == o) { new_older = true; break; }
        if (cur == 0 && slot.compare_exchange_strong(cur, o)) { new_older = true; break; }
    }
    // If this is a brand-new outer we haven't seen, add it
    if (!new_older) {
        for (std::atomic<uintptr_t>& slot : g_seen_outer) {
            uintptr_t cur = slot.load(std::memory_order_relaxed);
            if (cur == 0) { slot.store(o, std::memory_order_relaxed); new_older = true; break; }
        }
    }
    (void)new_older; // keep compiler happy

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
            log("tpp: look injected yaw=%.2f pitch=%.2f q=(%.3f %.3f %.3f %.3f) -> (%.3f %.3f %.3f %.3f) to %d known cameras",
                yaw, pitch, in[0], in[1], in[2], in[3], out[0], out[1], out[2], out[3],
                (int)g_seen_outer.size());
        }
    }
    g_original_look(outer, q);'''

assert old in s, "old string not found — check current file state"
s = s.replace(old, new, 1)

with open(p, 'w') as f:
    f.write(s)
print('done')