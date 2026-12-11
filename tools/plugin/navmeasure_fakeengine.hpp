// navmeasure's FAKE ENGINE: compiled into navmeasure_enginetest.exe only (/DNAVMEASURE_FAKE_ENGINE),
// so navmeasure.cpp's real frame, request, row and command loops run in the selftest.
// Included inside navmeasure.cpp's unnamed namespace, before the engine access functions.
//
// Memory: explicit pieces (the clipMap arrays and root, the template's entity and client,
// the BG state region, the TLS slot, the level clock, the map name), then read-only zero
// windows, then nothing: a read or write anywhere else fails, as an unmapped address would.
// The fake Pmove faults as the engine does unless TLS+4 names the BG state,
// and moves origin by velocity x msec, rings one event, reads one BG byte into ps+0x3000, and writes 6 bytes
// of the BG state.
#pragma once
// (its standard headers are included at the top of navmeasure.cpp, outside the namespace)

namespace fake {
struct Piece { std::uint32_t va; std::vector<unsigned char> b; };
inline std::vector<Piece> g_pieces;
inline std::vector<std::pair<std::uint32_t, std::uint32_t>> g_zero;   // [lo, hi), read as zeros
constexpr std::uint32_t kSlotBlock = 0x00910000;                       // TLS block; the slot is +4
constexpr std::uint32_t kTemplateClient = 0x01C2D440, kTemplateEnt = 0x01A66E28;
constexpr std::uint32_t kPluginBase = 0x61000000, kTlsVector = 0x00920000;   // fake auxiliary plugin module and the thread's TLS vector
struct Scenario { int fault_at = -1, client_write_at = -1, ready_frame = 0, change_every = 0, changes = 0, air_frames = 0; };
inline Scenario g_sc;
inline int g_pmove_calls = 0, g_frame = 0;

inline Piece* find(std::uint32_t va, std::size_t n) {
    for (auto& p : g_pieces)
        if (va >= p.va && std::uint64_t(va) + n <= std::uint64_t(p.va) + p.b.size()) return &p;
    return nullptr;
}
inline bool read(std::uint32_t va, void* out, std::size_t n) {
    if (Piece* p = find(va, n)) { std::memcpy(out, p->b.data() + (va - p->va), n); return true; }
    for (const auto& z : g_zero)
        if (va >= z.first && std::uint64_t(va) + n <= z.second) { std::memset(out, 0, n); return true; }
    return false;
}
inline bool write(std::uint32_t va, const void* src, std::size_t n) {
    Piece* p = find(va, n);
    if (!p) return false;
    std::memcpy(p->b.data() + (va - p->va), src, n);
    return true;
}
inline void piece(std::uint32_t va, std::size_t n) { g_pieces.push_back({va, std::vector<unsigned char>(n)}); }
inline void put32(std::uint32_t va, std::uint32_t v) { write(va, &v, 4); }

// What the movement step needs and does, in miniature. Runs inside call_pmove's __try.
inline void pmove(void* pmv) {
    unsigned char* pm = static_cast<unsigned char*>(pmv);
    std::uint32_t slot = 0;
    read(kSlotBlock + 4, &slot, 4);
    ++g_pmove_calls;
    if (slot != 0x01BA0EA0 || pm[0x134] != 1 || g_pmove_calls == g_sc.fault_at)
        *reinterpret_cast<volatile int*>(0x10) = 0;          // the engine's fault at 0x41376c, in kind
    unsigned char* ps = reinterpret_cast<unsigned char*>(static_cast<std::uintptr_t>(navmeasure::get32(pm)));
    const std::int32_t now = navmeasure::geti32(pm + 4), was = navmeasure::geti32(ps + navmeasure::ps::command_time);
    const float dt = float(now - was) / 1000.0f;
    for (int i = 0; i < 3; ++i) {
        float o, v; std::memcpy(&o, ps + navmeasure::ps::origin + 4 * i, 4); std::memcpy(&v, ps + navmeasure::ps::velocity + 4 * i, 4);
        o = o + v * dt; std::memcpy(ps + navmeasure::ps::origin + 4 * i, &o, 4);
    }
    std::memcpy(ps + navmeasure::ps::command_time, &now, 4);
    const std::uint32_t seq = navmeasure::get32(ps + navmeasure::ps::event_seq), buttons = navmeasure::get32(pm + 8);
    const std::uint32_t ev = 200 + ((buttons & 0x400) ? 1 : 0), parm = std::uint32_t(now - was), next = seq + 1;
    std::memcpy(ps + navmeasure::ps::events + 4 * (seq & 3), &ev, 4);
    std::memcpy(ps + navmeasure::ps::event_parms + 4 * (seq & 3), &parm, 4);
    std::memcpy(ps + navmeasure::ps::event_seq, &next, 4);
    // Read one BG byte into the copy, far past the 0x1000 window, to verify a pinned BG region reaches it.
    unsigned char bg = 0; read(0x01BA0EA0 + 0x100, &bg, 1); ps[0x3000] = bg;
    unsigned char six[6] = {1, 2, 3, 4, 5, 6};
    for (auto& b : six) b = static_cast<unsigned char>(b + g_pmove_calls);
    write(0x01BA0EA0 + 0x86860, six, 6);                         // an animation slot, as the engine writes
    if (g_pmove_calls == g_sc.client_write_at) { unsigned char x = 0x5A; write(kTemplateClient + 7, &x, 1); }
}
inline void trace(unsigned char* out44, const float* start, const float* end, const float*, int pass, int mask) {
    std::memset(out44, 0, 44);
    const float f = 0.5f, n[3] = {0, 0, 1};
    std::memcpy(out44, &f, 4); std::memcpy(out44 + 4, n, 12);
    const std::uint32_t sf = static_cast<std::uint32_t>(static_cast<std::int32_t>(start[2])); std::memcpy(out44 + 0x10, &sf, 4);
    std::memcpy(out44 + 0x14, &mask, 4);
    const std::int32_t ht = 1; std::memcpy(out44 + 0x1C, &ht, 4);
    const std::uint16_t hid = static_cast<std::uint16_t>(pass); std::memcpy(out44 + 0x20, &hid, 2);
    out44[0x2A] = 1;
    (void)end;
}

// The template: client 0 at the real level.clients address, connected from g_sc.ready_frame.
inline void template_state(bool ready) {
    put32(kTemplateClient + 0x3338, ready ? 2 : 0);
}
// The template on the ground (the world, 2046) or in the air (ENTITYNUM_NONE, 2047).
inline void template_ground(bool on) {
    put32(kTemplateClient + navmeasure::ps::ground, on ? 2046 : 2047);
}
inline void setup_template() {
    piece(kTemplateEnt, 18 * 0x274);
    piece(kTemplateClient, 0x3800);
    put32(kTemplateEnt + 0x158, kTemplateClient);
    const float e[2] = {1.5f, -2.5f}; write(kTemplateEnt + 0x58, e, 8);
    put32(kTemplateClient + navmeasure::ps::pm_type, 0);
    put32(kTemplateClient + navmeasure::ps::ground, 2046);
    put32(kTemplateClient + navmeasure::ps::gravity, 800);
    put32(kTemplateClient + navmeasure::ps::speed, 190);
    put32(kTemplateClient + navmeasure::ps::perks0, 0x10); put32(kTemplateClient + navmeasure::ps::perks1, 0x401);
    put32(kTemplateClient + 0x333C, 1000);                  // the command's time
    put32(kTemplateClient + 0x3368, 950);                   // the previous command's
    template_state(false);
}
}  // namespace fake
