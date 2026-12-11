// navmeasure core: everything that does not touch the engine. The layouts are
// navmeasure_codec.py's (NMQ1 requests, NMR1 results, format v1); every byte is
// written and read through put/get helpers, never through a packed struct.
// navmeasure_host.exe runs this same header against a fake engine, so the codec
// can decode what the C++ writes before any game runs.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace navmeasure {

// ------------------------------------------------------------------ constants
inline constexpr std::uint16_t kVersion = 1;
inline constexpr std::uint16_t kTrace = 1, kMove = 2, kDump = 3, kCode = 4, kChain = 5;
// CHAIN (navmeasure_chain.hpp): no rows. params[1] is the level time the hooks go in at
// (the first frame at or after it; a request read after it is refused), params[2] is the level time they come out
// at; params[3] carries the switches above the entity number in its low byte (a client, below 18). One request is one row.
inline constexpr std::uint32_t kChainCapture = 1u << 31;   // capture the entity, .data and weapon blocks at the frame the hooks go in
inline constexpr std::uint32_t kChainZones = 1u << 25;     // with capture: every zone's block 3 once per process
inline constexpr std::uint32_t kChainNoHooks = 1u << 30;   // unhooked control arm: same job, every BODY taken, no hook installed
inline constexpr std::uint32_t kChainWindowCap = 5000;     // ms of level time one row may record (a row is short)
inline constexpr std::size_t kChainR = 132;                // the one result row
// A BODY: at every frame callback from the hooks' frame to the end frame (outside ClientThink, in both arms): level
// time, 1 when read, the entity's client pointer, then that client's first kChainBodyHead bytes (the playerState head).
inline constexpr std::uint32_t kChainBodyHead = 0x500, kChainBody = 12 + kChainBodyHead;
// CODE: rows of {va, size}; each range of the live image is compared with the disk file's bytes.
inline constexpr std::uint32_t kCodeRowCap = 64, kCodeLenCap = 16u * 1024u * 1024u, kCodeOutCap = 32u * 1024u * 1024u;
// MOVE switches in params[3] above its low byte (the template client). A request with all of
// them 0 is answered with defaults. Unknown bits refuse the request.
inline constexpr std::uint32_t kFlagCapture = 1u << 31;     // write the template (and its BG region) to <stem>.tpl
inline constexpr std::uint32_t kFlagPinned = 1u << 30;      // take the template from <x>.tpl, x after "-pin-" in the stem
inline constexpr std::uint32_t kFlagPmoveBlock = 1u << 29;  // append the 0x138-byte pmove_t after every step record
inline constexpr std::uint32_t kFlagChangedMap = 1u << 28;  // append each row's 0x700-byte map of changed copy bytes
inline constexpr std::uint32_t kFlagDataDump = 1u << 27;    // with capture: dump .data and the weapon blocks that frame
inline constexpr std::uint32_t kFlagPinBgs = 1u << 26;      // with pinned: the template's BG region is live for each call
inline constexpr std::uint32_t kFlagZoneDump = 1u << 25;    // with capture: once per process, every zone's block 3, the heap pools and the mantle trees
inline constexpr std::uint32_t kFlagWaitMap = 1u << 24;     // a request for a map not loaded waits for it (one job across several maps)
inline constexpr std::uint32_t kFlagMask = 0xFF000000u, kClientMask = 0xFFu;
// TRACE switches in params[3]; a TRACE's params[1] and [2] are 0 unless kTraceEnts is set.
inline constexpr std::uint32_t kTraceEnts = 1u << 31;    // at the start of every frame the rows run in: S1-S3 to <stem>.ents.bin
inline constexpr std::uint32_t kTraceZones = 1u << 25;   // with ents: <stem>.zones.bin at the start (each zone once per process)
// The ENTS snapshot layout (DB3): S1 the sector block
// (world bounds, free head, 1,024 sectors of 24 B; 0x544b70 reads 0x1C918CC + 0x18 i), S2 the 2,049 entity links of
// 24 B (0x544b70 reads 0x20FC1EC + 0x18 k), S3 g_entities at [0x2108208], 2,048 records of 0x274 (0x57ce10).
inline constexpr std::uint32_t kEntsSectors = 0x1C918B0, kEntsSectorsSize = 24604;
inline constexpr std::uint32_t kEntsLinks = 0x20FC1EC, kEntsLinksSize = 49176;
inline constexpr std::uint32_t kEntsGentPtr = 0x2108208, kEntsGentFixed = 0x1A66E28, kEntsGentSize = 2048u * 0x274u;
// S5, the client bodies (version 2): for each of the first 18 entities, the client pointer at
// entity +0x158 as the S3 copy holds it (ClientThink 0x4f90b0 takes it as param_1[0x56]; freezecontrols 0x4fdc90 and
// isreloading read [ent+0x158]), then that client's first 0x500 bytes: the playerState is at client +0 (pmove's pm->ps),
// so the head holds pm_type +4, pm_flags +0xC (stance bits 1/2 as getstance 0x51b8e0 reads them; 0x800 frozen, copied
// from client +0x35cc bit 4 by ClientEndFrame 0x4f9b80), origin +0x1C, velocity +0x28, ground +0x6C, the stance word
// +0xF8, the view +0x158, the view height +0x164 (60/40/11 by stance, 0x41f4d0) and the perk word +0x4F0.
inline constexpr std::uint32_t kEntsClients = 18, kEntsClientPtr = 0x158, kEntsPsHead = 0x500;
inline constexpr std::uint32_t kEntsClientsSize = kEntsClients * (4u + kEntsPsHead);
inline constexpr std::uint32_t kEntsRecordCap = 16, kEntsHead = 52, kEntsRecordHead = 36, kEntsVersion = 2;
inline constexpr std::size_t kChangedMap = 0x3800 / 8;
inline constexpr std::uint32_t kRowCap = 1048576, kPayloadCap = 256u * 1024u * 1024u;
inline constexpr std::uint32_t kCmdCap = 2000, kCmdTotalCap = 4000000;
inline constexpr std::uint32_t kOverrideCap = 16, kOverrideLenCap = 64, kRawWindowCap = 0x3800;   // full playerState copy
inline constexpr std::size_t kHeaderQ = 96, kHeaderR = 320;
inline constexpr std::size_t kTraceQ = 64, kTraceR = 100, kMoveQ = 64, kCmdQ = 20, kMoveRH = 12, kMoveStep = 104;
inline constexpr std::size_t kDumpR = 72;
inline constexpr std::size_t kCodeQ = 8, kCodeRH = 20;   // a CODE request row {va, size}; a result row's head
inline constexpr std::uint32_t kEntityNone = 0x7FF;

enum Status : std::uint16_t { kComplete = 0, kRefused = 1, kCancelled = 2 };
enum Reason : std::uint16_t {
    kNone = 0, kBadHeader = 1, kOverCap = 2, kPayloadSha = 3, kBadRow = 4, kMapMismatch = 5,
    kGuardMismatch = 6, kMapChange = 7, kNoTemplate = 8, kException = 9, kIo = 10, kHandlerRestore = 11
};

// ------------------------------------------------------------------ bytes
inline std::uint16_t get16(const unsigned char* p) { return std::uint16_t(p[0] | (p[1] << 8)); }
inline std::uint32_t get32(const unsigned char* p) {
    return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) | (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
}
inline std::int32_t geti32(const unsigned char* p) { return static_cast<std::int32_t>(get32(p)); }
inline float getf(const unsigned char* p) { float f; std::uint32_t u = get32(p); std::memcpy(&f, &u, 4); return f; }
inline void put16(std::vector<unsigned char>& b, std::uint16_t v) { b.push_back(v & 0xFF); b.push_back(v >> 8); }
inline void put32(std::vector<unsigned char>& b, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) b.push_back((v >> (8 * i)) & 0xFF);
}
inline void puti32(std::vector<unsigned char>& b, std::int32_t v) { put32(b, static_cast<std::uint32_t>(v)); }
inline void putf(std::vector<unsigned char>& b, float f) { std::uint32_t u; std::memcpy(&u, &f, 4); put32(b, u); }
inline void putbytes(std::vector<unsigned char>& b, const void* p, std::size_t n) {
    const auto* c = static_cast<const unsigned char*>(p); b.insert(b.end(), c, c + n);
}
inline void putpad(std::vector<unsigned char>& b, std::size_t n) { b.insert(b.end(), n, 0); }

// ------------------------------------------------------------------ SHA-256
class Sha256 {
public:
    Sha256() { reset(); }
    void reset() {
        h_ = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
        n_ = 0; len_ = 0;
    }
    void update(const void* data, std::size_t size) {
        const auto* p = static_cast<const unsigned char*>(data);
        len_ += size;
        while (size) {
            const std::size_t take = std::min<std::size_t>(64 - n_, size);
            std::memcpy(buf_ + n_, p, take); n_ += take; p += take; size -= take;
            if (n_ == 64) { block(buf_); n_ = 0; }
        }
    }
    std::array<unsigned char, 32> digest() {
        const std::uint64_t bits = len_ * 8;
        const unsigned char one = 0x80, zero = 0;
        update(&one, 1);
        while (n_ != 56) update(&zero, 1);
        unsigned char l[8];
        for (int i = 0; i < 8; ++i) l[i] = static_cast<unsigned char>(bits >> (56 - 8 * i));
        update(l, 8);
        std::array<unsigned char, 32> out{};
        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 4; ++j) out[i * 4 + j] = static_cast<unsigned char>(h_[i] >> (24 - 8 * j));
        reset();
        return out;
    }
    static std::array<unsigned char, 32> of(const void* data, std::size_t size) {
        Sha256 s; s.update(data, size); return s.digest();
    }
private:
    static std::uint32_t rotr(std::uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }
    void block(const unsigned char* p) {
        static constexpr std::uint32_t k[64] = {
            0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
            0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
            0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
            0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
            0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
            0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
            0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
            0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i)
            w[i] = (std::uint32_t(p[i * 4]) << 24) | (std::uint32_t(p[i * 4 + 1]) << 16) |
                   (std::uint32_t(p[i * 4 + 2]) << 8) | std::uint32_t(p[i * 4 + 3]);
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        std::uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3], e = h_[4], f = h_[5], g = h_[6], h = h_[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t t1 = h + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const std::uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d; h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
    }
    std::array<std::uint32_t, 8> h_{};
    unsigned char buf_[64]{};
    std::size_t n_ = 0;
    std::uint64_t len_ = 0;
};
using Digest = std::array<unsigned char, 32>;

// ------------------------------------------------------------------ request
struct TraceRow {
    std::uint32_t row_id = 0, mask = 0; std::int32_t pass = 0;
    float start[3]{}, end[3]{}, mins[3]{}, maxs[3]{};
};
struct Command { std::uint16_t msec = 0; std::int8_t forward = 0, right = 0; std::uint32_t buttons = 0; float view[3]{}; };
struct Override { std::uint16_t offset = 0; std::vector<unsigned char> bytes; };
struct MoveRow {
    std::uint32_t row_id = 0;
    float origin[3]{}, velocity[3]{}, view[3]{};
    std::uint32_t pm_flags = 0, stance_bits = 0; std::int32_t ground = 0;
    std::uint32_t perks_set = 0, perks_clear = 0;   // applied to ps+0x4f0 as (word & ~clear) | set
    std::vector<Override> overrides;
    std::vector<Command> commands;
};
struct CodeRange { std::uint32_t va = 0, size = 0; };
struct Header {
    std::uint16_t kind = 0; std::uint32_t rows = 0, payload_bytes = 0, params[4]{};
    std::string map; Digest payload_sha{};
};
struct Request {
    Header h; Digest request_sha{};
    std::vector<TraceRow> trace; std::vector<MoveRow> move; std::vector<CodeRange> code;
};
// The MOVE switches a request may carry: unknown bits, capture with pinned, a data or zone dump without capture, and a BG pin
// without pinned all refuse it.
inline bool move_flags_ok(std::uint32_t p3) {
    const std::uint32_t f = p3 & kFlagMask;
    if (p3 & ~(kFlagMask | kClientMask)) return false;
    if ((f & kFlagCapture) && (f & kFlagPinned)) return false;
    if ((f & kFlagDataDump) && !(f & kFlagCapture)) return false;
    if ((f & kFlagZoneDump) && !(f & kFlagCapture)) return false;
    if ((f & kFlagPinBgs) && !(f & kFlagPinned)) return false;
    return true;
}

// A TRACE request's switches: p2 zero, no unknown bit in p3, and the zones file only with the snapshot. p1, only with the
// snapshot: the level time in ms the request waits for before its first row, so a test script can place and hold
// its bodies first (0: none; below 2^31).
inline bool trace_flags_ok(const std::uint32_t* params) {
    if (params[2] || params[1] >= 0x80000000u) return false;
    if (params[1] && !(params[3] & kTraceEnts)) return false;
    if (params[3] & ~(kTraceEnts | kTraceZones)) return false;
    if ((params[3] & kTraceZones) && !(params[3] & kTraceEnts)) return false;
    return true;
}

inline bool chain_params_ok(const std::uint32_t* p) {
    if (p[1] == 0 || p[1] >= 0x80000000u || p[2] <= p[1] || p[2] - p[1] > kChainWindowCap) return false;
    if (p[3] & ~(kChainCapture | kChainZones | kChainNoHooks | kClientMask)) return false;
    if ((p[3] & kClientMask) >= 18) return false;
    if ((p[3] & kChainZones) && !(p[3] & kChainCapture)) return false;
    return true;
}

inline bool finite3(const float* v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }

// The header alone, before anything is allocated. why names the failure.
inline bool parse_header(const unsigned char* p, std::size_t n, Header& h, Reason& why) {
    why = kBadHeader;
    if (n < kHeaderQ || std::memcmp(p, "NMQ1", 4) != 0 || get16(p + 4) != kVersion) return false;
    h.kind = get16(p + 6);
    if (h.kind != kTrace && h.kind != kMove && h.kind != kDump && h.kind != kCode && h.kind != kChain) return false;
    h.rows = get32(p + 8); h.payload_bytes = get32(p + 12);
    for (int i = 0; i < 4; ++i) h.params[i] = get32(p + 16 + 4 * i);
    const char* m = reinterpret_cast<const char*>(p + 32);
    std::size_t len = 0;
    while (len < 32 && m[len]) ++len;
    if (len == 0 || len > 31) return false;
    for (std::size_t i = len; i < 32; ++i) if (m[i]) return false;
    for (std::size_t i = 0; i < len; ++i) {
        const char c = m[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) return false;
    }
    h.map.assign(m, len);
    std::memcpy(h.payload_sha.data(), p + 64, 32);
    why = kOverCap;
    if (h.rows > kRowCap || h.payload_bytes > kPayloadCap) return false;
    why = kNone;
    return true;
}

inline bool check_trace(const TraceRow& r) {
    if (!r.mask || r.pass < 0 || r.pass > 0x7FF) return false;
    if (!finite3(r.start) || !finite3(r.end) || !finite3(r.mins) || !finite3(r.maxs)) return false;
    for (int i = 0; i < 3; ++i) {
        if (!(r.mins[i] <= r.maxs[i]) || std::fabs(r.mins[i]) > 256 || std::fabs(r.maxs[i]) > 256) return false;
        if (std::fabs(r.start[i]) > 1000000 || std::fabs(r.end[i]) > 1000000) return false;
        if (std::fabs(r.end[i] - r.start[i]) > 4096) return false;
    }
    return true;
}

inline bool parse_request(const std::vector<unsigned char>& data, Request& q, Reason& why) {
    if (!parse_header(data.data(), data.size(), q.h, why)) return false;
    why = kBadHeader;
    if (data.size() != kHeaderQ + q.h.payload_bytes) return false;
    const unsigned char* p = data.data() + kHeaderQ;
    const std::size_t n = q.h.payload_bytes;
    why = kPayloadSha;
    if (Sha256::of(p, n) != q.h.payload_sha) return false;
    q.request_sha = Sha256::of(data.data(), data.size());
    why = kBadRow;
    if (q.h.kind == kDump) return q.h.rows == 0 && n == 0 ? (why = kNone, true) : false;
    if (q.h.kind == kChain) return q.h.rows == 0 && n == 0 && chain_params_ok(q.h.params) ? (why = kNone, true) : false;
    if (q.h.rows < 1) return false;
    if (q.h.kind == kCode) {
        if (q.h.rows > kCodeRowCap || n != std::size_t(q.h.rows) * kCodeQ) return false;
        for (std::uint32_t i = 0; i < q.h.rows; ++i) {
            CodeRange r{get32(p + std::size_t(i) * kCodeQ), get32(p + std::size_t(i) * kCodeQ + 4)};
            if (r.size < 1 || r.size > kCodeLenCap || std::uint64_t(r.va) + r.size > 0x100000000ull) return false;
            q.code.push_back(r);
        }
        why = kNone; return true;
    }
    if (q.h.kind == kMove && !move_flags_ok(q.h.params[3])) return false;
    if (q.h.kind == kTrace) {
        if (!trace_flags_ok(q.h.params)) return false;
        if (n != std::size_t(q.h.rows) * kTraceQ) return false;
        q.trace.resize(q.h.rows);
        for (std::uint32_t i = 0; i < q.h.rows; ++i) {
            const unsigned char* r = p + std::size_t(i) * kTraceQ;
            TraceRow& t = q.trace[i];
            t.row_id = get32(r); t.mask = get32(r + 4); t.pass = geti32(r + 8);
            if (get32(r + 12) != 0) return false;
            for (int k = 0; k < 3; ++k) {
                t.start[k] = getf(r + 16 + 4 * k); t.end[k] = getf(r + 28 + 4 * k);
                t.mins[k] = getf(r + 40 + 4 * k); t.maxs[k] = getf(r + 52 + 4 * k);
            }
            if (!check_trace(t)) return false;
        }
        why = kNone; return true;
    }
    if (q.h.params[2] > kRawWindowCap) return false;
    std::size_t at = 0; std::uint64_t total = 0;
    q.move.reserve(q.h.rows);
    for (std::uint32_t i = 0; i < q.h.rows; ++i) {
        if (n - at < kMoveQ) return false;
        const unsigned char* r = p + at; at += kMoveQ;
        MoveRow m;
        m.row_id = get32(r);
        const std::uint16_t ncmd = get16(r + 4), nover = get16(r + 6);
        total += ncmd;
        if (ncmd < 1 || ncmd > kCmdCap || nover > kOverrideCap || total > kCmdTotalCap) return false;
        for (int k = 0; k < 3; ++k) {
            m.origin[k] = getf(r + 8 + 4 * k); m.velocity[k] = getf(r + 20 + 4 * k); m.view[k] = getf(r + 32 + 4 * k);
        }
        m.pm_flags = get32(r + 44); m.stance_bits = get32(r + 48); m.ground = geti32(r + 52);
        m.perks_set = get32(r + 56); m.perks_clear = get32(r + 60);
        if (!finite3(m.origin) || !finite3(m.velocity) || !finite3(m.view) || (m.stance_bits & ~0xCu)) return false;
        for (std::uint16_t o = 0; o < nover; ++o) {
            if (n - at < 4) return false;
            Override ov; ov.offset = get16(p + at); const std::uint16_t len = get16(p + at + 2); at += 4;
            const std::size_t padded = len + ((4 - len % 4) % 4);
            if (len < 1 || len > kOverrideLenCap || n - at < padded) return false;
            ov.bytes.assign(p + at, p + at + len);
            for (std::size_t k = len; k < padded; ++k) if (p[at + k]) return false;
            at += padded;
            m.overrides.push_back(std::move(ov));
        }
        if (n - at < std::size_t(ncmd) * kCmdQ) return false;
        m.commands.resize(ncmd);
        for (std::uint16_t c = 0; c < ncmd; ++c) {
            const unsigned char* s = p + at; at += kCmdQ;
            Command& cm = m.commands[c];
            cm.msec = get16(s); cm.forward = static_cast<std::int8_t>(s[2]); cm.right = static_cast<std::int8_t>(s[3]);
            cm.buttons = get32(s + 4);
            for (int k = 0; k < 3; ++k) cm.view[k] = getf(s + 8 + 4 * k);
            if (cm.msec < 1 || cm.msec > 200 || !finite3(cm.view)) return false;
        }
        q.move.push_back(std::move(m));
    }
    if (at != n) return false;
    why = kNone;
    return true;
}

// ------------------------------------------------------------------ result
struct ResultHeader {
    std::uint16_t kind = 0, status = kRefused, reason = kNone;
    std::uint32_t rows_in = 0, rows_out = 0, frames = 0, wall_ms = 0, server_ms = 0, max_frame_us = 0, budget_us = 0;
    std::string map;
    Digest request_sha{}, dll_sha{}, engine_sha{}, digest_index{}, digest_raw{};
    std::int32_t level_time_start = 0, level_time_end = 0;
    std::uint32_t pid = 0, port = 0;
    std::int32_t template_client = -1; std::uint32_t template_weapon = 0;
    std::int32_t template_gravity = 0, template_speed = 0;
    std::uint32_t handler_swaps = 0, handler_restores = 0;
    std::uint32_t template_perks0 = 0, template_perks1 = 0;   // ps+0x4ec, ps+0x4f0 as copied
};

// The 320-byte header alone, for a payload written separately (no second copy of a
// large result in a 32-bit server).
inline std::vector<unsigned char> encode_result_header(const ResultHeader& r, const std::vector<unsigned char>& payload) {
    std::vector<unsigned char> b;
    b.reserve(kHeaderR);
    putbytes(b, "NMR1", 4); put16(b, kVersion); put16(b, r.kind); put16(b, r.status); put16(b, r.reason);
    put32(b, r.rows_in); put32(b, r.rows_out); put32(b, static_cast<std::uint32_t>(payload.size()));
    put32(b, r.frames); put32(b, r.wall_ms); put32(b, r.server_ms); put32(b, r.max_frame_us); put32(b, r.budget_us);
    char map[32] = {};
    std::memcpy(map, r.map.data(), std::min<std::size_t>(r.map.size(), 31));
    putbytes(b, map, 32);
    putbytes(b, r.request_sha.data(), 32);
    const Digest psha = Sha256::of(payload.data(), payload.size());
    putbytes(b, psha.data(), 32);
    putbytes(b, r.dll_sha.data(), 32); putbytes(b, r.engine_sha.data(), 32);
    putbytes(b, r.digest_index.data(), 32); putbytes(b, r.digest_raw.data(), 32);
    puti32(b, r.level_time_start); puti32(b, r.level_time_end); put32(b, r.pid); put32(b, r.port);
    puti32(b, r.template_client); put32(b, r.template_weapon); puti32(b, r.template_gravity); puti32(b, r.template_speed);
    put32(b, r.handler_swaps); put32(b, r.handler_restores);
    put32(b, r.template_perks0); put32(b, r.template_perks1);
    putpad(b, 4);
    return b;
}
inline std::vector<unsigned char> encode_result(const ResultHeader& r, const std::vector<unsigned char>& payload) {
    std::vector<unsigned char> b = encode_result_header(r, payload);
    putbytes(b, payload.data(), payload.size());
    return b;
}

// ------------------------------------------------------------------ TRACE
// Bounds24 is midpoint then half size (B's iw5_trace_adapter.hpp bounds()).
inline void bounds24(const TraceRow& r, float out[6]) {
    for (int i = 0; i < 3; ++i) {
        out[i] = (r.mins[i] + r.maxs[i]) * 0.5f;
        out[3 + i] = (r.maxs[i] - r.mins[i]) * 0.5f;
    }
}
// One result row from the raw 44 bytes, exactly as the codec's decode_raw44 reads them.
inline void put_trace_row(std::vector<unsigned char>& b, const TraceRow& q, std::uint32_t status, const unsigned char raw[44]) {
    put32(b, q.row_id); put32(b, status); putbytes(b, raw, 44);
    putbytes(b, raw, 4);                                            // fraction, as decoded
    const float f = getf(raw);
    for (int i = 0; i < 3; ++i) {
        const float d = q.end[i] - q.start[i];
        const float s = d * f;
        putf(b, status == 0 ? q.start[i] + s : 0.0f);
    }
    for (int i = 0; i < 3; ++i) putbytes(b, raw + 4 + 4 * i, 4);   // normal
    putbytes(b, raw + 0x10, 4); putbytes(b, raw + 0x14, 4);         // surface flags, contents
    putbytes(b, raw + 0x1C, 4); putbytes(b, raw + 0x20, 2);         // hit type, hit id
    b.push_back(raw[0x28]); b.push_back(raw[0x29]); b.push_back(raw[0x2A]);
    putpad(b, 3);
}
// status 0 needs a decodable raw: finite fraction in 0..1, bytes 0/1, finite normal.
inline bool raw_ok(const unsigned char raw[44]) {
    const float f = getf(raw);
    if (!std::isfinite(f) || f < 0 || f > 1) return false;
    for (int i = 0; i < 3; ++i) if (!std::isfinite(getf(raw + 4 + 4 * i))) return false;
    return raw[0x28] <= 1 && raw[0x29] <= 1 && raw[0x2A] <= 1;
}

// ------------------------------------------------------------------ MOVE
// playerState offsets, pinned in iw5mp.exe (navmeasure_codec.py's MOVE_STEP notes).
namespace ps {
inline constexpr std::uint32_t command_time = 0x0, pm_type = 0x4, pm_time = 0x8, pm_flags = 0xC, origin = 0x1C,
    velocity = 0x28, gravity = 0x58, speed = 0x5C, delta_angles = 0x60, ground = 0x6C, ladder_normal = 0x70,
    stance = 0xF8, event_seq = 0xFC, events = 0x100, event_parms = 0x110, view = 0x158, mantle = 0x238,
    hand_word = 0x23C /* u32, unconfirmed weapon index */, flag_time_a = 0x57C, flag_time_b = 0x580,
    perks0 = 0x4EC /* taken as the first perk word */, perks1 = 0x4F0 /* the second: bit 0 fast mantle */;
}
inline constexpr std::size_t kPsCopy = 0x3800;     // the client from +0: covers every field ClientThink touches (to +0x371c)
inline constexpr std::size_t kCmdSize = 44;        // rep movsd ecx=0xb at 0x4f9358
inline constexpr std::size_t kPmoveSize = 0x138;   // memset size at 0x4f933c
namespace cmd {
inline constexpr std::uint32_t server_time = 0x0, buttons = 0x4, angles = 0x8, forward = 0x1C, right = 0x1D;
}
// cmd angle from a wanted view: the engine adds the float delta back (0x420670).
inline std::int32_t angle_to_cmd(float view, float delta) {
    const double units = static_cast<double>(view - delta) * 65536.0 / 360.0;
    return static_cast<std::int32_t>(std::lround(units)) & 0xFFFF;
}
inline void put_step(std::vector<unsigned char>& b, const unsigned char* s, std::uint32_t seq_before,
                     std::uint16_t num_touch, std::uint32_t raw_off, std::uint32_t raw_len) {
    puti32(b, geti32(s + ps::command_time));
    for (int i = 0; i < 3; ++i) putbytes(b, s + ps::origin + 4 * i, 4);
    for (int i = 0; i < 3; ++i) putbytes(b, s + ps::velocity + 4 * i, 4);
    for (int i = 0; i < 3; ++i) putbytes(b, s + ps::view + 4 * i, 4);
    put32(b, get32(s + ps::pm_flags)); puti32(b, geti32(s + ps::pm_type)); puti32(b, geti32(s + ps::pm_time));
    put32(b, get32(s + ps::stance)); put32(b, get32(s + ps::mantle)); puti32(b, geti32(s + ps::ground));
    for (int i = 0; i < 3; ++i) putbytes(b, s + ps::ladder_normal + 4 * i, 4);
    const std::uint32_t seq_after = get32(s + ps::event_seq);
    const std::uint32_t n = seq_after - seq_before;
    put16(b, static_cast<std::uint16_t>(n > 0xFFFF ? 0xFFFF : n)); put16(b, num_touch);
    std::uint32_t ev[4] = {}, pa[4] = {};
    const std::uint32_t shown = n < 4 ? n : 4;
    for (std::uint32_t k = 0; k < shown; ++k) {
        const std::uint32_t slot = (seq_after - shown + k) & 3;
        ev[k] = get32(s + ps::events + 4 * slot); pa[k] = get32(s + ps::event_parms + 4 * slot);
    }
    for (int k = 0; k < 4; ++k) put16(b, static_cast<std::uint16_t>(ev[k] > 0xFFFF ? 0xFFFF : ev[k]));
    for (int k = 0; k < 4; ++k) put32(b, pa[k]);
    putbytes(b, s + raw_off, raw_len);
}
static_assert(kChangedMap * 8 == kPsCopy, "the changed map holds one bit per copy byte");

// ------------------------------------------------------------------ the template file (NMT1)
// What a MOVE row starts from, written by a capture request and read by a pinned one: the client copy, the command and
// the previous command, the entity's +0x58 pair, the row clock's t0, and the BG region around it. The header is 96
// bytes; the blobs follow in that order; the last 32 bytes are the SHA-256 of everything before them.
inline constexpr std::uint16_t kTemplateVersion = 1;
inline constexpr std::size_t kTemplateHead = 96, kTemplateBgsCap = 0x100000, kTemplateFileCap = 4u * 1024u * 1024u;
struct TemplateFile {
    std::int32_t client = -1, t0 = 0, level_time = 0;
    std::uint32_t client_ptr = 0, ent_ptr = 0, bgs_va = 0, pid = 0, port = 0;
    Digest request_sha{};
    std::vector<unsigned char> ps, cmd, oldcmd, ent58, bgs;
};
inline std::vector<unsigned char> encode_template(const TemplateFile& t) {
    std::vector<unsigned char> b;
    putbytes(b, "NMT1", 4); put16(b, kTemplateVersion); put16(b, 0);
    puti32(b, t.client); put32(b, t.client_ptr); put32(b, t.ent_ptr); puti32(b, t.t0);
    put32(b, std::uint32_t(t.ps.size())); put32(b, std::uint32_t(t.cmd.size())); put32(b, std::uint32_t(t.oldcmd.size()));
    put32(b, std::uint32_t(t.ent58.size())); put32(b, t.bgs_va); put32(b, std::uint32_t(t.bgs.size()));
    put32(b, t.pid); put32(b, t.port); puti32(b, t.level_time); putpad(b, 4);
    putbytes(b, t.request_sha.data(), 32);
    for (const auto* v : {&t.ps, &t.cmd, &t.oldcmd, &t.ent58, &t.bgs}) putbytes(b, v->data(), v->size());
    const Digest d = Sha256::of(b.data(), b.size());
    putbytes(b, d.data(), 32);
    return b;
}
inline bool decode_template(const std::vector<unsigned char>& b, TemplateFile& t, const char*& why) {
    why = "short";
    if (b.size() < kTemplateHead + 32) return false;
    why = "magic";
    if (std::memcmp(b.data(), "NMT1", 4) != 0 || get16(b.data() + 4) != kTemplateVersion) return false;
    const unsigned char* p = b.data();
    t.client = geti32(p + 8); t.client_ptr = get32(p + 12); t.ent_ptr = get32(p + 16); t.t0 = geti32(p + 20);
    const std::uint32_t nps = get32(p + 24), ncmd = get32(p + 28), nold = get32(p + 32), nent = get32(p + 36);
    t.bgs_va = get32(p + 40); const std::uint32_t nbgs = get32(p + 44);
    t.pid = get32(p + 48); t.port = get32(p + 52); t.level_time = geti32(p + 56);
    std::memcpy(t.request_sha.data(), p + 64, 32);
    why = "sizes";
    if (nps != kPsCopy || ncmd != kCmdSize || nold != kCmdSize || nent != 8 || nbgs > kTemplateBgsCap) return false;
    if (b.size() != kTemplateHead + std::size_t(nps) + ncmd + nold + nent + nbgs + 32) return false;
    why = "sha";
    if (Sha256::of(b.data(), b.size() - 32) != *reinterpret_cast<const Digest*>(b.data() + b.size() - 32)) return false;
    std::size_t at = kTemplateHead;
    std::pair<std::vector<unsigned char>*, std::uint32_t> parts[] = {{&t.ps, nps}, {&t.cmd, ncmd}, {&t.oldcmd, nold}, {&t.ent58, nent}, {&t.bgs, nbgs}};
    for (auto& [v, n] : parts) { v->assign(p + at, p + at + n); at += n; }
    why = "";
    return true;
}
// The changed map: bit i set when copy byte i differs between a row's start and its end.
inline void put_changed_map(std::vector<unsigned char>& b, const unsigned char* start, const unsigned char* end) {
    unsigned char m[kChangedMap] = {};
    for (std::size_t i = 0; i < kPsCopy; ++i)
        if (start[i] != end[i]) m[i >> 3] = static_cast<unsigned char>(m[i >> 3] | (1u << (i & 7)));
    putbytes(b, m, sizeof(m));
}

// ------------------------------------------------------------------ DUMP
// navmeasure_codec.py's DUMP_SPEC, in its order. where: 0 = the root, 1 = MapEnts A
// at [root+0x98], 2 = MapEnts B at [0x01C91880]. count width 0 = u16, 1 = u32.
struct Spec { const char* name; int where; int width; std::uint32_t count_at, ptr_at, stride; };
inline constexpr std::uint32_t kRoot = 0x01C91780, kRootSize = 256, kMapEntsB = 0x01C91880;
inline constexpr Spec kSpecs[] = {
    {"planes", 0, 1, 0x08, 0x0C, 20}, {"sides", 0, 1, 0x18, 0x1C, 8}, {"brushes", 0, 0, 0x38, 0x3C, 36},
    {"brush_bounds", 0, 0, 0x38, 0x40, 24}, {"brush_contents", 0, 0, 0x38, 0x44, 4},
    {"vertices", 0, 1, 0x64, 0x68, 12}, {"triangles", 0, 1, 0x6C, 0x70, 6},
    {"partitions", 0, 1, 0x80, 0x84, 12}, {"aabb", 0, 1, 0x88, 0x8C, 32}, {"cmodels", 0, 1, 0x90, 0x94, 72},
    {"brush_edges", 0, 1, 0x20, 0x24, 1}, {"borders", 0, 1, 0x78, 0x7C, 28}, {"nodes", 0, 1, 0x54, 0x58, 8},
    {"leafs", 0, 1, 0x5C, 0x60, 40}, {"leafbrush_nodes", 0, 1, 0x28, 0x2C, 20}, {"leafbrushes", 0, 1, 0x30, 0x34, 2},
    {"materials", 0, 1, 0x10, 0x14, 12}, {"entity_string", 1, 1, 0x08, 0x04, 1},
    {"trigger_models", 1, 1, 0x0C, 0x10, 8}, {"trigger_hulls", 1, 1, 0x14, 0x18, 32}, {"trigger_slabs", 1, 1, 0x1C, 0x20, 20},
    {"trigger2_models", 2, 1, 0x0C, 0x10, 8}, {"trigger2_hulls", 2, 1, 0x14, 0x18, 32}, {"trigger2_slabs", 2, 1, 0x1C, 0x20, 20},
    {"root_trigger_models", 0, 1, 0xA4, 0xA8, 8}, {"root_trigger_hulls", 0, 1, 0xAC, 0xB0, 32},
    {"root_trigger_slabs", 0, 1, 0xB4, 0xB8, 20},
    {"root", 0, -1, 0, 0, kRootSize},
    // where 3 = derived from arrays above, after them; always last. See read_arrays.
    {"leafbrushes_tail", 3, -2, 0, 0, 2},
};
inline constexpr std::uint64_t kTailCap = 1024 * 1024;
inline constexpr std::size_t kSpecCount = sizeof(kSpecs) / sizeof(kSpecs[0]);
inline constexpr std::size_t kDigestArrays = 10;
inline constexpr std::uint64_t kArrayCap = 64ull * 1024 * 1024;

struct Array { const Spec* spec = nullptr; std::uint32_t va = 0, count = 0; std::vector<unsigned char> bytes; };
using ReadFn = std::function<bool(std::uint32_t va, void* out, std::size_t n)>;

inline const Array* find(const std::vector<Array>& a, const char* name) {
    for (const auto& x : a) if (std::strcmp(x.spec->name, name) == 0) return &x;
    return nullptr;
}

// Reads every array of kSpecs through read. False on an unreadable or over-cap one.
inline bool read_arrays(const ReadFn& read, std::vector<Array>& out, std::string& why) {
    unsigned char root[kRootSize];
    if (!read(kRoot, root, sizeof(root))) { why = "root unreadable"; return false; }
    if (get32(root + 0x48) != kRoot + 8) { why = "root+0x48 is not root+8"; return false; }
    std::uint32_t base[3] = {kRoot, get32(root + 0x98), 0};
    if (!read(kMapEntsB, &base[2], 4)) { why = "0x01C91880 unreadable"; return false; }
    out.clear();
    for (const Spec& s : kSpecs) {
        Array a; a.spec = &s;
        if (s.where == 3) continue;                                   // derived: after the loop
        if (s.width < 0) { a.va = kRoot; a.count = 1; a.bytes.assign(root, root + kRootSize); out.push_back(std::move(a)); continue; }
        if (base[s.where] == 0) { out.push_back(std::move(a)); continue; }     // absent MapEnts: count 0
        unsigned char head[0x24] = {};
        const unsigned char* h = root;
        if (s.where != 0) {
            if (!read(base[s.where], head, sizeof(head))) { why = std::string("MapEnts unreadable for ") + s.name; return false; }
            h = head;
        }
        a.count = s.width == 0 ? get16(h + s.count_at) : get32(h + s.count_at);
        a.va = get32(h + s.ptr_at);
        const std::uint64_t n = std::uint64_t(a.count) * s.stride;
        if (n > kArrayCap) { why = std::string("over cap: ") + s.name; return false; }
        if (n && !a.va) { why = std::string("null pointer with a count: ") + s.name; return false; }
        a.bytes.resize(static_cast<std::size_t>(n));
        if (n && !read(a.va, a.bytes.data(), a.bytes.size())) { why = std::string("unreadable: ") + s.name; return false; }
        out.push_back(std::move(a));
    }
    // leafbrushes_tail: inline models' leaf brush lists lie PAST the world's numLeafBrushes
    // (for example, Highrise extends 73 entries past leafbrushes from node 29507). Its end
    // is the largest ptr + 2 x count over every leaf-brush node with a list: the s16 count at +2
    // (> 0: a list; 0x53e7a0) and the list pointer at +8 (0x53e80a). A pointer below leafbrushes or
    // more than kTailCap past its end is not a list of this map and is skipped.
    for (const Spec& s : kSpecs) {
        if (s.where != 3) continue;
        const Array* nodes = find(out, "leafbrush_nodes");
        const Array* lb = find(out, "leafbrushes");
        Array t; t.spec = &s;
        if (nodes && lb && lb->va) {
            t.va = lb->va + static_cast<std::uint32_t>(lb->bytes.size());
            std::uint64_t hi = t.va;
            for (std::size_t rec = 0; rec < nodes->count; ++rec) {
                const unsigned char* p = nodes->bytes.data() + rec * nodes->spec->stride;
                const int count = static_cast<std::int16_t>(get16(p + 2));
                const std::uint32_t ptr = get32(p + 8);
                if (count <= 0 || ptr < lb->va) continue;
                const std::uint64_t end = std::uint64_t(ptr) + 2ull * std::uint64_t(count);
                if (end > std::uint64_t(t.va) + kTailCap) continue;
                hi = std::max(hi, end);
            }
            t.count = static_cast<std::uint32_t>((hi - t.va) / 2);
            t.bytes.resize(static_cast<std::size_t>(t.count) * 2);
            if (t.count && !read(t.va, t.bytes.data(), t.bytes.size())) { why = "unreadable: leafbrushes_tail"; return false; }
        }
        out.push_back(std::move(t));
    }
    return true;
}

// navmeasure_codec.py's POINTER_FIELDS, for the digested arrays.
struct PointerField { const char* array; std::uint32_t offset; const char* target; };
inline constexpr PointerField kPointerFields[] = {
    {"sides", 0, "planes"}, {"brushes", 4, "sides"}, {"brushes", 8, "brush_edges"}, {"partitions", 8, "borders"},
};

inline void digests(const std::vector<Array>& arrays, Digest& index, Digest& raw) {
    Sha256 si, sr;
    for (std::size_t k = 0; k < kDigestArrays; ++k) {
        const Array& a = arrays[k];
        sr.update(a.bytes.data(), a.bytes.size());
        std::vector<unsigned char> b = a.bytes;
        for (const auto& f : kPointerFields) {
            if (std::strcmp(f.array, a.spec->name) != 0) continue;
            const Array* t = find(arrays, f.target);
            for (std::size_t rec = 0; rec < a.count; ++rec) {
                unsigned char* p = b.data() + rec * a.spec->stride + f.offset;
                const std::uint32_t v = get32(p);
                std::uint32_t i = 0xFFFFFFFF;
                if (t && v >= t->va && (v - t->va) % t->spec->stride == 0 && (v - t->va) / t->spec->stride < t->count)
                    i = (v - t->va) / t->spec->stride;
                p[0] = i & 0xFF; p[1] = (i >> 8) & 0xFF; p[2] = (i >> 16) & 0xFF; p[3] = i >> 24;
            }
        }
        si.update(b.data(), b.size());
    }
    index = si.digest(); raw = sr.digest();
}

inline void put_dump_row(std::vector<unsigned char>& b, const Array& a) {
    char name[24] = {};
    std::memcpy(name, a.spec->name, std::min<std::size_t>(std::strlen(a.spec->name), 23));
    putbytes(b, name, 24); put32(b, a.va); put32(b, a.count); put32(b, a.spec->stride);
    put32(b, static_cast<std::uint32_t>(a.bytes.size()));
    const Digest d = Sha256::of(a.bytes.data(), a.bytes.size());
    putbytes(b, d.data(), 32);
}

// ------------------------------------------------------------------ MOVE: the state around one Pmove call
// Pmove's first step writes per-client animation slots through the thread's TLS+4,
// which the engine sets to its level-wide BG state 0x1ba0ea0 only while a frame or a
// think runs (0x4f977b sets it before ClientThink; 0x50cf21 clears it at the frame's
// end). Around each call: snapshot that region and the live template client and entity,
// set the slot as 0x4f9750 does, call, then count and undo every byte the call changed in the
// region, put the slot back, and report any change to the live client or entity (the DLL latches off on one).
using WriteFn = std::function<bool(std::uint32_t va, const void* src, std::size_t n)>;
struct Region { std::uint32_t va = 0; std::size_t n = 0; std::vector<unsigned char> snap, now; };
inline std::size_t diff_count(const unsigned char* a, const unsigned char* b, std::size_t n, std::size_t* first) {
    std::size_t k = 0;
    for (std::size_t i = 0; i < n; ++i)
        if (a[i] != b[i]) { if (!k && first) *first = i; ++k; }
    return k;
}
struct Around {
    bool snap_ok = false, slot_set = false, called = false, restored = false, slot_restored = false;
    std::size_t bgs_changed = 0, bgs_first = 0, client_changed = 0, client_first = 0, ent_changed = 0, ent_first = 0;
};
template <class Call>
inline Around run_around(const ReadFn& read, const WriteFn& write, Region& bgs, Region& client, Region& ent,
                         std::uint32_t slot, std::uint32_t slot_value, Call&& call) {
    Around a;
    std::uint32_t prev = 0;
    for (Region* r : {&bgs, &client, &ent}) {
        r->snap.resize(r->n); r->now.resize(r->n);
        if (!read(r->va, r->snap.data(), r->n)) return a;
    }
    if (!read(slot, &prev, 4)) return a;
    a.snap_ok = true;
    a.slot_set = write(slot, &slot_value, 4);
    a.called = a.slot_set && call();
    // every path from here: count, undo, put the slot back, then check the live client and entity
    if (read(bgs.va, bgs.now.data(), bgs.n)) a.bgs_changed = diff_count(bgs.now.data(), bgs.snap.data(), bgs.n, &a.bgs_first);
    a.restored = write(bgs.va, bgs.snap.data(), bgs.n) && read(bgs.va, bgs.now.data(), bgs.n) &&
                 diff_count(bgs.now.data(), bgs.snap.data(), bgs.n, nullptr) == 0;
    std::uint32_t back = ~prev;
    a.slot_restored = write(slot, &prev, 4) && read(slot, &back, 4) && back == prev;
    if (read(client.va, client.now.data(), client.n)) a.client_changed = diff_count(client.now.data(), client.snap.data(), client.n, &a.client_first);
    else a.client_changed = client.n;
    if (read(ent.va, ent.now.data(), ent.n)) a.ent_changed = diff_count(ent.now.data(), ent.snap.data(), ent.n, &a.ent_first);
    else a.ent_changed = ent.n;
    return a;
}

// ------------------------------------------------------------------ guard windows, with Plutonium's live forms
// A window matches the disk bytes, or one live form Plutonium is known to write in a
// running server (navmeasure_guards.hpp's kLiveForms, each read live and recorded):
// outside the form's span every byte is the disk's; inside it the live pattern holds
// ("??" = any byte), and for a jump form the code at its target matches a pattern too.
// The first wildcard dword of that stub is handed back (the dvar pointer of the speed stub).
inline int hexv(char c) { return c <= '9' ? c - '0' : c - 'a' + 10; }
inline bool pattern_ok(const unsigned char* got, const char* pat, std::size_t n, std::uint32_t* first_wild) {
    bool captured = false;
    for (std::size_t i = 0; i < n; ++i) {
        if (pat[2 * i] == '?') {
            if (first_wild && !captured && i + 4 <= n && pat[2 * i + 7] == '?') { *first_wild = get32(got + i); captured = true; }
            continue;
        }
        if (got[i] != ((hexv(pat[2 * i]) << 4) | hexv(pat[2 * i + 1]))) return false;
    }
    return true;
}
struct LiveFormSpec { const char* window; std::uint32_t offset; const char* live; const char* stub; };
struct WindowVerdict { bool ok = false; const char* form = "mismatch"; std::size_t bad_at = 0; std::uint32_t target = 0, captured = 0; };
// got: the live window; disk: the disk window (hex); forms: those for this window.
inline WindowVerdict match_window(std::uint32_t va, const unsigned char* got, const char* disk_hex, std::size_t n,
                                  const LiveFormSpec* forms, std::size_t nforms, const ReadFn& read) {
    WindowVerdict v;
    std::size_t first_bad = n;
    for (std::size_t i = 0; i < n; ++i)
        if (got[i] != ((hexv(disk_hex[2 * i]) << 4) | hexv(disk_hex[2 * i + 1]))) { first_bad = i; break; }
    if (first_bad == n) { v.ok = true; v.form = "disk"; return v; }
    v.bad_at = first_bad;
    for (std::size_t f = 0; f < nforms; ++f) {
        const LiveFormSpec& s = forms[f];
        const std::size_t len = std::strlen(s.live) / 2;
        if (s.offset + len > n) continue;
        bool outside = true;
        for (std::size_t i = 0; i < n && outside; ++i)
            if ((i < s.offset || i >= s.offset + len) && got[i] != ((hexv(disk_hex[2 * i]) << 4) | hexv(disk_hex[2 * i + 1]))) outside = false;
        if (!outside || !pattern_ok(got + s.offset, s.live, len, nullptr)) continue;
        if (s.stub && *s.stub) {
            if (got[s.offset] != 0xE9) continue;
            const std::uint32_t target = va + s.offset + 5 + get32(got + s.offset + 1);
            const std::size_t slen = std::strlen(s.stub) / 2;
            std::vector<unsigned char> stub(slen);
            std::uint32_t wild = 0;
            if (!read(target, stub.data(), slen) || !pattern_ok(stub.data(), s.stub, slen, &wild)) continue;
            v.target = target; v.captured = wild;
        }
        v.ok = true; v.form = "plutonium"; return v;
    }
    return v;
}

}  // namespace navmeasure
