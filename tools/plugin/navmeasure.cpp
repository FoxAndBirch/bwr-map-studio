// navmeasure.dll -- a file-driven batch measurement plugin for LAB servers only.
//
// It answers request files (NMQ1, navmeasure_codec.py) with result files (NMR1):
//   TRACE  one engine trace a row, through the six-operand wrapper at 0x50CF40;
//   MOVE   the engine's own Pmove (0x424100) on a COPY of a live bot's playerState;
//   DUMP   the world clipMap arrays and MapEnts trigger data, each as its own file;
//   CODE   ranges of the live image against the disk file's bytes: every differing run.
// A MOVE request's params[3] carries switches above its template-client byte:
// capture the template to <stem>.tpl (with .data and the weapon blocks of that frame), take it from such a
// file instead of a live bot, append the pmove_t block after every step, append a row's changed-byte map,
// and put the file's BG region in place for each call. Every MOVE request also writes <stem>.<port>.env.txt:
// the x87 control word and MXCSR around the calls, the CRT's SSE2 flags and the engine's thread ids.
//
// RULES THIS FILE EXISTS TO KEEP
//   * Armed only by plugins/navmeasure.on.<net_port> beside the DLL, and only in a
//     process started as a dedicated server. Otherwise it reads no request, writes
//     only one console line, and schedules nothing.
//   * READY only when the image is at 0x400000, its loaded PE header is the pinned
//     one, the disk iw5mp.exe beside the root is DB3, and EVERY byte window
//     (iw5_trace_guards.hpp's ten and navmeasure_guards.hpp's) matches. Any
//     mismatch: NOT READY, nothing called.
//   * It writes NOTHING into engine memory that it does not undo around the same
//     call. Pmove runs on a copy; it only writes events into that copy's ring
//     (navmeasure_codec.py, MOVE_STEP notes). The thread's TLS slot and the BG
//     region (a pinned request's, when it asks) are put back after every call and
//     checked. The header's handler swap counters are always 0.
//   * Engine calls are made only from the game-thread frame callback, never in
//     parallel, under SEH. An exception latches the DLL off for the process.
//   * Work is bounded per frame by a time budget; results are written through
//     .tmp and a rename, so a collected file is whole or absent.

#include <plutonium_sdk.hpp>

#define NOMINMAX
#include <windows.h>
#include <intrin.h>
#include <xmmintrin.h>
#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <new>
#include <set>
#include <string>
#include <vector>

#include "iw5_trace_guards.hpp"
#include "navmeasure_core.hpp"
#include "navmeasure_guards.hpp"
#include "navmeasure_fault.hpp"
#ifdef NAVMEASURE_FAKE_ENGINE
#include <float.h>
#include <fstream>
#include <sstream>
#endif

namespace {
namespace nm = navmeasure;
namespace iw = botnav::iw5;

constexpr std::uint32_t kPmove = 0x00424100;
constexpr std::uint32_t kLevelTime = 0x01C6D980;
constexpr std::uint32_t kGEntities = 0x01A66E28, kGEntityStride = 0x274, kEntClient = 0x158;
constexpr std::uint32_t kClientConnected = 0x3338, kClientCmd = 0x333C, kClientLastCmd = 0x3368;
// The level-wide BG state and the thread slot that names it (navmeasure_core.hpp run_around).
constexpr std::uint32_t kBgs = 0x01BA0EA0, kBgsEnd = 0x01C2D440, kTlsIndex = 0x06C28E70;
constexpr int kMaxClients = 18;
constexpr std::uint32_t kDefaultBudgetUs = 20000, kMaxBudgetUs = 40000;
// The CRT's SSE2 flags (set at 0x73beb0 and 0x74eb2b); the engine's own thread ids, the
// server thread's stored by 0x55ff40 (its only caller the server loop 0x5772b0) and the main thread's by 0x55f580;
// the weapon tables (definitions [0x8dfd88 + w*4] and variants [0x8df9c0 + w*4], weapons
// 1..[0x8e0338] at 0x42fe40); and the image's .data (with its .bss) from the PE header, dumped whole at a capture.
constexpr std::uint32_t kCrtSse2Math = 0x06C2BDBC, kCrtSse2Ftol = 0x06C2BDC0;
constexpr std::uint32_t kServerThreadId = 0x01D6E318, kMainThreadId = 0x01D6E448;
constexpr std::uint32_t kWeaponDefs = 0x008DFD88, kWeaponVariants = 0x008DF9C0, kWeaponCount = 0x008E0338;
constexpr std::uint32_t kWeaponBlock = 0x1000, kWeaponCap = 2048;
#ifndef NAVMEASURE_FAKE_ENGINE
constexpr std::uint32_t kDataVa = 0x008A8000, kDataSize = 0x06384DFC;
#else
constexpr std::uint32_t kDataVa = kBgs, kDataSize = kBgsEnd - kBgs;   // the fake engine's one large piece
#endif
std::string g_engine_path;   // the disk iw5mp.exe the engine sha was taken from (CODE compares against it)

HMODULE g_module = nullptr;
plutonium::sdk::iinterface* g_iface = nullptr;
HANDLE g_out = INVALID_HANDLE_VALUE;
std::string g_dir, g_data;
int g_port = 0;
bool g_ready = false, g_latched_off = false;
// The speed site 0x4f93d7: 0 = the file's own code (190); otherwise the address the
// Plutonium stub reads its dvar pointer from (navmeasure_guards.hpp kLiveForms).
std::uint32_t g_speed_dvar_slot = 0;
std::int32_t speed_now();
// Where the frame got to, printed with an exception the frame did not handle.
const char* volatile g_stage = "idle";
DWORD g_thread = 0;
std::int32_t g_last_level = 0;
std::uint64_t g_frames = 0;
nm::Digest g_dll_sha{}, g_engine_sha{};
std::set<std::string> g_done;
// A MOVE request waits for its template bot: at level start the bot is not in yet.
std::map<std::string, std::int32_t> g_waiting;   // stem -> level time of the first try since a part last finished
std::map<std::string, std::string> g_map_waiting;   // stem -> the map loaded when it last said it waits (kFlagWaitMap)
std::set<std::string> g_time_waiting;               // snapshot TRACEs that said they wait for their level time (params[1])
// An airborne template is taken once it lands: a part waits up to kAirborneWaitMs from its first sighting of the template
// in the air, then is refused with that reason (long jobs where a template bot wanders and jumps can catch it mid-air).
std::map<std::string, std::int32_t> g_air_since;  // stem -> level time it first found the template in the air, in a row
// A level change (for example, a map restart after pushing server settings) ends the world a request was measuring.
// Such a request is dropped unwritten and runs again on the next level, at most kRequeueCap times; and no request
// starts before its level has run kStartAfterMs.
std::map<std::string, int> g_requeued;
constexpr int kRequeueCap = 3;
#ifdef BWMAPCAP_STANDALONE
constexpr std::int32_t kStartAfterMs = 3000;
#else
constexpr std::int32_t kStartAfterMs = 10000;
#endif
constexpr std::int32_t kTemplateWaitMs = 150000;
constexpr std::int32_t kAirborneWaitMs = 5000;
LARGE_INTEGER g_qpf{};

// ------------------------------------------------------------------ plumbing
long long now_us() {
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    return t.QuadPart * 1000000LL / g_qpf.QuadPart;
}
#ifdef BWMAPCAP_STANDALONE
void log_info(const std::string& m) { if (g_iface) g_iface->logging()->info("[bwmapcap] " + m); }
#else
void log_info(const std::string& m) { if (g_iface) g_iface->logging()->info("[navmeasure] " + m); }
#endif
void out_line(const std::string& s) {
    if (g_out == INVALID_HANDLE_VALUE) return;
    const std::string row = s + "\r\n";
    DWORD w = 0; WriteFile(g_out, row.data(), static_cast<DWORD>(row.size()), &w, nullptr);
}
void out_fmt(const char* fmt, ...) {
    char buf[800]; va_list ap; va_start(ap, fmt); std::vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap); out_line(buf);
}
std::string hex(const nm::Digest& d) {
    static const char* x = "0123456789abcdef"; std::string s;
    for (unsigned char c : d) { s.push_back(x[c >> 4]); s.push_back(x[c & 15]); }
    return s;
}
std::string dll_dir() {
    char path[MAX_PATH] = {};
    const DWORD n = GetModuleFileNameA(g_module, path, MAX_PATH);
    if (n == 0 || n >= MAX_PATH) return std::string();
    std::string s(path, n); const auto cut = s.find_last_of("\\/");
    return cut == std::string::npos ? std::string() : s.substr(0, cut + 1);
}
int net_port() {
    const char* cl = GetCommandLineA(); if (!cl) return 0;
    const char* p = std::strstr(cl, "net_port"); if (!p) return 0;
    p += 8; while (*p == ' ' || *p == '\t' || *p == '"') ++p;
    int v = 0; while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ++p; }
    return v;
}
// "-dedicated" or "+set dedicated N" with N not 0, as botnav_plugin.cpp reads it.
std::string dedicated_evidence() {
    const char* cl = GetCommandLineA(); if (!cl) return "";
    std::vector<std::string> words; std::string cur;
    for (const char* p = cl;; ++p) {
        const char c = *p;
        if (c == ' ' || c == '\t' || c == '\0') { if (!cur.empty()) words.push_back(cur); cur.clear(); if (!c) break; }
        else if (c != '"') cur.push_back(c);
    }
    for (std::size_t i = 0; i < words.size(); ++i) {
        if (words[i] == "-dedicated") return "-dedicated";
        if (words[i] == "+set" && i + 2 < words.size() && words[i + 1] == "dedicated") {
            const std::string& v = words[i + 2];
            if (!v.empty() && v.find_first_not_of("0123456789") == std::string::npos && v.find_first_not_of('0') != std::string::npos)
                return "+set dedicated " + v;
        }
    }
    return "";
}
bool read_file(const std::string& path, std::vector<unsigned char>& out, std::size_t cap) {
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    LARGE_INTEGER size{}; bool ok = GetFileSizeEx(h, &size) && size.QuadPart >= 0 && std::uint64_t(size.QuadPart) <= cap;
    if (ok) {
        out.resize(static_cast<std::size_t>(size.QuadPart));
        std::size_t at = 0;
        while (ok && at < out.size()) {
            DWORD got = 0; const DWORD want = static_cast<DWORD>(std::min<std::size_t>(out.size() - at, 1u << 24));
            ok = ReadFile(h, out.data() + at, want, &got, nullptr) && got > 0; at += got;
        }
    }
    CloseHandle(h);
    return ok;
}
// Whole or absent: written to .tmp, then renamed over.
bool write_file(const std::string& path, const std::vector<unsigned char>& data,
                const std::vector<unsigned char>* tail = nullptr) {
    const std::string tmp = path + ".tmp";
    HANDLE h = CreateFileA(tmp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    bool ok = true;
    for (const std::vector<unsigned char>* part : {&data, tail}) {
        if (!part) continue;
        std::size_t at = 0;
        while (ok && at < part->size()) {
            DWORD w = 0; const DWORD want = static_cast<DWORD>(std::min<std::size_t>(part->size() - at, 1u << 24));
            ok = WriteFile(h, part->data() + at, want, &w, nullptr) && w == want; at += w;
        }
    }
    ok = FlushFileBuffers(h) && ok;
    CloseHandle(h);
    if (!ok) { DeleteFileA(tmp.c_str()); return false; }
    return MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
}
bool exists(const std::string& p) { return GetFileAttributesA(p.c_str()) != INVALID_FILE_ATTRIBUTES; }

#ifdef NAVMEASURE_FAKE_ENGINE
}  // namespace
#include "navmeasure_fakeengine.hpp"
namespace {
#endif
// ------------------------------------------------------------------ engine access (SEH, no C++ objects)
#ifndef NAVMEASURE_FAKE_ENGINE
bool read_bytes(std::uint32_t va, void* out, std::size_t n) {
    __try { std::memcpy(out, reinterpret_cast<const void*>(static_cast<std::uintptr_t>(va)), n); return true; }
    __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
bool write_bytes(std::uint32_t va, const void* src, std::size_t n) {
    __try { std::memcpy(reinterpret_cast<void*>(static_cast<std::uintptr_t>(va)), src, n); return true; }
    __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
#else
// The fake engine's memory; an address it does not hold is read as the process's own (for
// the fault record's EIP and stack) and is never written.
bool host_read(std::uint32_t va, void* out, std::size_t n) {
    __try { std::memcpy(out, reinterpret_cast<const void*>(static_cast<std::uintptr_t>(va)), n); return true; }
    __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
bool read_bytes(std::uint32_t va, void* out, std::size_t n) { return fake::read(va, out, n) || (va >= 0x00400000 && host_read(va, out, n) && !fake::find(va, 1)); }
bool write_bytes(std::uint32_t va, const void* src, std::size_t n) { return fake::write(va, src, n); }
#endif
// This thread's TLS+4, found as 0x4f9750 finds it: fs:[0x2c], the index at 0x6c28e70.
std::uint32_t tls_slot4() {
#ifdef NAVMEASURE_FAKE_ENGINE
    return fake::kSlotBlock + 4;
#endif
    const std::uint32_t array = __readfsdword(0x2C);
    std::uint32_t index = 0, block = 0;
    if (!array || !read_bytes(kTlsIndex, &index, 4) || index > 1088 || !read_bytes(array + index * 4, &block, 4) || !block) return 0;
    return block + 4;
}
bool call_trace(unsigned char* out44, const float* start, const float* end, const float* bounds, int pass, int mask) {
    __try {
#ifdef NAVMEASURE_FAKE_ENGINE
        fake::trace(out44, start, end, bounds, pass, mask);
#else
        reinterpret_cast<void(__cdecl*)(void*, const float*, const float*, const float*, int, int)>(
            static_cast<std::uintptr_t>(iw::kTrace))(out44, start, end, bounds, pass, mask);
#endif
        return true;
    } __except (nm::fault_filter(GetExceptionInformation())) { return false; }
}
bool call_pmove(void* pm) {
#ifdef NAVMEASURE_FAKE_ENGINE
    __try { fake::pmove(pm); return true; }
#else
    __try { reinterpret_cast<void(__cdecl*)(void*)>(static_cast<std::uintptr_t>(kPmove))(pm); return true; }
#endif
    __except (nm::fault_filter(GetExceptionInformation())) { return false; }
}
std::int32_t level_time() { std::int32_t t = 0; return read_bytes(kLevelTime, &t, 4) ? t : 0; }

// ClientThink chain recorder: three naked ClientThink hooks
#include "navmeasure_chain.hpp"

int digit(char c) { return c <= '9' ? c - '0' : c - 'a' + 10; }
bool window_ok(const char* name, std::uint32_t va, const char* hexs) {
    const std::size_t n = std::strlen(hexs) / 2;
    std::vector<unsigned char> got(n);
    const bool readable = read_bytes(va, got.data(), n);
    std::size_t bad = n;
    if (readable)
        for (std::size_t i = 0; i < n; ++i)
            if (got[i] != ((digit(hexs[2 * i]) << 4) | digit(hexs[2 * i + 1]))) { bad = i; break; }
    const bool ok = readable && bad == n;
    if (!ok) out_fmt("guard %s 0x%08x %s at +%u", name, va, readable ? "MISMATCH" : "UNREADABLE", unsigned(bad));
    return ok;
}
bool guards_pass(std::string& why) {
    std::uint32_t lfanew = 0;
    if (!read_bytes(iw::kBase + 0x3C, &lfanew, 4) || lfanew != iw::kLoadedPeOffset) { why = "loaded e_lfanew"; return false; }
    const std::string pe(iw::kLoadedPeHeader84);
    if (!window_ok("loaded_pe_header", iw::kBase + lfanew, pe.c_str())) { why = "loaded PE header"; return false; }
    unsigned bad = 0, total = 0;
    for (const auto& g : iw::kGuards) { ++total; const std::string h(g.hex); if (!window_ok(g.name, g.va, h.c_str())) ++bad; }
    const nm::ReadFn reader = [](std::uint32_t va, void* o, std::size_t n) { return read_bytes(va, o, n); };
    for (const auto& w : nm::kWindows) {
#ifdef BWMAPCAP_STANDALONE
        // Plutonium-update immune: skip windows patched live by Plutonium (0x4F93D7 speed detour, 0x543450 root_triggers).
        if (std::strcmp(w.name, "clientthink_pmove_build") == 0 || std::strcmp(w.name, "root_triggers") == 0) continue;
        ++total;
        std::vector<unsigned char> got(w.size);
        if (!read_bytes(w.va, got.data(), got.size())) { out_fmt("guard %s 0x%08x UNREADABLE", w.name, w.va); ++bad; continue; }
        const nm::WindowVerdict v = nm::match_window(w.va, got.data(), w.hex, w.size, nullptr, 0, reader);
        if (!v.ok) { out_fmt("guard %s 0x%08x MISMATCH at +%u", w.name, w.va, unsigned(v.bad_at)); ++bad; continue; }
#else
        ++total;
        std::vector<nm::LiveFormSpec> forms;
        for (const auto& f : nm::kLiveForms) if (std::strcmp(f.window, w.name) == 0) forms.push_back(f);
        std::vector<unsigned char> got(w.size);
        if (!read_bytes(w.va, got.data(), got.size())) { out_fmt("guard %s 0x%08x UNREADABLE", w.name, w.va); ++bad; continue; }
        const nm::WindowVerdict v = nm::match_window(w.va, got.data(), w.hex, w.size, forms.data(), forms.size(), reader);
        if (!v.ok) { out_fmt("guard %s 0x%08x MISMATCH at +%u", w.name, w.va, unsigned(v.bad_at)); ++bad; continue; }
        if (std::strcmp(v.form, "disk") != 0) {
            out_fmt("guard %s 0x%08x matches Plutonium's live form (first differing byte +%u, jump target 0x%08x, stub dword 0x%08x)",
                    w.name, w.va, unsigned(v.bad_at), v.target, v.captured);
            if (std::strcmp(w.name, "clientthink_pmove_build") == 0) g_speed_dvar_slot = v.captured;
        }
#endif
    }
    out_fmt("guards %u of %u match", total - bad, total);
    if (bad) { why = std::to_string(bad) + " window(s) differ"; return false; }
    return true;
}

// ------------------------------------------------------------------ the job
struct Template {
    int client = -1; std::uint32_t client_ptr = 0, ent_ptr = 0; std::vector<unsigned char> ps;
    unsigned char cmd[nm::kCmdSize]{}, oldcmd[nm::kCmdSize]{}; unsigned char ent58[8]{};
    std::int32_t t0 = 0;
    // a pinned template's BG region (kFlagPinBgs) and the file it came from
    std::vector<unsigned char> bgs; std::string from;
};
struct Job {
    bool active = false; std::string stem, out_path;
    nm::Request q; nm::ResultHeader r; std::vector<unsigned char> payload;
    std::size_t row = 0, command = 0; std::uint32_t rows_out = 0;
    long long started_us = 0; std::uint32_t frames = 0, max_frame_us = 0, budget_us = kDefaultBudgetUs;
    Template t;
    // the MOVE row in flight
    std::vector<unsigned char> work, steps; unsigned char oldcmd[nm::kCmdSize]{}; std::int32_t time = 0;
    // the state around each call, and what the calls did to it
    nm::Region bgs, client, ent;
    std::uint32_t cmds = 0, cmds_wrote_bgs = 0; std::size_t bgs_max = 0; std::uint64_t bgs_total = 0;
    // MOVE switches (params[3] above the client byte) and a row's starting copy
    std::uint32_t flags = 0; std::vector<unsigned char> row_start;
    // FPU/SSE environment: x87 control word and MXCSR around the first call, and how many later calls saw other values
    bool env_have = false; std::uint16_t cw_before = 0, cw_after = 0; std::uint32_t mx_before = 0, mx_after = 0;
    std::uint32_t env_calls = 0, env_differ = 0, mx_flags = 0;
    std::string notes;   // capture and dump lines for the sidecar
    // TRACE ENTS records, one per frame its rows ran in (kTraceEnts)
    std::vector<unsigned char> ents; std::uint32_t ents_records = 0, ents_bad = 0, ents_gent = 0;
    // CHAIN row (navmeasure_chain.hpp): the entity, when the hooks went in and came out
    std::uint32_t chain_ent = 0; bool chain_in = false; std::int32_t chain_at_in = 0, chain_at_out = 0;
    std::vector<unsigned char> chain_body; std::uint32_t chain_bodies = 0;   // one BODY a frame, both arms
};
Job g_job;
void write_ents(Job& j);   // ENTS writer, below step_job

// ------------------------------------------------------------------ FPU environment, read raw
std::uint16_t fpu_cw() {
    std::uint16_t cw = 0;
    __asm { fnstcw cw }   // braced: an unbraced __asm takes the rest of its line
    return cw;
}
std::uint32_t sse_csr() { return _mm_getcsr(); }
std::string u32_at(std::uint32_t va) {
    std::uint32_t v = 0; char b[16];
    if (!read_bytes(va, &v, 4)) return "unreadable";
    std::snprintf(b, sizeof(b), "0x%08x", v); return b;
}

// Stream [va, va+size) of this process to path through .tmp and a rename, 1 MiB at a time; an unreadable MiB is
// written as zeros and counted. False only when the file cannot be written.
bool dump_region(const std::string& path, std::uint32_t va, std::uint32_t size, std::uint32_t& unreadable_mib) {
    const std::string tmp = path + ".tmp";
    HANDLE h = CreateFileA(tmp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    std::vector<unsigned char> buf(1u << 20);
    bool ok = true; unreadable_mib = 0;
    for (std::uint32_t off = 0; ok && off < size; off += std::uint32_t(buf.size())) {
        const std::uint32_t n = std::min<std::uint32_t>(std::uint32_t(buf.size()), size - off);
        if (!read_bytes(va + off, buf.data(), n)) { std::memset(buf.data(), 0, n); ++unreadable_mib; }
        DWORD wrote = 0;
        ok = WriteFile(h, buf.data(), n, &wrote, nullptr) && wrote == n;
    }
    CloseHandle(h);
    if (!ok) { DeleteFileA(tmp.c_str()); return false; }
    return MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
}

bool map_name(std::string& out) {
    std::uint32_t p = 0; char buf[96] = {};
    if (!read_bytes(nm::kRoot, &p, 4) || !p || !read_bytes(p, buf, sizeof(buf) - 1)) return false;
    std::string s(buf);
    const std::string pre = "maps/mp/", suf = ".d3dbsp";
    if (s.size() > pre.size() + suf.size() && s.compare(0, pre.size(), pre) == 0 && s.compare(s.size() - suf.size(), suf.size(), suf) == 0)
        s = s.substr(pre.size(), s.size() - pre.size() - suf.size());
    out = s; return !s.empty();
}

void finish(std::uint16_t status, std::uint16_t reason) {
    g_stage = "finish";
    Job& j = g_job;
    j.r.status = status; j.r.reason = reason; j.r.rows_out = j.rows_out;
    j.r.frames = j.frames; j.r.max_frame_us = j.max_frame_us; j.r.budget_us = j.budget_us;
    j.r.wall_ms = static_cast<std::uint32_t>((now_us() - j.started_us) / 1000);
    j.r.level_time_end = level_time();
    j.r.server_ms = static_cast<std::uint32_t>(j.r.level_time_end - j.r.level_time_start);
    j.q.trace.clear(); j.q.trace.shrink_to_fit(); j.q.move.clear(); j.q.move.shrink_to_fit();
    const auto header = nm::encode_result_header(j.r, j.payload);
    const bool wrote = write_file(j.out_path, header, &j.payload);
    if (j.q.h.kind == nm::kMove) {
        // FPU/environment sidecar: inputs only, one "key value" a line (navmeasure_codec.py decode_env)
        char line[160]; std::string env;
        auto add = [&](const char* k, const std::string& v) { env += std::string(k) + " " + v + "\n"; };
        auto hx = [&](std::uint32_t v) { std::snprintf(line, sizeof(line), "0x%08x", v); return std::string(line); };
        add("request", j.stem); add("port", std::to_string(g_port)); add("pid", std::to_string(GetCurrentProcessId()));
        add("flags", hx(j.flags)); add("template", j.t.from.empty() ? "live" : j.t.from);
        add("template_t0", std::to_string(j.t.t0));
        add("pmove_calls", std::to_string(j.env_calls));
        add("fpu_cw_before", j.env_have ? hx(j.cw_before) : "none"); add("fpu_cw_after", j.env_have ? hx(j.cw_after) : "none");
        add("mxcsr_before", j.env_have ? hx(j.mx_before) : "none"); add("mxcsr_after", j.env_have ? hx(j.mx_after) : "none");
        add("calls_differing", std::to_string(j.env_differ));   // x87 word or MXCSR control bits other than the first call's
        add("mxcsr_flags_seen", hx(j.mx_flags));                  // the sticky exception flags any call left
        add("crt_sse2_math", u32_at(kCrtSse2Math)); add("crt_sse2_ftol", u32_at(kCrtSse2Ftol));
        add("thread_frame", hx(GetCurrentThreadId())); add("thread_server", u32_at(kServerThreadId));
        add("thread_main", u32_at(kMainThreadId));
        env += j.notes;
        const std::vector<unsigned char> eb(env.begin(), env.end());
        if (!write_file(g_data + j.stem + "." + std::to_string(g_port) + ".env.txt", eb)) out_fmt("request %s env sidecar NOT written", j.stem.c_str());
    }
    if (j.q.h.kind == nm::kTrace && (j.flags & nm::kTraceEnts)) write_ents(j);
    const double secs = j.r.wall_ms / 1000.0;
    if (j.q.h.kind == nm::kMove)
        out_fmt("request %s pmove calls %u, %u wrote into the BG state (most %zu bytes, %llu in all), every one undone; "
                "live client and entity unchanged by every call", j.stem.c_str(), j.cmds, j.cmds_wrote_bgs, j.bgs_max,
                static_cast<unsigned long long>(j.bgs_total));
    out_fmt("request %s kind %u status %u reason %u rows_in %u rows_out %u frames %u wall_ms %u max_frame_us %u rate %.0f/s write %s",
            j.stem.c_str(), j.q.h.kind, status, reason, j.r.rows_in, j.rows_out, j.frames, j.r.wall_ms, j.max_frame_us,
            secs > 0 ? j.rows_out / secs : 0.0, wrote ? "ok" : "FAILED");
    log_info("request " + j.stem + (status == nm::kComplete ? " COMPLETE" : " NOT COMPLETE") + ", rows " + std::to_string(j.rows_out));
    g_done.insert(j.stem);
    // Every waiting part's clock restarts: the time it spent behind this part was not a wait for its template.
    g_waiting.clear(); g_air_since.clear();
    j = Job();
}
void refuse(const std::string& stem, const std::string& out_path, const nm::Header* h, std::uint16_t reason, const std::string& why) {
    Job& j = g_job; j = Job(); j.stem = stem; j.out_path = out_path; j.started_us = now_us();
    if (h) { j.q.h = *h; j.r.kind = h->kind; j.r.map = h->map; }
    j.r.dll_sha = g_dll_sha; j.r.engine_sha = g_engine_sha; j.r.pid = GetCurrentProcessId(); j.r.port = g_port;
    j.r.level_time_start = level_time();
    out_fmt("request %s refused: %s", stem.c_str(), why.c_str());
    finish(nm::kRefused, reason);
}

bool take_template(int n, Template& t, std::string& why, bool need_ground = true) {
    if (n < 0 || n >= kMaxClients) { why = "template client out of range"; return false; }
    const std::uint32_t ent = kGEntities + std::uint32_t(n) * kGEntityStride;
    std::uint32_t client = 0; std::int32_t connected = 0;
    if (!read_bytes(ent + kEntClient, &client, 4) || !client) { why = "no client on that entity"; return false; }
    if (!read_bytes(client + kClientConnected, &connected, 4) || connected != 2) { why = "client not connected (" + std::to_string(connected) + ")"; return false; }
    t.ps.resize(nm::kPsCopy);
    // ClientThink's command is client+0x333c and its previous one +0x3368 (0x4f9785 copies the
    // first over the second before the think)
    if (!read_bytes(client, t.ps.data(), t.ps.size()) || !read_bytes(client + kClientCmd, t.cmd, sizeof(t.cmd)) ||
        !read_bytes(client + kClientLastCmd, t.oldcmd, sizeof(t.oldcmd)) ||
        !read_bytes(ent + 0x58, t.ent58, sizeof(t.ent58))) { why = "template unreadable"; return false; }
    const std::int32_t pm_type = nm::geti32(&t.ps[nm::ps::pm_type]), ground = nm::geti32(&t.ps[nm::ps::ground]);
    out_fmt("template client %d pm_type %d ground %d gravity %d speed %d ps+0x23c(unconfirmed weapon index) %u commandTime %d "
            "perks ps+0x4ec 0x%08x ps+0x4f0 0x%08x (fast mantle %d)",
            n, pm_type, ground, nm::geti32(&t.ps[nm::ps::gravity]), nm::geti32(&t.ps[nm::ps::speed]),
            nm::get32(&t.ps[nm::ps::hand_word]), nm::geti32(&t.ps[nm::ps::command_time]), nm::get32(&t.ps[nm::ps::perks0]),
            nm::get32(&t.ps[nm::ps::perks1]), int(nm::get32(&t.ps[nm::ps::perks1]) & 1));
    if (pm_type != 0) { why = "template pm_type is not 0"; return false; }
    if (need_ground && ground == static_cast<std::int32_t>(nm::kEntityNone)) { why = "template is in the air"; return false; }
    t.client = n; t.client_ptr = client; t.ent_ptr = ent; t.t0 = level_time();
    return true;
}

// ------------------------------------------------------------------ the template file (NMT1)
// A pinned request takes its template from <x>.tpl, x the part of its stem after "-pin-". 0 = taken, 1 = not there yet
// (the request waits as for a live template), 2 = refused (why says what). The live client and entity at the file's
// client index are the regions run_around checks; the copy, both commands, ent+0x58 and t0 are the file's.
int load_template(const std::string& stem, Template& t, std::string& why) {
    const std::size_t at = stem.find("-pin-");
    if (at == std::string::npos || at + 5 >= stem.size()) { why = "a pinned request's stem names no template (<stem>-pin-<x>)"; return 2; }
    const std::string name = stem.substr(at + 5) + ".tpl";
    if (!exists(g_data + name)) { why = "template file " + name + " not there yet"; return 1; }
    std::vector<unsigned char> b;
    if (!read_file(g_data + name, b, nm::kTemplateFileCap)) { why = "template file " + name + " unreadable"; return 2; }
    nm::TemplateFile f; const char* bad = "";
    if (!nm::decode_template(b, f, bad)) { why = "template file " + name + " refused: " + bad; return 2; }
    if (f.client < 0 || f.client >= kMaxClients) { why = "template file client out of range"; return 2; }
    const std::uint32_t ent = kGEntities + std::uint32_t(f.client) * kGEntityStride;
    std::uint32_t client = 0;
    if (!read_bytes(ent + kEntClient, &client, 4) || !client) { why = "no live client at the template file's index"; return 2; }
    if ((g_job.flags & nm::kFlagPinBgs) && (f.bgs_va != kBgs || f.bgs.size() != kBgsEnd - kBgs)) { why = "template file holds no BG region to pin"; return 2; }
    t.client = f.client; t.client_ptr = client; t.ent_ptr = ent; t.t0 = f.t0;
    t.ps = f.ps; std::memcpy(t.cmd, f.cmd.data(), sizeof(t.cmd)); std::memcpy(t.oldcmd, f.oldcmd.data(), sizeof(t.oldcmd));
    std::memcpy(t.ent58, f.ent58.data(), sizeof(t.ent58));
    if (g_job.flags & nm::kFlagPinBgs) t.bgs = f.bgs;
    t.from = name;
    out_fmt("request %s pinned to %s: captured by port %u pid %u at level time %d, t0 %d, client %d, template request %s",
            stem.c_str(), name.c_str(), f.port, f.pid, f.level_time, f.t0, f.client, hex(f.request_sha).c_str());
    return 0;
}
// ------------------------------------------------------------------ the capture's zone file (NMZ1)
// With kFlagZoneDump, <stem>.zones.bin holds what a replay needs beyond .data and the weapon blocks:
//   kind 1: every loaded zone's block 3, where the asset loaders put every asset's sub-data (0x4cdcc0(3) in 0x4c6600,
//           0x4bf7b0). The zones are 33 slots of 0xac at 0x17d29a8 (0x4cd3e0): the name at +4, the XZoneMemory at
//           +0x4c, 9 blocks {base, size} (0x4cdb90). Each zone's bytes are written ONCE per process (block 3 does not
//           change after load): a later capture in the process, on the same map or after a map change,
//   kind 4: refers to the file that holds a zone already written (same name, base and size): 128 bytes, that file's
//           sha256, its NUL-padded name (64 bytes), and the sha256 of the zone's LIVE bytes at this capture, read in
//           the same 64 KiB chunks (zeros where unreadable, counted); aux2 = the zone's size. Version 2 stores a live
//           hash instead of repeating the bytes: a replay refuses a row whose live hash differs from the referenced
//           file's bytes for that zone, and the dump prints each such zone ("zone_drift") as it writes. Version 1's
//           reference was 96 bytes, without the live hash.
//   kind 2: every asset pool outside the image (Plutonium moves 11 to the heap): P [0x8ab258+4t], N [0x8aaf78+4t],
//           4 + N x the initialiser's stride bytes from P ([P] is the free head, the entries follow).
//   kind 3: the mantle's two animation trees, [0x8db924] and [0x8db928] (0x416cd0): 4 + 8 x [ptr] bytes (0x5d53f0).
// Kinds 2 and 3 are taken at every capture. The file: "NMZ1", version 1, pid, port, level time, records, the request's
// sha256; then per record its 72-byte header (kind, id, va, size, aux, aux2, a 48-byte name), its bytes (zeros where a
// 64 KiB chunk is unreadable), and a u32 of unreadable chunks. navmeasure_codec.py decode_zones reads it.
constexpr std::uint32_t kZoneTable = 0x017D29A8, kZoneSlots = 33, kZoneStride = 0xAC, kZoneMem = 0x4C, kZoneBlock = 3;
constexpr std::uint32_t kPoolPtrs = 0x008AB258, kPoolSizes = 0x008AAF78, kPoolTypes = 46, kMantleTrees = 0x008DB924;
constexpr std::uint16_t kPoolStride[kPoolTypes] = {68, 72, 88, 36, 308, 104, 16, 16, 100, 228, 32, 12, 136, 44, 0, 0, 0, 0,
    0, 96, 0, 0, 24, 0, 24, 12, 176, 8, 164, 1956, 0, 52, 8, 8, 0, 0, 0, 0, 16, 24, 16, 32, 12, 112, 1020, 96};
constexpr std::uint32_t kZoneRecordCap = 256u << 20, kZoneFileCap = 1024u << 20, kZoneChunk = 64u << 10, kTreeCountCap = 4096;
constexpr std::uint32_t kZoneRefSize = 128, kZoneRefName = 64, kZonesVersion = 2;
struct ZoneRec { std::uint32_t kind, id, va, size, aux, aux2; char name[48]; std::string key; };
struct ZoneHeld { std::string file; nm::Digest sha; nm::Digest zone_sha; };   // zone_sha: that zone's bytes as written
std::map<std::string, ZoneHeld> g_zone_held;   // "name@base+size" -> the file of this process that holds its bytes
std::string zone_key(const char* name, std::uint32_t base, std::uint32_t size) {
    char k[96]; std::snprintf(k, sizeof(k), "%.47s@%08x+%08x", name, base, size); return k;
}
// ------------------------------------------------------------------ auxiliary plugin TLS carry (weapontime_probe g_carry)
// The optional fire-rate fix plugin (weapontime_probe.dll, pinned build 6c7845561305) keeps its pending remainders in a
// thread_local table, not in the engine. Its TLS index cell is at module + 0x26a94; both of its
// accesses (the store at rva 0x57a0, the take at rva 0x687c) take block = fs:[0x2C][index], g_carry = block + 8, 64
// entries of {u32 key = ps + hand x 28, i32 remainder}; the block is 520 bytes. navmeasure's frame runs on the server
// main thread, the thread its hooks run on. Kind 5 'plugin_tls' takes the whole block, after a guard on the two access
// sites (the module is relocatable: the index load names module + 0x26a94); any other build of the plugin refuses it.
constexpr std::uint32_t kPluginIndexRva = 0x26A94, kPluginTlsSize = 520;
#ifdef NAVMEASURE_FAKE_ENGINE
std::uint32_t plugin_base() { return fake::find(fake::kPluginBase, 4) ? fake::kPluginBase : 0; }
std::uint32_t tls_vector() { return fake::kTlsVector; }
#else
std::uint32_t plugin_base() { return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(GetModuleHandleA("weapontime_probe.dll"))); }
std::uint32_t tls_vector() { return __readfsdword(0x2C); }
#endif
// "" when the plugin's two access sites are the shipped file's, else what differs
std::string plugin_guard(std::uint32_t base) {
    const std::uint32_t cell = base + kPluginIndexRva;
    unsigned char load[6] = {0x8B, 0x0D, 0, 0, 0, 0};
    std::memcpy(load + 2, &cell, 4);
    const unsigned char fsread[6] = {0x64, 0xA1, 0x2C, 0x00, 0x00, 0x00};
    const unsigned char vecA[3] = {0x8B, 0x04, 0x88}, plusA[6] = {0x8D, 0x80, 0x08, 0x00, 0x00, 0x00};
    const unsigned char vecB[3] = {0x8B, 0x3C, 0x88}, plusB[6] = {0x8D, 0x87, 0x08, 0x00, 0x00, 0x00};
    struct Want { std::uint32_t rva; const unsigned char* b; std::size_t n; const char* what; };
    const Want want[] = {{0x57A0, load, 6, "store: the index load"}, {0x57A9, fsread, 6, "store: fs:[0x2c]"},
                         {0x57BD, vecA, 3, "store: the vector slot"}, {0x57C6, plusA, 6, "store: +8"},
                         {0x687C, load, 6, "take: the index load"}, {0x6882, fsread, 6, "take: fs:[0x2c]"},
                         {0x6888, vecB, 3, "take: the vector slot"}, {0x688B, plusB, 6, "take: +8"}};
    for (const auto& w : want) {
        unsigned char got[8] = {};
        if (!read_bytes(base + w.rva, got, w.n)) return std::string(w.what) + " unreadable";
        if (std::memcmp(got, w.b, w.n) != 0) return std::string(w.what) + " differs";
    }
    return "";
}
// The kind 5 record, or false with a note (the plugin is not loaded, its build differs, or its block is unreadable).
bool plugin_tls_record(ZoneRec& r, std::string& note) {
    const std::uint32_t base = plugin_base();
    if (!base) { note = "plugin_tls absent: weapontime_probe.dll not loaded"; return false; }
    const std::string g = plugin_guard(base);
    if (!g.empty()) { note = "plugin_tls REFUSED guard: " + g; return false; }
    std::uint32_t index = 0, slot = 0;
    if (!read_bytes(base + kPluginIndexRva, &index, 4) || index > 1088 || !read_bytes(tls_vector() + 4 * index, &slot, 4) || !slot) {
        note = "plugin_tls REFUSED: this thread has no block for the plugin's TLS index"; return false;
    }
    r = ZoneRec{}; r.kind = 5; r.id = 0; r.va = slot; r.size = kPluginTlsSize; r.aux = base; r.aux2 = index;
    std::snprintf(r.name, sizeof(r.name), "weapontime_probe.dll");
    note = "plugin_tls taken";
    return true;
}
std::string g_plugin_note;
bool zone_records(std::vector<ZoneRec>& out, std::string& why) {
    std::uint64_t total = 0;
    auto add = [&](const ZoneRec& r) {
        if (r.size == 0 || r.size > kZoneRecordCap || total + r.size > kZoneFileCap) return false;
        total += r.size; out.push_back(r); return true;
    };
    for (std::uint32_t s = 0; s < kZoneSlots; ++s) {
        const std::uint32_t z = kZoneTable + s * kZoneStride;
        ZoneRec r{}; std::uint32_t base = 0, size = 0;
        if (!read_bytes(z + 4, r.name, sizeof(r.name) - 1) || !r.name[0]) continue;
        if (!read_bytes(z + kZoneMem + 8 * kZoneBlock, &base, 4) || !read_bytes(z + kZoneMem + 8 * kZoneBlock + 4, &size, 4) || !base || !size) continue;
        r.key = zone_key(r.name, base, size);
        if (g_zone_held.count(r.key)) { r.kind = 4; r.id = s; r.va = base; r.size = kZoneRefSize; r.aux = kZoneBlock; r.aux2 = size; }
        else { r.kind = 1; r.id = s; r.va = base; r.size = size; r.aux = kZoneBlock; }
        if (!add(r)) { why = "zone " + std::string(r.name) + "'s block over its cap"; return false; }
    }
    for (std::uint32_t t = 0; t < kPoolTypes; ++t) {
        std::uint32_t pool = 0, n = 0;
        if (!kPoolStride[t] || !read_bytes(kPoolPtrs + 4 * t, &pool, 4) || !read_bytes(kPoolSizes + 4 * t, &n, 4) || !pool || !n) continue;
        if (pool >= 0x00400000 && pool < kDataVa + kDataSize) continue;   // in the image: already in .data
        const std::uint64_t size = 4 + std::uint64_t(n) * kPoolStride[t];
        if (size > kZoneRecordCap) { why = "pool " + std::to_string(t) + " over its cap"; return false; }
        ZoneRec r{}; r.kind = 2; r.id = t; r.va = pool; r.size = std::uint32_t(size); r.aux = n; r.aux2 = kPoolStride[t];
        if (!add(r)) { why = "pool " + std::to_string(t) + " over the file's cap"; return false; }
    }
    for (std::uint32_t s = 0; s < 2; ++s) {
        std::uint32_t tree = 0, count = 0;
        if (!read_bytes(kMantleTrees + 4 * s, &tree, 4) || !tree || !read_bytes(tree, &count, 4) || !count) continue;
        if (count > kTreeCountCap) { why = "mantle tree " + std::to_string(s) + " count over its cap"; return false; }
        ZoneRec r{}; r.kind = 3; r.id = s; r.va = tree; r.size = 4 + 8 * count; r.aux = count;
        if (!add(r)) { why = "mantle tree over the file's cap"; return false; }
    }
#ifndef BWMAPCAP_STANDALONE
    ZoneRec p{};
    if (plugin_tls_record(p, g_plugin_note) && !add(p)) { why = "plugin_tls over the file's cap"; return false; }
#endif
    return true;
}
void dump_zones(Job& j) {
    char line[360];
    const long long t0 = now_us();
    std::vector<ZoneRec> recs; std::string why;
    if (!zone_records(recs, why)) { j.notes += "zones REFUSED " + why + "\n"; out_fmt("request %s zones REFUSED %s", j.stem.c_str(), why.c_str()); return; }
    const std::string name = j.stem + ".zones.bin", path = g_data + name, tmp = path + ".tmp";
    HANDLE h = CreateFileA(tmp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) { j.notes += "zones NOT written (open)\n"; out_fmt("request %s zones NOT written (open)", j.stem.c_str()); return; }
    nm::Sha256 sha; bool ok = true;
    auto put = [&](const void* d, std::size_t n) {
        DWORD wrote = 0;
        ok = ok && WriteFile(h, d, DWORD(n), &wrote, nullptr) && wrote == n;
        if (ok) sha.update(static_cast<const unsigned char*>(d), n);
    };
    std::vector<unsigned char> head = {'N', 'M', 'Z', '1'};
    nm::put32(head, kZonesVersion); nm::put32(head, GetCurrentProcessId()); nm::put32(head, std::uint32_t(g_port));
    nm::put32(head, std::uint32_t(level_time())); nm::put32(head, std::uint32_t(recs.size())); nm::putbytes(head, j.q.request_sha.data(), 32);
    put(head.data(), head.size());
    std::vector<unsigned char> buf(kZoneChunk);
    std::vector<std::pair<std::string, nm::Digest>> fresh;   // each zone written whole here, with its own bytes' sha256
    std::uint32_t zones = 0, refs = 0, drifted = 0, pools = 0, trees = 0, plugin = 0, bad_all = 0; std::uint64_t zbytes = 0, pbytes = 0;
    for (const auto& r : recs) {
        std::vector<unsigned char> rh;
        nm::put32(rh, r.kind); nm::put32(rh, r.id); nm::put32(rh, r.va); nm::put32(rh, r.size); nm::put32(rh, r.aux); nm::put32(rh, r.aux2);
        nm::putbytes(rh, reinterpret_cast<const unsigned char*>(r.name), sizeof(r.name));
        put(rh.data(), rh.size());
        std::uint32_t bad = 0;
        if (r.kind == 4) {   // the zone's bytes are in an earlier file of this process; its LIVE bytes are hashed here
            const ZoneHeld& z = g_zone_held.at(r.key);
            nm::Sha256 live;
            for (std::uint32_t off = 0; off < r.aux2; off += kZoneChunk) {
                const std::uint32_t n = std::min<std::uint32_t>(kZoneChunk, r.aux2 - off);
                if (!read_bytes(r.va + off, buf.data(), n)) { std::memset(buf.data(), 0, n); ++bad; }
                live.update(buf.data(), n);
            }
            const nm::Digest ld = live.digest();
            std::vector<unsigned char> ref(kZoneRefSize, 0);
            std::memcpy(ref.data(), z.sha.data(), 32);
            std::memcpy(ref.data() + 32, z.file.data(), std::min<std::size_t>(z.file.size(), kZoneRefName - 1));
            std::memcpy(ref.data() + 32 + kZoneRefName, ld.data(), 32);
            put(ref.data(), ref.size());
            if (ld != z.zone_sha) {
                ++drifted;
                std::snprintf(line, sizeof(line), "zone_drift %.47s base %08x size %u: live %s, %s holds %s\n", r.name, r.va, r.aux2,
                              hex(ld).c_str(), z.file.c_str(), hex(z.zone_sha).c_str());
                j.notes += line; out_fmt("request %s %s", j.stem.c_str(), line);
            }
        } else {
            nm::Sha256 own;
            for (std::uint32_t off = 0; ok && off < r.size; off += kZoneChunk) {
                const std::uint32_t n = std::min<std::uint32_t>(kZoneChunk, r.size - off);
                if (!read_bytes(r.va + off, buf.data(), n)) { std::memset(buf.data(), 0, n); ++bad; }
                put(buf.data(), n);
                if (r.kind == 1) own.update(buf.data(), n);
            }
            if (r.kind == 1) fresh.emplace_back(r.key, own.digest());
        }
        put(&bad, 4); bad_all += bad;
        if (r.kind == 1) { ++zones; zbytes += r.size; }
        else if (r.kind == 4) ++refs;
        else if (r.kind == 2) { ++pools; pbytes += r.size; }
        else if (r.kind == 3) ++trees;
        else ++plugin;
    }
    CloseHandle(h);
    if (ok) ok = MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING) != 0; else DeleteFileA(tmp.c_str());
    nm::Digest d{};
    if (ok) { d = sha.digest(); for (const auto& k : fresh) g_zone_held[k.first] = ZoneHeld{name, d, k.second}; }
    std::snprintf(line, sizeof(line), "zones %s %s records %zu zones %u refs %u drifted %u block3_bytes %llu pools %u pool_bytes %llu trees %u plugin_tls %u unreadable_chunks %u sha %s us %lld\n",
                  ok ? "written" : "NOT written", name.c_str(), recs.size(), zones, refs, drifted, static_cast<unsigned long long>(zbytes), pools,
                  static_cast<unsigned long long>(pbytes), trees, plugin, bad_all, ok ? hex(d).c_str() : "-", now_us() - t0);
    j.notes += line; out_fmt("request %s %s", j.stem.c_str(), line);
    j.notes += g_plugin_note + "\n"; out_fmt("request %s %s", j.stem.c_str(), g_plugin_note.c_str());
}

// A capture request's template, written once (an existing file is kept, never overwritten), with the BG region read
// in the same frame; and with kFlagDataDump, .data and the weapon blocks of that frame.
void capture_template(Job& j) {
    nm::TemplateFile f;
    f.client = j.t.client; f.client_ptr = j.t.client_ptr; f.ent_ptr = j.t.ent_ptr; f.t0 = j.t.t0;
    f.level_time = level_time(); f.pid = GetCurrentProcessId(); f.port = std::uint32_t(g_port); f.request_sha = j.q.request_sha;
    f.ps = j.t.ps; f.cmd.assign(j.t.cmd, j.t.cmd + sizeof(j.t.cmd)); f.oldcmd.assign(j.t.oldcmd, j.t.oldcmd + sizeof(j.t.oldcmd));
    f.ent58.assign(j.t.ent58, j.t.ent58 + sizeof(j.t.ent58));
    f.bgs_va = kBgs; f.bgs.resize(kBgsEnd - kBgs);
    if (!read_bytes(kBgs, f.bgs.data(), f.bgs.size())) { f.bgs.clear(); j.notes += "capture_bgs unreadable\n"; }
    const std::string name = j.stem + ".tpl";
    if (exists(g_data + name)) { out_fmt("request %s capture: %s exists, kept", j.stem.c_str(), name.c_str()); j.notes += "capture kept_existing " + name + "\n"; }
    else {
        const bool ok = write_file(g_data + name, nm::encode_template(f));
        out_fmt("request %s capture: %s %s (t0 %d, level time %d, BG %zu bytes)", j.stem.c_str(), name.c_str(), ok ? "written" : "NOT written",
                f.t0, f.level_time, f.bgs.size());
        j.notes += std::string("capture ") + (ok ? "written " : "failed ") + name + "\n";
    }
    if (j.flags & nm::kFlagZoneDump) dump_zones(j);
    if (!(j.flags & nm::kFlagDataDump)) return;
    std::uint32_t bad = 0;
    const long long t0 = now_us();
    const bool ok = dump_region(g_data + j.stem + ".data.bin", kDataVa, kDataSize, bad);
    char line[200];
    std::snprintf(line, sizeof(line), "data_dump va 0x%08x size 0x%08x %s unreadable_mib %u us %lld\n", kDataVa, kDataSize,
                  ok ? "written" : "FAILED", bad, now_us() - t0);
    j.notes += line; out_fmt("request %s %s", j.stem.c_str(), line);
    // the weapon blocks: per weapon 0..count, each table's pointer and kWeaponBlock bytes at it (zeros if unreadable)
    std::uint32_t count = 0;
    std::vector<unsigned char> w;
    if (!read_bytes(kWeaponCount, &count, 4) || count > kWeaponCap) { j.notes += "weapons count_unreadable\n"; count = 0; }
    std::vector<unsigned char> blk(kWeaponBlock);
    std::uint32_t got = 0;
    for (std::uint32_t k = 0; k <= count && count; ++k)
        for (std::uint32_t table : {kWeaponDefs, kWeaponVariants}) {
            std::uint32_t ptr = 0;
            const bool have = read_bytes(table + 4 * k, &ptr, 4) && ptr && read_bytes(ptr, blk.data(), blk.size());
            if (!have) std::memset(blk.data(), 0, blk.size()); else ++got;
            nm::put32(w, k); nm::put32(w, table); nm::put32(w, ptr); nm::put32(w, have ? 1 : 0); nm::putbytes(w, blk.data(), blk.size());
        }
    const bool wok = write_file(g_data + j.stem + ".weap.bin", w);
    std::snprintf(line, sizeof(line), "weapons count %u blocks_read %u of %u %s\n", count, got, count ? 2 * (count + 1) : 0, wok ? "written" : "FAILED");
    j.notes += line; out_fmt("request %s %s", j.stem.c_str(), line);
}

// ------------------------------------------------------------------ CODE: live image compared against the disk file
struct DiskImage { std::vector<unsigned char> file; struct Sec { std::uint32_t va, vsize, raw, rawsize; }; std::vector<Sec> secs; };
bool load_disk(DiskImage& d, std::string& why) {
    if (g_engine_path.empty() || !read_file(g_engine_path, d.file, 64u * 1024 * 1024)) { why = "disk engine unreadable"; return false; }
    const auto& f = d.file;
    if (f.size() < 0x400) { why = "disk engine short"; return false; }
    const std::uint32_t pe = nm::get32(&f[0x3C]);
    if (pe + 0xF8 > f.size() || std::memcmp(&f[pe], "PE\0\0", 4) != 0) { why = "disk engine not PE"; return false; }
    const std::uint16_t nsec = nm::get16(&f[pe + 6]), opt = nm::get16(&f[pe + 20]);
    const std::uint32_t base = nm::get32(&f[pe + 24 + 28]);
    for (std::uint16_t i = 0; i < nsec; ++i) {
        const std::size_t s = pe + 24 + opt + 40u * i;
        if (s + 40 > f.size()) { why = "section table"; return false; }
        d.secs.push_back({base + nm::get32(&f[s + 12]), nm::get32(&f[s + 8]), nm::get32(&f[s + 20]), nm::get32(&f[s + 16])});
    }
    return true;
}
// The disk byte at va: 1 and the byte, or 0 when va lies in no section's raw data (its bss, or outside the image).
int disk_byte(const DiskImage& d, std::uint32_t va, unsigned char& out) {
    for (const auto& s : d.secs)
        if (va >= s.va && va - s.va < s.rawsize && std::size_t(s.raw) + (va - s.va) < d.file.size()) { out = d.file[s.raw + (va - s.va)]; return 1; }
    return 0;
}
// One summary row a range (type 0: va, size, bytes compared, runs) and one row a differing run (type 1: va, length,
// flags bit0 live unreadable / bit1 no disk byte, 0; then the live and the disk bytes). Runs closer than 8 equal
// bytes are one run.
bool run_code(Job& j, std::string& why) {
    DiskImage d;
    if (!load_disk(d, why)) return false;
    std::uint64_t compared_all = 0, differ_all = 0; std::uint32_t runs_all = 0;
    for (const auto& r : j.q.code) {
        std::vector<unsigned char> live(r.size), disk(r.size), lok(r.size), dok(r.size);
        // page by page: a page is readable or not as a whole
        for (std::uint32_t off = 0; off < r.size;) {
            const std::uint32_t a = r.va + off, n = std::min<std::uint32_t>(0x1000 - (a & 0xFFF), r.size - off);
            if (read_bytes(a, live.data() + off, n)) std::memset(lok.data() + off, 1, n);
            off += n;
        }
        for (std::uint32_t k = 0; k < r.size; ++k) dok[k] = static_cast<unsigned char>(disk_byte(d, r.va + k, disk[k]));
        std::uint32_t compared = 0, runs = 0;
        for (std::uint32_t m = 0; m < r.size; ++m) if (lok[m] && dok[m]) ++compared;
        auto differs = [&](std::uint32_t m) { return !(lok[m] && dok[m] && live[m] == disk[m]); };
        std::vector<unsigned char> rows;
        std::uint32_t k = 0;
        while (k < r.size) {
            if (!differs(k)) { ++k; continue; }
            std::uint32_t end = k + 1;   // one past the run's last differing byte; fewer than 8 equal bytes join two runs
            for (std::uint32_t m = k + 1; m < r.size && m - end < 8; ++m) if (differs(m)) end = m + 1;
            const std::uint32_t len = end - k;
            std::uint32_t flags = 0;
            for (std::uint32_t m = k; m < end; ++m) { if (!lok[m]) flags |= 1; if (!dok[m]) flags |= 2; }
            nm::put32(rows, 1); nm::put32(rows, r.va + k); nm::put32(rows, len); nm::put32(rows, flags); nm::put32(rows, 0);
            nm::putbytes(rows, live.data() + k, len); nm::putbytes(rows, disk.data() + k, len);
            ++runs; differ_all += len;
            k = end;
            if (j.payload.size() + rows.size() > nm::kCodeOutCap) { why = "differing bytes over the output cap"; return false; }
        }
        nm::put32(j.payload, 0); nm::put32(j.payload, r.va); nm::put32(j.payload, r.size); nm::put32(j.payload, compared); nm::put32(j.payload, runs);
        nm::putbytes(j.payload, rows.data(), rows.size());
        j.rows_out += 1 + runs; runs_all += runs; compared_all += compared;
        out_fmt("code range 0x%08x size 0x%x: %u bytes compared, %u differing runs", r.va, r.size, compared, runs);
    }
    out_fmt("code %zu ranges: %llu bytes compared, %u runs, %llu bytes in them", j.q.code.size(),
            static_cast<unsigned long long>(compared_all), runs_all, static_cast<unsigned long long>(differ_all));
    return true;
}

// True when the request is waiting (a MOVE whose template is not ready yet).
bool start(const std::string& stem) {
    const std::string in = g_data + stem + ".nmq";
    const std::string out_path = g_data + stem + "." + std::to_string(g_port) + ".nmr";
    std::vector<unsigned char> head;
    // The header first: its caps are checked before the payload is read.
    {
        HANDLE h = CreateFileA(in.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h == INVALID_HANDLE_VALUE) { refuse(stem, out_path, nullptr, nm::kIo, "cannot open"); return false; }
        head.resize(nm::kHeaderQ); DWORD got = 0;
        const bool ok = ReadFile(h, head.data(), DWORD(nm::kHeaderQ), &got, nullptr) && got == nm::kHeaderQ;
        CloseHandle(h);
        if (!ok) { refuse(stem, out_path, nullptr, nm::kBadHeader, "short header"); return false; }
    }
    nm::Header hd; nm::Reason why = nm::kNone;
    if (!nm::parse_header(head.data(), head.size(), hd, why)) { refuse(stem, out_path, nullptr, why, "header"); return false; }
    std::vector<unsigned char> data;
    if (!read_file(in, data, nm::kHeaderQ + std::size_t(hd.payload_bytes))) { refuse(stem, out_path, &hd, nm::kIo, "read"); return false; }
    Job& j = g_job; j = Job();
    j.stem = stem; j.out_path = out_path; j.started_us = now_us();
    if (!nm::parse_request(data, j.q, why)) { refuse(stem, out_path, &hd, why, "rows"); return false; }
    data.clear(); data.shrink_to_fit();
    j.r.kind = j.q.h.kind; j.r.map = j.q.h.map; j.r.request_sha = j.q.request_sha;
    j.r.dll_sha = g_dll_sha; j.r.engine_sha = g_engine_sha; j.r.pid = GetCurrentProcessId(); j.r.port = g_port;
    j.r.rows_in = j.q.h.rows; j.r.level_time_start = level_time();
    if (j.q.h.params[0]) j.budget_us = std::min(j.q.h.params[0], kMaxBudgetUs);
    std::string loaded;
    if (!map_name(loaded) || loaded != j.q.h.map) {
        if (j.q.h.kind == nm::kMove && (j.q.h.params[3] & nm::kFlagWaitMap)) {   // wait until target map loads (multi-map job)
            std::string& said = g_map_waiting[stem];
            if (said != loaded || said.empty()) {
                out_fmt("request %s waits for its map [%s] (loaded [%s])", stem.c_str(), j.q.h.map.c_str(), loaded.c_str());
                said = loaded.empty() ? std::string("?") : loaded;
            }
            j = Job();
            return true;
        }
        out_fmt("map loaded [%s] request [%s]", loaded.c_str(), j.q.h.map.c_str()); finish(nm::kRefused, nm::kMapMismatch); return false;
    }
    g_map_waiting.erase(stem);
    if (j.q.h.kind == nm::kTrace && j.q.h.params[1] && level_time() < std::int32_t(j.q.h.params[1])) {
        // A snapshot TRACE waits for its target level time (after the test script places and holds bodies)
        if (g_time_waiting.insert(stem).second)
            out_fmt("request %s waits for level time %u (now %d)", stem.c_str(), j.q.h.params[1], level_time());
        j = Job();
        return true;
    }
    g_time_waiting.erase(stem);
    std::vector<nm::Array> arrays; std::string why_arrays;
    const nm::ReadFn reader = [](std::uint32_t va, void* o, std::size_t n) { return read_bytes(va, o, n); };
    if (!nm::read_arrays(reader, arrays, why_arrays)) { out_fmt("arrays: %s", why_arrays.c_str()); finish(nm::kRefused, nm::kGuardMismatch); return false; }
    nm::digests(arrays, j.r.digest_index, j.r.digest_raw);
    out_fmt("request %s kind %u rows %u map %s digest_index %s digest_raw %s", stem.c_str(), j.q.h.kind, j.q.h.rows,
            loaded.c_str(), hex(j.r.digest_index).c_str(), hex(j.r.digest_raw).c_str());
    if (j.q.h.kind == nm::kDump) {
        for (const auto& a : arrays) {
            const std::string path = g_data + stem + "." + std::to_string(g_port) + "." + a.spec->name + ".bin";
            if (!write_file(path, a.bytes)) { finish(nm::kRefused, nm::kIo); return false; }
            nm::put_dump_row(j.payload, a); ++j.rows_out;
        }
        finish(nm::kComplete, nm::kNone);
        return false;
    }
    if (j.q.h.kind == nm::kCode) {
        std::string why_c;
        if (!run_code(j, why_c)) {
            out_fmt("request %s code: %s", stem.c_str(), why_c.c_str());
            finish(nm::kRefused, why_c.find("cap") != std::string::npos ? nm::kOverCap : nm::kIo); return false;
        }
        finish(nm::kComplete, nm::kNone);
        return false;
    }
    if (j.q.h.kind == nm::kChain) {
        // The CHAIN job is active from now so step_job meets the first frame at or after the window's
        // start; if read after it, the row would miss the start of the test schedule.
        j.chain_ent = j.q.h.params[3] & nm::kClientMask;
        if (level_time() > std::int32_t(j.q.h.params[1])) {
            out_fmt("request %s chain refused: read at level time %d, after its start %u", stem.c_str(), level_time(), j.q.h.params[1]);
            finish(nm::kRefused, nm::kBadRow); return false;
        }
        out_fmt("request %s chain: entity %u, hooks in at level time %u, out at %u (now %d)", stem.c_str(), j.chain_ent,
                j.q.h.params[1], j.q.h.params[2], level_time());
        j.active = true;
        return false;
    }
    if (j.q.h.kind == nm::kMove) {
        std::string why_t;
        j.flags = j.q.h.params[3] & nm::kFlagMask;
        int pin = -1;   // -1 live; 0 taken, 1 waiting, 2 refused (load_template)
        if (j.flags & nm::kFlagPinned) {
            pin = load_template(stem, j.t, why_t);
            if (pin == 2) { out_fmt("request %s refused: %s", stem.c_str(), why_t.c_str()); finish(nm::kRefused, nm::kNoTemplate); return false; }
        }
        if (pin == 1 || (pin < 0 && !take_template(static_cast<int>(j.q.h.params[3] & nm::kClientMask), j.t, why_t))) {
            const std::int32_t now = level_time();
            const auto it = g_waiting.emplace(stem, now).first;
            const bool air = why_t == "template is in the air";
            if (!air) g_air_since.erase(stem);
            const auto at = air ? g_air_since.emplace(stem, now).first : g_air_since.end();
            const bool landed_in_time = !air || now - at->second < kAirborneWaitMs;
            if (now - it->second < kTemplateWaitMs && landed_in_time) {
                if (it->second == now || (now - it->second) % 10000 < 1000 || (air && at->second == now))
                    out_fmt("request %s waits for its template: %s", stem.c_str(), why_t.c_str());
                j = Job();
                return true;
            }
            if (air && !landed_in_time) out_fmt("template: %s for %d ms (the airborne bound %d ms), after %d ms of waiting",
                                                why_t.c_str(), now - at->second, kAirborneWaitMs, now - it->second);
            else out_fmt("template: %s, after %d ms", why_t.c_str(), now - it->second);
            finish(nm::kRefused, nm::kNoTemplate); return false;
        }
        g_waiting.erase(stem); g_air_since.erase(stem);
        if (j.flags & nm::kFlagCapture) capture_template(j);
        out_fmt("request %s speed now %d, template copied %d", stem.c_str(), speed_now(), nm::geti32(&j.t.ps[nm::ps::speed]));
        j.r.template_client = j.t.client; j.r.template_weapon = nm::get32(&j.t.ps[nm::ps::hand_word]);
        j.r.template_gravity = nm::geti32(&j.t.ps[nm::ps::gravity]); j.r.template_speed = nm::geti32(&j.t.ps[nm::ps::speed]);
        j.r.template_perks0 = nm::get32(&j.t.ps[nm::ps::perks0]); j.r.template_perks1 = nm::get32(&j.t.ps[nm::ps::perks1]);
        if (std::uint64_t(j.q.h.params[1]) + j.q.h.params[2] > nm::kPsCopy) { finish(nm::kRefused, nm::kBadRow); return false; }
        for (const auto& m : j.q.move)
            for (const auto& o : m.overrides)
                if (std::size_t(o.offset) + o.bytes.size() > nm::kPsCopy) { finish(nm::kRefused, nm::kBadRow); return false; }
    }
    if (j.q.h.kind == nm::kTrace) {
        j.payload.reserve(std::size_t(j.q.h.rows) * nm::kTraceR);
        j.flags = j.q.h.params[3];
        if (j.flags & nm::kTraceZones) dump_zones(j);
    }
    j.active = true;
    return false;
}

// What 0x4f93d7 writes to ps+0x5c in this process: the file's 190, or, behind
// Plutonium's stub, [[slot]+0xc], the int dvar's current value.
std::int32_t speed_now() {
    if (!g_speed_dvar_slot) return 190;
    std::uint32_t dvar = 0; std::int32_t value = 0;
    if (!read_bytes(g_speed_dvar_slot, &dvar, 4) || !dvar || !read_bytes(dvar + 0xC, &value, 4)) return 190;
    return value;
}

// The fault record (navmeasure_fault.hpp), printed as inputs.
void log_fault() {
    const nm::ReadFn reader = [](std::uint32_t va, void* o, std::size_t n) { return read_bytes(va, o, n); };
    for (const auto& line : nm::fault_lines(reader)) out_line(line);
}

// One TRACE row. False stops the request.
bool trace_row(Job& j) {
    g_stage = "trace: row";
    const nm::TraceRow& t = j.q.trace[j.row];
    float b[6]; nm::bounds24(t, b);
    alignas(4) unsigned char raw[44] = {};
    const bool called = call_trace(raw, t.start, t.end, b, t.pass, static_cast<int>(t.mask));
    const bool ok = called && nm::raw_ok(raw);
    nm::put_trace_row(j.payload, t, ok ? 0 : 1, raw);
    ++j.rows_out; ++j.row;
    if (!called) { g_latched_off = true; out_fmt("trace exception at row %u: latched off", t.row_id); log_fault(); return false; }
    return true;
}

void move_begin_row(Job& j) {
    g_stage = "move: begin row";
    const nm::MoveRow& m = j.q.move[j.row];
    j.work = j.t.ps;
    unsigned char* s = j.work.data();
    auto putf = [&](std::uint32_t off, const float* v) { std::memcpy(s + off, v, 12); };
    putf(nm::ps::origin, m.origin); putf(nm::ps::velocity, m.velocity); putf(nm::ps::view, m.view);
    std::memcpy(s + nm::ps::pm_flags, &m.pm_flags, 4);
    std::uint32_t stance = nm::get32(s + nm::ps::stance); stance = (stance & ~0xCu) | m.stance_bits;
    std::memcpy(s + nm::ps::stance, &stance, 4);
    std::memcpy(s + nm::ps::ground, &m.ground, 4);
    const std::uint32_t perks = (nm::get32(s + nm::ps::perks1) & ~m.perks_clear) | m.perks_set;
    std::memcpy(s + nm::ps::perks1, &perks, 4);
    for (const auto& o : m.overrides) std::memcpy(s + o.offset, o.bytes.data(), o.bytes.size());
    j.time = j.t.t0;
    std::memcpy(s + nm::ps::command_time, &j.time, 4);
    std::memcpy(j.oldcmd, j.t.oldcmd, sizeof(j.oldcmd));
    j.steps.clear(); j.command = 0;
    if (j.flags & nm::kFlagChangedMap) j.row_start = j.work;   // after the row's own writes, before any command
}

// One command of the MOVE row in flight. False stops the request.
bool move_command(Job& j) {
    g_stage = "move: build the command";
    if (j.row >= j.q.move.size() || j.command >= j.q.move[j.row].commands.size()) {
        g_latched_off = true;
        out_fmt("move cursor out of range: row %zu of %zu, command %zu: latched off", j.row, j.q.move.size(), j.command);
        return false;
    }
    const nm::MoveRow& m = j.q.move[j.row];
    const nm::Command& c = m.commands[j.command];
    unsigned char* s = j.work.data();
    unsigned char cmd[nm::kCmdSize]; std::memcpy(cmd, j.t.cmd, sizeof(cmd));
    j.time += c.msec;
    std::memcpy(cmd + nm::cmd::server_time, &j.time, 4);
    std::memcpy(cmd + nm::cmd::buttons, &c.buttons, 4);
    for (int i = 0; i < 3; ++i) {
        const std::int32_t a = nm::angle_to_cmd(c.view[i], nm::getf(s + nm::ps::delta_angles + 4 * i));
        std::memcpy(cmd + nm::cmd::angles + 4 * i, &a, 4);
    }
    cmd[nm::cmd::forward] = static_cast<unsigned char>(c.forward); cmd[nm::cmd::right] = static_cast<unsigned char>(c.right);
    // What ClientThink does to the state before its call (0x4f93d7..0x4f93e6), with this
    // row's clock in place of the level's.
    const std::int32_t speed = speed_now(); std::memcpy(s + nm::ps::speed, &speed, 4);
    if (j.time > nm::geti32(s + nm::ps::flag_time_b) + nm::geti32(s + nm::ps::flag_time_a)) {
        std::uint32_t f = nm::get32(s + nm::ps::pm_flags) & ~0x8000u; std::memcpy(s + nm::ps::pm_flags, &f, 4);
    }
    alignas(8) unsigned char pm[nm::kPmoveSize] = {};
    const std::uint32_t psp = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(s));
    std::memcpy(pm + 0x00, &psp, 4);
    std::memcpy(pm + 0x04, cmd, sizeof(cmd));
    std::memcpy(pm + 0x30, j.oldcmd, sizeof(j.oldcmd));
    const std::uint32_t mask = nm::geti32(s + nm::ps::pm_type) < 8 ? 0x2810011u : 0x810011u;
    std::memcpy(pm + 0x5C, &mask, 4);
    std::memcpy(pm + 0x124, j.t.ent58, 8);
    pm[0x134] = 1;
    const std::uint32_t seq = nm::get32(s + nm::ps::event_seq);
    const nm::ReadFn rd = [](std::uint32_t va, void* o, std::size_t n) { return read_bytes(va, o, n); };
    const nm::WriteFn wr = [](std::uint32_t va, const void* src, std::size_t n) { return write_bytes(va, src, n); };
    j.bgs.va = kBgs; j.bgs.n = kBgsEnd - kBgs;
    j.client.va = j.t.client_ptr; j.client.n = nm::kPsCopy;
    j.ent.va = j.t.ent_ptr; j.ent.n = kGEntityStride;
    g_stage = "move: find the TLS slot";
    const std::uint32_t slot = tls_slot4();
    g_stage = "move: run_around (snapshot, call, undo, compare)";
    // A pinned BG region is put in place inside the call, after run_around's snapshot, so its restore undoes
    // it with Pmove's own writes.
    const bool pin_bgs = (j.flags & nm::kFlagPinBgs) && j.t.bgs.size() == j.bgs.n;
    const std::uint16_t cw0 = fpu_cw(); const std::uint32_t mx0 = sse_csr();
    const nm::Around a = slot ? nm::run_around(rd, wr, j.bgs, j.client, j.ent, slot, kBgs, [&] {
                                    if (pin_bgs && !write_bytes(kBgs, j.t.bgs.data(), j.t.bgs.size())) return false;
                                    return call_pmove(pm); })
                              : nm::Around{};
    const std::uint16_t cw1 = fpu_cw(); const std::uint32_t mx1 = sse_csr();
    // MXCSR's low six bits are sticky exception flags, not control: a call "differs" when the x87 word or MXCSR's
    // control bits (0xFFC0) are not the first call's; the flags any call left are collected apart
    if (!j.env_have) { j.env_have = true; j.cw_before = cw0; j.cw_after = cw1; j.mx_before = mx0; j.mx_after = mx1; }
    else if (cw0 != j.cw_before || cw1 != j.cw_before || ((mx0 ^ j.mx_before) & 0xFFC0u) || ((mx1 ^ j.mx_before) & 0xFFC0u)) ++j.env_differ;
    j.mx_flags |= (mx0 | mx1) & 0x3Fu;
    ++j.env_calls;
    ++j.cmds;
    if (a.bgs_changed) { ++j.cmds_wrote_bgs; j.bgs_total += a.bgs_changed; j.bgs_max = std::max(j.bgs_max, a.bgs_changed); }
    if (!slot || !a.snap_ok || !a.slot_set || !a.restored || !a.slot_restored || a.client_changed || a.ent_changed) {
        g_latched_off = true;
        out_fmt("isolation FAILED at row %u command %zu: slot 0x%08x snap %d set %d called %d bgs changed %zu (first +0x%zx) "
                "restored %d slot restored %d live client changed %zu (first +0x%zx) entity changed %zu (first +0x%zx): latched off",
                m.row_id, j.command, slot, a.snap_ok, a.slot_set, a.called, a.bgs_changed, a.bgs_first, a.restored,
                a.slot_restored, a.client_changed, a.client_first, a.ent_changed, a.ent_first);
        if (!a.called) log_fault();
        return false;
    }
    g_stage = "move: after run_around";
    const bool called = a.called;
    const std::uint32_t touch = nm::get32(pm + 0x60);
    if (called) {
        nm::put_step(j.steps, s, seq, static_cast<std::uint16_t>(touch > 0xFFFF ? 0xFFFF : touch), j.q.h.params[1], j.q.h.params[2]);
        if (j.flags & nm::kFlagPmoveBlock) nm::putbytes(j.steps, pm, nm::kPmoveSize);   // its first dword is the copy's address
    }
    std::memcpy(j.oldcmd, cmd, sizeof(cmd));
    ++j.command;
    const std::size_t ordinal = j.command;   // this command's number in its row, before a row end resets it
    const bool row_done = !called || j.command == m.commands.size();
    if (row_done) {
        const std::size_t step_size = nm::kMoveStep + j.q.h.params[2] + ((j.flags & nm::kFlagPmoveBlock) ? nm::kPmoveSize : 0);
        const std::uint16_t nsteps = static_cast<std::uint16_t>(j.steps.size() / step_size);
        nm::put32(j.payload, m.row_id); nm::put32(j.payload, called ? 0 : 1);
        nm::put16(j.payload, nsteps); nm::put16(j.payload, static_cast<std::uint16_t>(j.q.h.params[2]));
        nm::putbytes(j.payload, j.steps.data(), j.steps.size());
        if (j.flags & nm::kFlagChangedMap) nm::put_changed_map(j.payload, j.row_start.data(), j.work.data());
        ++j.rows_out; ++j.row;
        j.command = 0;   // reset command index for the next row (otherwise row 2 reads past its commands)
    }
    if (!called) {
        g_latched_off = true;
        out_fmt("pmove exception at row %u command %zu: latched off", m.row_id, ordinal);
        out_fmt("fault pointers: pm 0x%08x copy 0x%08x live client 0x%08x", unsigned(reinterpret_cast<std::uintptr_t>(pm)),
                unsigned(reinterpret_cast<std::uintptr_t>(s)), j.t.client_ptr);
        log_fault();
        return false;
    }
    return true;
}

// ENTS record: {frame, first row, level time, [0x2108208], unreadable 4 KiB chunks,
// the four sizes} then S1, S2 and S3, each read in 4 KiB chunks; an unreadable chunk is zeros and counted, never fatal.
// Then S5, the bodies (version 2): for entity n < 18, the client pointer the S3 COPY holds at +0x158 (no second read of
// the entity, so the pointer and S3 cannot disagree) and that client's playerState head; no client is a zero slot, a
// client that cannot be read is a zero head and counted.
constexpr std::uint32_t kEntsChunk = 4096;
void take_ents(Job& j) {
    std::vector<unsigned char>& b = j.ents;
    std::uint32_t gent = 0, bad = 0;
    if (!read_bytes(nm::kEntsGentPtr, &gent, 4)) { gent = 0; ++bad; }
    b.reserve(b.size() + nm::kEntsRecordHead + nm::kEntsSectorsSize + nm::kEntsLinksSize + nm::kEntsGentSize + nm::kEntsClientsSize);
    nm::put32(b, j.frames); nm::put32(b, std::uint32_t(j.row)); nm::put32(b, std::uint32_t(level_time())); nm::put32(b, gent);
    const std::size_t bad_at = b.size();
    nm::put32(b, 0); nm::put32(b, nm::kEntsSectorsSize); nm::put32(b, nm::kEntsLinksSize); nm::put32(b, nm::kEntsGentSize);
    nm::put32(b, nm::kEntsClientsSize);
    auto take = [&](std::uint32_t va, std::uint32_t size) {
        const std::size_t at = b.size(); b.resize(at + size);
        for (std::uint32_t off = 0; off < size; off += kEntsChunk) {
            const std::uint32_t n = std::min<std::uint32_t>(kEntsChunk, size - off);
            if (!va || !read_bytes(va + off, b.data() + at + off, n)) { std::memset(b.data() + at + off, 0, n); ++bad; }
        }
    };
    take(nm::kEntsSectors, nm::kEntsSectorsSize); take(nm::kEntsLinks, nm::kEntsLinksSize);
    const std::size_t s3_at = b.size();
    take(gent, nm::kEntsGentSize);
    for (std::uint32_t n = 0; n < nm::kEntsClients; ++n) {
        std::uint32_t cp = 0;
        std::memcpy(&cp, b.data() + s3_at + n * 0x274u + nm::kEntsClientPtr, 4);
        nm::put32(b, cp);
        const std::size_t at = b.size(); b.resize(at + nm::kEntsPsHead);
        if (!cp || !read_bytes(cp, b.data() + at, nm::kEntsPsHead)) { std::memset(b.data() + at, 0, nm::kEntsPsHead); if (cp) ++bad; }
    }
    std::memcpy(b.data() + bad_at, &bad, 4);
    ++j.ents_records; j.ents_bad += bad; j.ents_gent = gent;
}
// <stem>.ents.bin: "NME1", version 2, pid, port, records, the request's sha256 (52 B); the records; the sha256 of all before.
void write_ents(Job& j) {
    std::vector<unsigned char> f = {'N', 'M', 'E', '1'};
    nm::put32(f, nm::kEntsVersion); nm::put32(f, GetCurrentProcessId()); nm::put32(f, std::uint32_t(g_port)); nm::put32(f, j.ents_records);
    nm::putbytes(f, j.q.request_sha.data(), 32);
    f.insert(f.end(), j.ents.begin(), j.ents.end());
    j.ents.clear(); j.ents.shrink_to_fit();
    const nm::Digest d = nm::Sha256::of(f.data(), f.size());
    nm::putbytes(f, d.data(), 32);
    const std::string name = j.stem + ".ents.bin";
    const bool ok = write_file(g_data + name, f);
    out_fmt("request %s ents %s %s records %u bytes %zu unreadable_chunks %u g_entities 0x%08x%s sha %s", j.stem.c_str(),
            ok ? "written" : "NOT written", name.c_str(), j.ents_records, f.size(), j.ents_bad, j.ents_gent,
            j.ents_gent == nm::kEntsGentFixed ? "" : " (not the linker's 0x01a66e28)", ok ? hex(d).c_str() : "-");
}

void chain_step(Job& j);   // CHAIN frame handler, below
void step_job() {
    Job& j = g_job;
    const long long t0 = now_us();
    ++j.frames;
    if (j.q.h.kind == nm::kChain) { chain_step(j); return; }
    const std::size_t rows = j.q.h.kind == nm::kTrace ? j.q.trace.size() : j.q.move.size();
    bool ok = true, snapped = false;
    if (j.q.h.kind == nm::kTrace && (j.flags & nm::kTraceEnts) && j.row < rows) {
        // Capture the entity state these rows will trace against, in their own frame, with no engine code
        // between the snapshot and the rows; past the cap the rows stop rather than run without one. The rows' budget
        // starts after the snapshot, and a frame that took one runs at least one row, so no record is empty.
        if (j.ents_records >= nm::kEntsRecordCap) { finish(nm::kCancelled, nm::kOverCap); return; }
        take_ents(j);
        snapped = true;
    }
    const long long t_rows = now_us();
    while (ok && j.row < rows && (snapped || now_us() - t_rows < j.budget_us)) {
        snapped = false;
        if (j.q.h.kind == nm::kTrace) ok = trace_row(j);
        else { if (j.command == 0) move_begin_row(j); ok = move_command(j); }
    }
    const long long spent = now_us() - t0;
    j.max_frame_us = std::max<std::uint32_t>(j.max_frame_us, static_cast<std::uint32_t>(spent));
    if (!ok) finish(nm::kCancelled, nm::kException);
    else if (j.row == rows) finish(nm::kComplete, nm::kNone);
}

void scan() {
    WIN32_FIND_DATAA fd; std::vector<std::string> stems;
    HANDLE h = FindFirstFileA((g_data + "*.nmq").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        std::string n(fd.cFileName);
        if (n.size() > 4 && n.size() <= 68 && n.compare(n.size() - 4, 4, ".nmq") == 0) stems.push_back(n.substr(0, n.size() - 4));
    } while (FindNextFileA(h, &fd));
    FindClose(h);
    std::sort(stems.begin(), stems.end());
    for (const auto& s : stems) {
        if (g_done.count(s)) continue;
        bool safe = !s.empty();
        for (char c : s) safe = safe && ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.');
        if (!safe) { g_done.insert(s); out_fmt("request name refused: [%s]", s.c_str()); continue; }
        if (exists(g_data + s + "." + std::to_string(g_port) + ".nmr")) { g_done.insert(s); continue; }
        if (start(s)) continue;   // waiting: look at the next request
        return;   // one request started per frame
    }
}

void frame_body();
// Nothing may throw into Plutonium: a failed allocation refuses the request in flight
// (or, if even that fails, latches the DLL off) and the server goes on.
void frame_cpp() {
    try { frame_body(); }
    catch (const std::bad_alloc&) {
        out_line("out of memory in a frame");
        try { if (g_job.active || !g_job.stem.empty()) finish(nm::kRefused, nm::kOverCap); }
        catch (...) { g_job = Job(); }
        g_latched_off = true; out_line("latched off after an allocation failure");
    }
}
// Every other exception (a C++ throw is code 0xe06d7363 under /EHa) is recorded with
// navmeasure_fault.hpp's filter, so the log says what and where.
int frame_seh() {
    __try { frame_cpp(); return 0; }
    __except (nm::fault_filter(GetExceptionInformation())) { return 1; }
}
void PLUTONIUM_CALLBACK cb_frame() {
    nm::g_fault.have = false; nm::g_fault_count = 0;
    if (!frame_seh()) return;
    g_latched_off = true;
    out_fmt("exception in a frame at stage %s: latched off", g_stage);
    log_fault();
    try { if (g_job.active) finish(nm::kCancelled, nm::kException); } catch (...) { g_job = Job(); }
}
// The request in flight measured a world that is gone: run it again on the next level,
// unless it has been re-queued kRequeueCap times already, when it ends CANCELLED.
void level_changed() {
    if (!g_job.active) return;
    if (g_job.q.h.kind == nm::kChain && g_job.chain_in) {   // its window was in the level that ended: hooks out, never re-run
        const bool back = chain::remove();
        out_fmt("request %s chain cut off by a level change: hooks %s", g_job.stem.c_str(), back ? "out" : "NOT ALL RESTORED");
        finish(nm::kCancelled, nm::kMapChange);
        return;
    }
    // A CHAIN still waiting for its window (no hook in, nothing recorded) falls through: dropped unwritten and read again
    // on the next level, as a TRACE is (for example across an initial map reload).
    const std::string stem = g_job.stem;
    const int n = ++g_requeued[stem];
    if (n > kRequeueCap) { out_fmt("request %s cut off by a level change %d times: CANCELLED", stem.c_str(), n); finish(nm::kCancelled, nm::kMapChange); return; }
    out_fmt("request %s cut off by a level change after %u rows: dropped unwritten, runs again on the next level (%d of %d)",
            stem.c_str(), g_job.rows_out, n, kRequeueCap);
    g_waiting.erase(stem);
    g_job = Job();
}
void chain_finish(Job& j, bool removed);   // CHAIN completion handler, below
void frame_body() {
    if (g_ready && g_latched_off && g_job.active && g_job.q.h.kind == nm::kChain && chain::g.fault) {
        g_job.chain_at_out = level_time();   // the recorder's fault restored the sites and latched: write what it has
        chain_finish(g_job, chain::remove());
        return;
    }
    if (!g_ready || g_latched_off) return;
    const DWORD tid = GetCurrentThreadId();
    if (!g_thread) { g_thread = tid; out_fmt("frame thread %lu", tid); }
    if (tid != g_thread) { g_latched_off = true; out_fmt("frame on thread %lu, not %lu: latched off", tid, g_thread); return; }
    const std::int32_t lt = level_time();
    if (lt < g_last_level) {   // a new level: the old request's world is gone
        out_fmt("level time went back %d -> %d", g_last_level, lt);
        level_changed();
    }
    g_last_level = lt; ++g_frames;
    if (g_job.active) { step_job(); return; }
    if (g_frames % 20 == 1 && lt >= kStartAfterMs) scan();
}
void PLUTONIUM_CALLBACK cb_shutdown(int) { level_changed(); }

bool file_sha(const std::string& path, nm::Digest& d) {
    std::vector<unsigned char> b;
    if (!read_file(path, b, 64u * 1024 * 1024)) return false;
    d = nm::Sha256::of(b.data(), b.size()); return true;
}

// CHAIN job driver around the ClientThink hooks (navmeasure_chain.hpp, included above)

// The sites the hooks go in at: DB3's, or the fake engine's copy of their bytes.
const chain::Site* g_chain_sites = chain::kDb3Sites;
std::uint32_t g_chain_refuse_at = 0;   // the fake engine only (chainjobfault): refuse the entity read at that named piece
// Room for one row's records: about 600 KB a frame at 17 pieces (a FRAME of ~52 KB, 17 STEP + RETURN of ~30 KB), with
// four frames to spare; at most 96 MiB in a 32-bit server.
std::size_t chain_room(std::uint32_t window_ms) {
    return std::min<std::size_t>(96u * 1024u * 1024u, (std::size_t(window_ms) / 50 + 4) * 600u * 1024u);
}
// The row's end: the records to <stem>.<port>.chain.bin (through .tmp and a rename), the one result row with the
// file's size and sha256, then finish. COMPLETE when the hooks came out with every site restored, no fault and nothing
// dropped; otherwise CANCELLED (a fault or a site not restored: kException; a full buffer: kOverCap).
void chain_finish(Job& j, bool removed) {
    const auto& g = chain::g;
    const std::string path = g_data + j.stem + "." + std::to_string(g_port) + ".chain.bin";
    const std::string bpath = g_data + j.stem + "." + std::to_string(g_port) + ".body.bin";
    const bool wrote = write_file(path, g.buf) && write_file(bpath, j.chain_body);
    const nm::Digest d = nm::Sha256::of(g.buf.data(), g.buf.size());
    const nm::Digest bd = nm::Sha256::of(j.chain_body.data(), j.chain_body.size());
    nm::put32(j.payload, j.chain_ent); nm::puti32(j.payload, std::int32_t(j.q.h.params[1]));
    nm::puti32(j.payload, std::int32_t(j.q.h.params[2]));
    nm::puti32(j.payload, j.chain_at_in); nm::puti32(j.payload, j.chain_at_out);
    nm::put32(j.payload, g.frame); nm::put32(j.payload, g.entries); nm::put32(j.payload, g.steps); nm::put32(j.payload, g.returns);
    nm::put32(j.payload, g.others); nm::put32(j.payload, g.opens); nm::put32(j.payload, g.dropped); nm::put32(j.payload, g.unreadable);
    nm::put32(j.payload, g.fault ? 1 : 0); nm::put32(j.payload, removed ? 1 : 0); nm::put32(j.payload, std::uint32_t(g.buf.size()));
    nm::putbytes(j.payload, d.data(), d.size());
    nm::put32(j.payload, j.chain_bodies); nm::putbytes(j.payload, bd.data(), bd.size());
    j.rows_out = 1;
    out_fmt("request %s chain: %s %s (%zu bytes, sha256 %s); frames %u steps %u returns %u open %u others %u dropped %u unreadable %u; "
            "%u BODY (%s)", j.stem.c_str(), path.c_str(), wrote ? "written" : "NOT WRITTEN", g.buf.size(), hex(d).c_str(), g.frame,
            g.steps, g.returns, g.opens, g.others, g.dropped, g.unreadable, j.chain_bodies,
            (j.q.h.params[3] & nm::kChainNoHooks) ? "the twin arm: no hooks" : "hooks in");
    const bool ok = wrote && removed && !g.fault && !g.dropped;
    finish(ok ? nm::kComplete : nm::kCancelled,
           ok ? nm::kNone : (g.fault || !removed) ? nm::kException : g.dropped ? nm::kOverCap : nm::kIo);
    chain::g.buf.clear(); chain::g.buf.shrink_to_fit();
    j.chain_body.clear(); j.chain_body.shrink_to_fit();
}
// One BODY, at a frame callback (outside ClientThink): the same read in both arms, so the twin's comparison is fair.
void chain_take_body(Job& j) {
    if (j.chain_bodies >= nm::kChainWindowCap / 50 + 2) return;   // reserved at the start: never grown past it
    const std::uint32_t ent = kGEntities + j.chain_ent * kGEntityStride;
    std::uint32_t client = 0;
    const std::size_t at = j.chain_body.size();
    j.chain_body.resize(at + nm::kChainBody);
    unsigned char* b = j.chain_body.data() + at;
    const std::int32_t lt = level_time();
    const bool ok = read_bytes(ent + kEntClient, &client, 4) && client && read_bytes(client, b + 12, nm::kChainBodyHead);
    if (!ok) std::memset(b + 12, 0, nm::kChainBodyHead);
    const std::uint32_t one = ok ? 1 : 0;
    std::memcpy(b, &lt, 4); std::memcpy(b + 4, &one, 4); std::memcpy(b + 8, &client, 4);
    ++j.chain_bodies;
}
// One frame of a CHAIN row. Before its start: nothing. At the first frame at or after it: capture the
// entity (when asked), then install the hooks. While in: nothing (the hooks record). At or after its end: remove and write.
void chain_step(Job& j) {
    const std::int32_t lt = level_time();
    if (!j.chain_in) {
        if (lt < std::int32_t(j.q.h.params[1])) return;
        if (j.q.h.params[3] & nm::kChainCapture) {
            std::string why;
            if (!take_template(int(j.chain_ent), j.t, why, false)) {
                out_fmt("request %s chain: no capture of entity %u: %s", j.stem.c_str(), j.chain_ent, why.c_str());
                finish(nm::kRefused, nm::kNoTemplate); return;
            }
            j.flags = nm::kFlagCapture | nm::kFlagDataDump | ((j.q.h.params[3] & nm::kChainZones) ? nm::kFlagZoneDump : 0);
            capture_template(j);
            j.r.template_client = j.t.client;
        }
        std::string why;
        try {
            j.chain_body.reserve(std::size_t(nm::kChainWindowCap / 50 + 2) * nm::kChainBody);
            if (j.q.h.params[3] & nm::kChainNoHooks) chain::g = chain::State();   // the twin: no hook, empty records
            else why = chain::install(g_chain_sites, j.chain_ent, chain_room(j.q.h.params[2] - j.q.h.params[1]), g_chain_refuse_at);
        }
        catch (const std::bad_alloc&) { why = "no room for the records"; }
        if (!why.empty()) {
            out_fmt("request %s chain: hooks not installed: %s", j.stem.c_str(), why.c_str());
            finish(nm::kRefused, why.find("differs") != std::string::npos ? nm::kGuardMismatch : nm::kIo); return;
        }
        j.chain_in = true; j.chain_at_in = lt;
        chain_take_body(j);
        return;
    }
    chain_take_body(j);
    if (lt >= std::int32_t(j.q.h.params[2])) {
        j.chain_at_out = lt;
        chain_finish(j, chain::remove());
    }
}

#ifndef NAVMEASURE_FAKE_ENGINE
class navmeasure_plugin final : public plutonium::sdk::plugin {
public:
#ifdef BWMAPCAP_STANDALONE
    const char* plugin_name() override { return "bwmapcap"; }
#else
    const char* plugin_name() override { return "navmeasure"; }
#endif
    bool is_game_supported(plutonium::sdk::game game) override { return game == plutonium::sdk::game::iw5; }

    void on_startup(plutonium::sdk::iinterface* iface, plutonium::sdk::game) override {
        g_iface = iface;
        QueryPerformanceFrequency(&g_qpf);
        g_dir = dll_dir(); g_port = net_port();
#ifdef BWMAPCAP_STANDALONE
        const std::string sw = g_dir + "bwmapcap.on." + std::to_string(g_port);
#else
        const std::string sw = g_dir + "navmeasure.on." + std::to_string(g_port);
#endif
        if (g_dir.empty() || !g_port || !exists(sw)) {
            log_info("NOT ARMED: no switch file [" + (g_dir.empty() ? std::string("<path unavailable>") : sw) + "]; nothing read or written");
            return;
        }
        char name[MAX_PATH];
#ifdef BWMAPCAP_STANDALONE
        std::snprintf(name, sizeof(name), "%sbwmapcap_%u.log", g_dir.c_str(), unsigned(GetCurrentProcessId()));
#else
        std::snprintf(name, sizeof(name), "%snavmeasure_%u.log", g_dir.c_str(), unsigned(GetCurrentProcessId()));
#endif
        g_out = CreateFileA(name, GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        const auto base = reinterpret_cast<std::uintptr_t>(GetModuleHandleA(nullptr));
#ifdef BWMAPCAP_STANDALONE
        out_fmt("# bwmapcap pid %u port %d base 0x%08x format %u", unsigned(GetCurrentProcessId()), g_port, unsigned(base), unsigned(nm::kVersion));
#else
        out_fmt("# navmeasure pid %u port %d base 0x%08x format %u", unsigned(GetCurrentProcessId()), g_port, unsigned(base), unsigned(nm::kVersion));
#endif
        const std::string dedicated = dedicated_evidence();
        if (dedicated.empty()) {
            log_info("NOT ARMED: not started as a dedicated server; switch file [" + sw + "]");
            out_line("state notarmed notdedicated");
            return;
        }
        if (g_out == INVALID_HANDLE_VALUE) { log_info(std::string("NOT READY: cannot open [") + name + "]"); return; }
        char self[MAX_PATH] = {};
        const DWORD n = GetModuleFileNameA(g_module, self, MAX_PATH);
        const std::string root = g_dir.size() > 1 ? g_dir.substr(0, g_dir.find_last_of("\\/", g_dir.size() - 2) + 1) : "";
        std::string engine = root + "games\\iw5mp.exe";
#ifdef BWMAPCAP_STANDALONE
        if (!exists(engine)) {
            char exe_path[MAX_PATH] = {};
            const DWORD en = GetModuleFileNameA(nullptr, exe_path, MAX_PATH);
            if (en && en < MAX_PATH) engine.assign(exe_path, en);
        }
#endif
        const bool dll_hashed = n && n < MAX_PATH && file_sha(self, g_dll_sha);
        const bool engine_hashed = file_sha(engine, g_engine_sha);
        g_engine_path = engine;
        out_fmt("dll %s sha256 %s", self, hex(g_dll_sha).c_str());
        out_fmt("engine %s sha256 %s", engine.c_str(), hex(g_engine_sha).c_str());
        std::string why;
        if (!dll_hashed || !engine_hashed || hex(g_engine_sha) != std::string(iw::kEngineSha)) why = "the disk engine is not DB3";
        else if (base != iw::kBase) why = "image relocated";
        else guards_pass(why);
        if (!why.empty()) {
            log_info("NOT READY: " + why + "; nothing will be called");
            out_line("state notready " + why);
            return;
        }
#ifdef BWMAPCAP_STANDALONE
        g_data = g_dir + "bwmapcap\\";
#else
        g_data = g_dir + "navmeasure\\";
#endif
        g_ready = true;
        out_line("state ready");
        out_fmt("speed site 0x4f93d7: %s, value now %d", g_speed_dvar_slot ? "Plutonium's dvar stub" : "the file's 190", speed_now());
        log_info("READY -- every engine window matches; requests from [" + g_data + "*.nmq], switch [" + sw + "], " + dedicated);
        iface->callbacks()->on_game_shutdown(cb_shutdown);
        iface->scheduler()->on_frame(cb_frame, plutonium::sdk::interfaces::scheduler::game);
    }

    void on_shutdown() override {
        if (g_job.active && g_job.q.h.kind == nm::kChain) chain::remove();
        if (g_job.active) finish(nm::kCancelled, nm::kMapChange);
        out_fmt("shutdown frames %llu requests %zu", static_cast<unsigned long long>(g_frames), g_done.size());
        if (g_out != INVALID_HANDLE_VALUE) { CloseHandle(g_out); g_out = INVALID_HANDLE_VALUE; }
        g_ready = false; g_iface = nullptr;
    }
};

navmeasure_plugin g_plugin;
#else
// ------------------------------------------------------------------ the fake engine's driver
bool all_answered() {
    WIN32_FIND_DATAA fd; HANDLE h = FindFirstFileA((g_data + "*.nmq").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return true;
    bool all = true;
    do {
        std::string n(fd.cFileName); n = n.substr(0, n.size() - 4);
        all = all && exists(g_data + n + "." + std::to_string(g_port) + ".nmr");
    } while (FindNextFileA(h, &fd));
    FindClose(h);
    return all;
}
// navmeasure_enginetest DIR IMAGE SCENARIO [N]: DIR holds navmeasure/*.nmq; IMAGE is "va path"
// and "zero lo hi" lines; SCENARIO: plain, ready N (the template connects at frame N),
// fault N / clientwrite N (at the Nth Pmove), levelchange N (once, at frame N), levelchanges N
// (every N frames), airafter N (the template in the air for N frames from the frame the first part finishes).
// ------------------------------------------------------------------ the chain hooks on the fake engine
// navmeasure_enginetest DIR - chain | chainguard | chainfault [N]: a fake ClientThink carrying DB3's bytes at the three
// sites, with the stack shape the hooks rely on, called as the tick fix calls it (17 pieces a frame, the last at the
// frame's own time) for a named bot (entity 5) and once a frame for another client (entity 7). The recorder reads only
// real, page-checked memory, so the DB3 addresses it reads are this process's own memory, allocated at those
// addresses. Writes DIR/chain.bin (the records) and prints one summary line.
//   chain       hooks in for frames 2..7; frame 4's third piece takes the fake intermission exit (no RETURN: the next
//               ENTRY writes OPEN); the anim record's page is unreadable during frame 5 (its FRAME counts 1); a frame
//               after the removal adds nothing
//   chainguard  one byte of the STEP site differs: the install is refused and nothing is patched
//   chainfault  the entity read is refused at named piece N (default 20): the fault restores all three sites at once
//               and latches off; the fake think goes on being called and nothing more is recorded
namespace fakechain {
struct Fixed { std::uint32_t va, size; };
const Fixed kFixed[] = {{0x01A30000, 0x10000}, {0x01A60000, 0x10000}, {0x01C20000, 0x10000}, {0x01C60000, 0x10000}};
std::uint32_t g_fake_gsc_rand = 0;   // the fake GSC random state; chain::g_gsc_rand_va points here (FakeWorld::make)
// off: 0 ENTRY, 21 the fake intermission test (client+0x330c == 3), 30 its own exit, 73 the call, 78 STEP, 90 RETURN
const unsigned char kCode[] = {
    0x81, 0xEC, 0x88, 0x02, 0x00, 0x00,           //  0 sub esp, 0x288            ENTRY
    0x53,                                         //  6 push ebx
    0x8B, 0x9C, 0x24, 0x90, 0x02, 0x00, 0x00,     //  7 mov ebx, [esp+0x290]      the entity
    0x55,                                         // 14 push ebp
    0x8B, 0xAB, 0x58, 0x01, 0x00, 0x00,           // 15 mov ebp, [ebx+0x158]      the client
    0x83, 0xBD, 0x0C, 0x33, 0x00, 0x00, 0x03,     // 21 cmp dword [ebp+0x330c], 3
    0x75, 0x09,                                   // 28 jne 39
    0x5D, 0x5B,                                   // 30 pop ebp; pop ebx          the intermission exit, its own
    0x81, 0xC4, 0x88, 0x02, 0x00, 0x00,           // 32 add esp, 0x288
    0xC3,                                         // 38 ret
    0x56,                                         // 39 push esi
    0x8B, 0xB4, 0x24, 0x9C, 0x02, 0x00, 0x00,     // 40 mov esi, [esp+0x29c]      the command
    0x57,                                         // 47 push edi
    0x8B, 0x85, 0xFC, 0x00, 0x00, 0x00,           // 48 mov eax, [ebp+0xfc]       the event sequence
    0x89, 0x44, 0x24, 0x10,                       // 54 mov [esp+0x10], eax
    0x89, 0x6C, 0x24, 0x68,                       // 58 mov [esp+0x68], ebp       pm+0 = the ps
    0x8B, 0x06,                                   // 62 mov eax, [esi]            the command's time
    0x89, 0x44, 0x24, 0x6C,                       // 64 mov [esp+0x6c], eax       pm+4 = the command's time, as the real
                                                  //    pmove_t holds the 44-byte command copied at +4
    0x8D, 0x4C, 0x24, 0x68,                       // 68 lea ecx, [esp+0x68]
    0x51,                                         // 72 push ecx
    0xE8, 0x00, 0x00, 0x00, 0x00,                 // 73 call fake_pmove
    0xA1, 0x80, 0xD9, 0xC6, 0x01,                 // 78 mov eax, [0x1c6d980]      STEP
    0x83, 0xC4, 0x04,                             // 83 add esp, 4
    0x5F, 0x5E, 0x5D, 0x5B,                       // 86 pop edi, esi, ebp, ebx
    0x81, 0xC4, 0x88, 0x02, 0x00, 0x00,           // 90 add esp, 0x288            RETURN
    0xC3,                                         // 96 ret
};
constexpr std::uint32_t kStepOff = 78, kReturnOff = 90, kCallOff = 73;
extern "C" void __cdecl fake_pmove(unsigned char* pm) {
    std::uint32_t psv = 0;
    std::memcpy(&psv, pm, 4);
    unsigned char* s = reinterpret_cast<unsigned char*>(static_cast<std::uintptr_t>(psv));
    std::memcpy(s + nm::ps::command_time, pm + 4, 4);   // the command's time, from the pmove_t as Pmove reads it
    float x = 0; std::memcpy(&x, s + nm::ps::origin, 4); x += 1.0f; std::memcpy(s + nm::ps::origin, &x, 4);
    std::uint32_t seq = 0; std::memcpy(&seq, s + nm::ps::event_seq, 4);
    const std::uint32_t ev = 7, slot = seq & 3; std::memcpy(s + nm::ps::events + 4 * slot, &ev, 4);
    ++seq; std::memcpy(s + nm::ps::event_seq, &seq, 4);
    const std::uint32_t touch = 2; std::memcpy(pm + 0x60, &touch, 4);
    // the fake kick's draw: the GSC random state moves every piece, to the command's time ^ 0x5A5A5A5A, so a STEP that
    // held a stale or another piece's state would show it
    std::uint32_t t = 0; std::memcpy(&t, pm + 4, 4);
    const std::uint32_t rs = t ^ 0x5A5A5A5Au;
    std::memcpy(reinterpret_cast<void*>(static_cast<std::uintptr_t>(chain::g_gsc_rand_va)), &rs, 4);
}
using think_fn = void(__cdecl*)(std::uint32_t, std::uint32_t);
}  // namespace fakechain

// The fake world both chain scenarios run in: the fixed DB3 addresses as this process's memory, the fake think's code
// page, two bodies (the named bot and another client) and their commands. frame() is one server frame: level time
// +50, then the tick fix's 17 pieces for the named bot (the last at the frame's own time) and one think for the other.
struct FakeWorld {
    unsigned char* page = nullptr;
    chain::Site sites[chain::kSites];
    std::vector<unsigned char> cl[2], cmds[2];
    std::uint32_t ents[2] = {}, named = 0;
    std::int32_t lt = 1000;
    bool make(std::uint32_t named_, std::uint32_t other) {
        namespace fc = fakechain;
        named = named_;
        chain::g_gsc_rand_va = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&fc::g_fake_gsc_rand));
        for (const auto& f : fc::kFixed)
            if (VirtualAlloc(reinterpret_cast<void*>(static_cast<std::uintptr_t>(f.va)), f.size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE) == nullptr) {
                std::printf("FAIL chain: cannot allocate 0x%08x in this process\n", unsigned(f.va)); return false;
            }
        page = static_cast<unsigned char*>(VirtualAlloc(nullptr, 4096, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE));
        if (!page) { std::printf("FAIL chain: no code page\n"); return false; }
        std::memcpy(page, fc::kCode, sizeof(fc::kCode));
        const std::int32_t rel = static_cast<std::int32_t>(reinterpret_cast<std::uintptr_t>(&fc::fake_pmove)) -
                                 static_cast<std::int32_t>(reinterpret_cast<std::uintptr_t>(page) + fc::kCallOff + 5);
        std::memcpy(page + fc::kCallOff + 1, &rel, 4);
        FlushInstructionCache(GetCurrentProcess(), page, 4096);
        const std::uint32_t base = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(page));
        for (int i = 0; i < chain::kSites; ++i) sites[i] = chain::kDb3Sites[i];
        sites[0].va = base; sites[1].va = base + fc::kStepOff; sites[2].va = base + fc::kReturnOff;
        const std::uint32_t ns[2] = {named, other};
        for (int k = 0; k < 2; ++k) {
            cl[k].assign(chain::kClientSize, 0); cmds[k].assign(44, 0);
            ents[k] = chain::kGEnts + ns[k] * chain::kGEntStride;
            const std::uint32_t cp = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(cl[k].data()));
            std::memcpy(reinterpret_cast<void*>(static_cast<std::uintptr_t>(ents[k] + chain::kEntClientOff)), &cp, 4);
            cl[k][0x3338] = 2;   // connected
        }
        for (std::uint32_t i = 0; i < chain::kAnimSize; ++i)
            reinterpret_cast<unsigned char*>(static_cast<std::uintptr_t>(chain::kAnim + named * chain::kAnimSize))[i] = static_cast<unsigned char>(0xA0 + i % 16);
        return true;
    }
    void put_lt(std::int32_t v) { lt = v; std::memcpy(reinterpret_cast<void*>(static_cast<std::uintptr_t>(chain::kLevel)), &lt, 4); }
    void pieces(int early_piece = 0) {   // early_piece: that piece takes the fake intermission exit
        const auto think = reinterpret_cast<fakechain::think_fn>(page);
        for (int p = 1; p <= 17; ++p) {
            const std::int32_t t = p < 17 ? lt - 50 + 3 * p : lt;
            std::memcpy(cmds[0].data(), &t, 4);
            if (p == early_piece) cl[0][0x330c] = 3;
            think(ents[0], static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(cmds[0].data())));
            if (p == early_piece) cl[0][0x330c] = 0;
        }
        std::memcpy(cmds[1].data(), &lt, 4);
        think(ents[1], static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(cmds[1].data())));
    }
};

int chain_main(const std::string& sc, int n) {
    namespace fc = fakechain;
    FakeWorld w;
    if (!w.make(5, 7)) return 1;   // entity 5 the named bot, entity 7 another client
    unsigned char* page = w.page;
    chain::Site* sites = w.sites;
    const std::uint32_t named = w.named;
    std::vector<unsigned char>* cl = w.cl;
    auto frame = [&](int f) { w.put_lt(w.lt + 50); w.pieces(sc == "chain" && f == 4 ? 3 : 0); };
    out_fmt("# navmeasure fake engine scenario %s %d (chain hooks)", sc.c_str(), n);
    frame(0); frame(1);   // no hooks yet: nothing may be recorded
    if (sc == "chainguard") page[fc::kStepOff + 1] ^= 0x01;
    const std::string why = chain::install(sites, named, 32u * 1024 * 1024, sc == "chainfault" ? std::uint32_t(n ? n : 20) : 0);
    const bool installed = why.empty();
    if (!installed) out_fmt("chain: install refused: %s", why.c_str());
    for (int f = 2; f <= 7; ++f) {
        const std::uint32_t rec = chain::kAnim + named * chain::kAnimSize, lo = rec & ~0xFFFu;
        const std::uint32_t span = ((rec + chain::kAnimSize + 0xFFFu) & ~0xFFFu) - lo;   // every page of the named record
        DWORD old = 0;
        if (sc == "chain" && f == 5) VirtualProtect(reinterpret_cast<void*>(static_cast<std::uintptr_t>(lo)), span, PAGE_NOACCESS, &old);
        // Verify the FPU state ClientThink runs under is read back from FRAME records: frame 6 runs with x87
        // rounding set to chop, so its FRAME must carry FCW 0x0e7f where the others carry the process's 0x027f
        unsigned int fcw_old = 0, fcw_tmp = 0;
        if (sc == "chain" && f == 6) { _controlfp_s(&fcw_old, 0, 0); _controlfp_s(&fcw_tmp, _RC_CHOP, _MCW_RC); }
        frame(f);
        if (sc == "chain" && f == 6) _controlfp_s(&fcw_tmp, fcw_old, _MCW_RC);
        if (sc == "chain" && f == 5) VirtualProtect(reinterpret_cast<void*>(static_cast<std::uintptr_t>(lo)), span, PAGE_READWRITE, &old);
    }
    const bool removed = chain::remove();
    const std::size_t after_remove = chain::g.buf.size();
    frame(8);   // after the removal: nothing may be added
    if (sc == "chainguard") page[fc::kStepOff + 1] ^= 0x01;
    const bool same = std::memcmp(page, fc::kCode, chain::kDb3Sites[0].len) == 0 &&
                      std::memcmp(page + fc::kStepOff, fc::kCode + fc::kStepOff, 5) == 0 &&
                      std::memcmp(page + fc::kReturnOff, fc::kCode + fc::kReturnOff, 6) == 0;
    float x = 0; std::memcpy(&x, cl[0].data() + nm::ps::origin, 4);
    std::ofstream o(g_dir + "chain.bin", std::ios::binary);
    o.write(reinterpret_cast<const char*>(chain::g.buf.data()), static_cast<std::streamsize>(chain::g.buf.size()));
    o.close();
    std::printf("chain %s installed %d removed %d sites_as_db3 %d latched %d fault [%s] entries %u steps %u returns %u others %u "
                "open %u dropped %u unreadable %u bytes %zu added_after_remove %zu origin_x %.0f\n",
                sc.c_str(), int(installed), int(removed), int(same), int(g_latched_off), chain::g.fault_at, chain::g.entries,
                chain::g.steps, chain::g.returns, chain::g.others, chain::g.opens, chain::g.dropped, chain::g.unreadable,
                chain::g.buf.size(), chain::g.buf.size() - after_remove, double(x));
    if (g_out != INVALID_HANDLE_VALUE) CloseHandle(g_out);
    return 0;
}

int fake_main(int argc, char** argv) {
    if (argc < 4) { std::printf("usage: navmeasure_enginetest DIR IMAGE SCENARIO [N]\n"); return 2; }
    {
        const std::string sc0 = argv[3];
        if (sc0 == "chain" || sc0 == "chainguard" || sc0 == "chainfault") {
            g_dir = std::string(argv[1]) + "\\";
            g_out = CreateFileA((g_dir + "navmeasure_test.log").c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
            return chain_main(sc0, argc > 4 ? std::atoi(argv[4]) : 0);
        }
    }
    QueryPerformanceFrequency(&g_qpf);
    std::ifstream lst(argv[2]); std::string line;
    while (std::getline(lst, line)) {
        std::istringstream is(line); std::string a, b, c;
        if (!(is >> a >> b)) continue;
        if (a == "zero" && (is >> c)) { fake::g_zero.push_back({std::uint32_t(std::stoul(b, nullptr, 16)), std::uint32_t(std::stoul(c, nullptr, 16))}); continue; }
        if (a == "disk") { g_engine_path = b; continue; }   // the disk engine a CODE request compares against
        std::vector<unsigned char> bytes;
        if (!read_file(b, bytes, 64u * 1024 * 1024)) { std::printf("FAIL image %s\n", b.c_str()); return 1; }
        fake::g_pieces.push_back({std::uint32_t(std::stoul(a, nullptr, 16)), std::move(bytes)});
    }
    fake::piece(kLevelTime, 4); fake::piece(fake::kSlotBlock, 8); fake::piece(kBgs, kBgsEnd - kBgs);
    fake::setup_template();
    std::uint32_t namep = 0; fake::read(nm::kRoot, &namep, 4);
    const char mapname[] = "maps/mp/mp_highrise.d3dbsp";
    fake::piece(namep, 128); fake::write(namep, mapname, sizeof(mapname));   // map_name reads 95 bytes
    const std::string sc = argv[3]; const int n = argc > 4 ? std::atoi(argv[4]) : 0;
    // Run a CHAIN request through the job, with the fake think called between frame callbacks as
    // G_RunFrame calls ClientThink; the named bot is the fake template's client 0 (its capture reads the fake pieces,
    // the hooks the real memory at the same addresses). chainjobfault: the entity read is refused at named piece N.
    FakeWorld cw;
    const bool chainjob = sc == "chainjob" || sc == "chainjobfault" || sc == "chainjoblevel";   // chainjoblevel N: a level change at frame N
    if (chainjob) {
        if (!cw.make(0, 7)) return 1;
        g_chain_sites = cw.sites;
        if (sc == "chainjobfault") g_chain_refuse_at = std::uint32_t(n ? n : 20);
    }
    if (sc == "fault") fake::g_sc.fault_at = n;
    if (sc == "clientwrite") fake::g_sc.client_write_at = n;
    fake::g_sc.ready_frame = sc == "ready" ? n : 300;
    if (sc == "airafter") fake::g_sc.air_frames = n;
    int air_from = -1;
    g_dir = std::string(argv[1]) + "\\"; g_data = g_dir + "navmeasure\\"; g_port = 27100;
    g_out = CreateFileA((g_dir + "navmeasure_test.log").c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    const std::string h = std::string(iw::kEngineSha);
    for (int i = 0; i < 32; ++i) g_engine_sha[i] = static_cast<unsigned char>((digit(h[2 * i]) << 4) | digit(h[2 * i + 1]));
    g_ready = true;
    out_fmt("# navmeasure fake engine scenario %s %d", sc.c_str(), n);
    std::int32_t lt = 0; int f = 0, changes = 0; bool poked = false;
    for (; f < 20000; ++f) {
        fake::g_frame = f;
        const bool change = ((sc == "levelchange" || sc == "chainjoblevel") && f == n) || (sc == "levelchanges" && n > 0 && f > 0 && f % n == 0);
        if (change) { cb_shutdown(0); lt = 0; ++changes; }
        if (sc == "mapchange" && f == n) {   // level changes to Rust (a capture for mp_rust waits for it)
            cb_shutdown(0); lt = 0; ++changes;
            const char rust[] = "maps/mp/mp_rust.d3dbsp";
            fake::write(namep, rust, sizeof(rust));
            out_fmt("fake map change at frame %d to %s", f, rust);
        }
        lt += 50; fake::put32(kLevelTime, static_cast<std::uint32_t>(lt));
        fake::template_state(f >= fake::g_sc.ready_frame);
        if (fake::g_sc.air_frames > 0 && air_from < 0 && !g_done.empty()) { air_from = f; out_fmt("fake template in the air from frame %d for %d frames", f, fake::g_sc.air_frames); }
        fake::template_ground(!(air_from >= 0 && f < air_from + fake::g_sc.air_frames));
        cb_frame();
        if (sc == "zonepoke" && !poked && !g_zone_held.empty()) {   // zone drift check: one byte of zone slot N's block 3
            std::uint32_t base = 0; unsigned char b = 0;             // changes after the first zones file is written
            const std::uint32_t slot = std::uint32_t(n ? n : 1);
            if (fake::read(kZoneTable + slot * kZoneStride + kZoneMem + 8 * kZoneBlock, &base, 4) && base && fake::read(base + 5, &b, 1)) {
                b ^= 0x5A; fake::write(base + 5, &b, 1); poked = true;
                out_fmt("fake zone poke at frame %d: slot %u block 3 +5 at %08x", f, slot, base + 5);
            }
        }
        if (chainjob) { cw.put_lt(lt); cw.pieces(); }
        if (g_latched_off && !g_job.active) break;
        if (f > 250 && !g_job.active && g_waiting.empty() && all_answered()) break;
    }
    out_fmt("fake end frames %d level changes %d pmove calls %d latched %d", f, changes, fake::g_pmove_calls, int(g_latched_off));
    std::printf("frames %d changes %d pmove %d latched %d\n", f, changes, fake::g_pmove_calls, int(g_latched_off));
    if (g_out != INVALID_HANDLE_VALUE) CloseHandle(g_out);
    return 0;
}
#endif
}  // namespace

#ifdef NAVMEASURE_FAKE_ENGINE
int main(int argc, char** argv) { return fake_main(argc, argv); }
#else
PLUTONIUM_API plutonium::sdk::plugin* PLUTONIUM_CALLBACK on_initialize() { return &g_plugin; }

BOOL APIENTRY DllMain(HMODULE module, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) g_module = module;
    return TRUE;
}
#endif
