// navmeasure_chain.hpp -- ClientThink chain recorder, implemented via three naked hooks of ClientThink.
//
// Included by navmeasure.cpp inside its anonymous namespace, after read_bytes, out_fmt and level_time.
//
// WHY NAKED: a C++ call frame above ClientThink's arguments alters stack state/timing noticeably compared to
// unhooked execution. No hook here leaves a frame above or inside ClientThink. Each site is a 5- or 6-byte jmp
// to a thunk that:
//   * saves esp in its own cell and switches to this DLL's PRIVATE stack, so nothing is written below the engine's
//     esp (a read of a stack byte the think did not write would otherwise see this DLL's residue);
//   * saves the flags and the eight registers on the private stack and the FPU and SSE state (fxsave: the x87
//     control word and MXCSR included) in its own cell;
//   * calls the recorder, restores all of it in reverse, replays the instruction it took and jumps back.
// THE RECORDER MUST NOT FAULT OR THROW, by construction: it dereferences no engine address. Every read is a
// page-checked copy (VirtualQuery: committed, readable, no guard page), and the step record is built from the copied
// window. No __try is used inside the hooks, and nothing in them may throw: on the private stack the exception chain
// would hold records on two stacks, and Windows SEH handler (its stack-bounds check, and SEHOP) refuses such a chain,
// so a handler there could not be trusted to run. The compiler still registers C++ unwind frames at fs:[0] inside
// helpers, which is harmless only while nothing throws. Therefore every buffer is reserved at install and never grown
// in a hook (push_back and resize within capacity do not allocate), and the fault path writes its line from a fixed
// buffer with WriteFile, never through a std::string (fault_line below).
// A required read that is refused (the entity, its client, the command, level time) is THE FAULT: all three sites
// are restored at once from inside the hook and the DLL latches off. An optional region that is refused is zeros,
// counted in its record's head.
// The replays set the flags the originals set (sub and add on the same esp; the mov sets none).
//
// THE SITES (DB3 disassembly of 0x4f90b0..0x4f9748):
//   ENTRY   0x4f90b0  81 ec 88 02 00 00  sub esp, 0x288    [esp] the return, [esp+4] the entity, [esp+8] the cmd
//   STEP    0x4f93f7  a1 80 d9 c6 01     mov eax, [lt]     after Pmove's call: ebx = ent, ebp = client; the pm
//                                                          argument still pushed: pm = esp + 4 + 0x68, ps+0xfc as it
//                                                          was before Pmove at [esp + 0x14]
//   RETURN  0x4f9741  81 c4 88 02 00 00  add esp, 0x288    then ret 0x4f9747; ebx/ebp are the caller's again
// ClientThink's other exits, 0x4f9166 (intermission) and 0x4f9195 (spectator), pass no RETURN: the next ENTRY marks
// the piece OPEN (a record of its own), never a piece.
//
// RULES: installed only on a request's word, for the one entity it names; the bytes at all three sites are checked
// against DB3's before any is patched (one mismatch: nothing patched); every record is written into a buffer reserved
// at install, never grown inside a hook (full: counted, not written); a fault unpatches all three sites at once and
// latches the DLL off; the recorders write only this DLL's memory.
#pragma once

namespace chain {

constexpr int kSites = 3;
enum SiteId { kEntry = 0, kStep = 1, kReturn = 2 };
struct Site { const char* name; std::uint32_t va; unsigned char orig[6]; std::uint32_t len; };
inline const Site kDb3Sites[kSites] = {
    {"clientthink_entry", 0x004F90B0, {0x81, 0xEC, 0x88, 0x02, 0x00, 0x00}, 6},
    {"clientthink_step", 0x004F93F7, {0xA1, 0x80, 0xD9, 0xC6, 0x01, 0x00}, 5},
    {"clientthink_return", 0x004F9741, {0x81, 0xC4, 0x88, 0x02, 0x00, 0x00}, 6},
};

// THE RECORDS. Each is a head of kRecHead bytes, then its regions, each {u32 va, u32 size, size bytes}; a region that
// cannot be read is zeros, and the head counts it.
//   head: u32 type, u32 frame ordinal (1-based), u32 piece ordinal in its frame (1-based), i32 level time,
//         i32 the command's time, u32 entity, u32 client, u32 extra, u32 regions, u32 unreadable regions,
//         u32 body bytes (after the head)
//   FRAME   on a piece's ENTRY when level time differs from the last piece's: the gclient (0x38ec), the entity
//           (0x274), level time and frametime (0x1c6d980, 12), the command (44), the anim record (0x1c27288 +
//           n x 0x564, 0x564), the entity-handle registry (0x1a30918..0x1a39920: the per-entity u16s, the free head,
//           0x1000 entries of 8; 0x4f6e40), G_Spawn's state (0x1c6d4e0, 12), and THE THINK'S FPU AND SSE STATE: the
//           first 32 bytes of the ENTRY thunk's own fxsave image (va kFxRegion; x87 control word at +0, status +2,
//           tag +4, MXCSR at +24), the state the engine's think runs under at its ENTRY. extra = the entity number n.
//   STEP    at STEP: the 104-byte MOVE step record (navmeasure_core put_step, the event sequence from [esp + 0x14],
//           the touch count from pm+0x60) as its first region (va 0), the full window (client, 0x3800), the pmove_t
//           (pm, 0x138), and the GSC random state (kGscRand, 4): the gun's kick 0x438680
//           draws BG_random 0x421ed0 eight times from it, and a script a VM notify runs mid-frame may draw from it
//           too, so every STEP carries it. extra = the pm argument slot [esp]: Pmove may write its own argument; pm
//           is taken from esp + 4 + 0x68 and the slot printed beside it.
//   RETURN  at RETURN: the gclient (0x38ec) and the entity (0x274). extra = 0.
//   OPEN    on an ENTRY while the last piece of the named entity had no RETURN: no regions. extra = 0.
enum : std::uint32_t { kRecFrame = 1, kRecStep = 2, kRecReturn = 3, kRecOpen = 4 };
constexpr std::uint32_t kRecHead = 44;
constexpr std::uint32_t kLevel = 0x01C6D980, kGEnts = 0x01A66E28, kGEntStride = 0x274, kEntClientOff = 0x158;
constexpr std::uint32_t kClientSize = 0x38EC, kWindow = 0x3800, kEntSize = 0x274, kPmSize = 0x138, kCmdSize = 44;
constexpr std::uint32_t kAnim = 0x01C27288, kAnimSize = 0x564, kHandles = 0x01A30918, kHandlesSize = 0x9008;
constexpr std::uint32_t kSpawn = 0x01C6D4E0, kSpawnSize = 12, kPmFromStep = 4 + 0x68, kSeqFromStep = 0x14;
constexpr std::uint32_t kPrivateStack = 256u * 1024u;
constexpr std::uint32_t kFxRegion = 0xFFFFFFF0u, kFxBytes = 32;   // the FRAME's fxsave region: a label, not an address
constexpr std::uint32_t kGscRand = 0x008ACE00u, kGscRandSize = 4;   // the STEP's last region (weapon kick / fire RNG)
// where the STEP reads it: 0x8ace00 in the game; the fake engine points it at its own word (a fixed allocation that low
// can collide with the test process's heap).

struct State {
    bool installed = false, fault = false;
    std::uint32_t site_va[kSites] = {};
    unsigned char site_orig[kSites][6] = {};
    std::uint32_t site_len[kSites] = {};
    std::uint32_t ent = 0, entnum = 0;   // the named entity
    std::int32_t last_level = 0;
    bool have_level = false, open = false;
    std::uint32_t frame = 0, piece = 0, piece_client = 0, piece_cmd = 0;
    std::vector<unsigned char> buf;
    std::size_t cap = 0;
    // counts over every client's pieces, the named one's and the others'
    std::uint32_t entries = 0, steps = 0, returns = 0, others = 0, opens = 0, dropped = 0, unreadable = 0;
    const char* fault_at = "";
    bool fault_restored = false;          // the fault's own restore of the three sites read back as DB3's
    std::vector<unsigned char> scratch;   // the step record is built here (reserved at install)
    std::uint32_t refuse_at_piece = 0;    // the fake engine only: refuse the entity read at this many named pieces
    std::uint32_t named_pieces = 0;
};
inline State g;
inline std::uint32_t g_gsc_rand_va = kGscRand;

}  // namespace chain

extern "C" {
std::uint32_t g_ch_esp = 0, g_ch_top = 0;
std::uint32_t g_ch_back[chain::kSites] = {};
__declspec(align(16)) unsigned char g_ch_fx[512];
__declspec(align(16)) unsigned char g_ch_stack[chain::kPrivateStack];
__declspec(align(16)) unsigned char g_ch_window[chain::kWindow];   // the step's window, copied once
void __cdecl ch_on_entry(std::uint32_t esp, const std::uint32_t* regs);
void __cdecl ch_on_step(std::uint32_t esp, const std::uint32_t* regs);
void __cdecl ch_on_return(std::uint32_t esp, const std::uint32_t* regs);
}

namespace chain {

// A copy of n bytes at va, or false: every page committed, readable and not a guard page (VirtualQuery). The only
// way the recorder reads engine memory.
inline bool readable_page(DWORD prot) {
    if (prot & (PAGE_GUARD | PAGE_NOACCESS)) return false;
    const DWORD p = prot & 0xFF;
    return p == PAGE_READONLY || p == PAGE_READWRITE || p == PAGE_WRITECOPY || p == PAGE_EXECUTE_READ ||
           p == PAGE_EXECUTE_READWRITE || p == PAGE_EXECUTE_WRITECOPY;
}
inline bool safe_read(std::uint32_t va, void* out, std::uint32_t n) {
    if (!va || !n || std::uint64_t(va) + n > 0x80000000ull) return false;
    std::uint32_t at = va;
    while (at < va + n) {
        MEMORY_BASIC_INFORMATION mi{};
        if (!VirtualQuery(reinterpret_cast<const void*>(static_cast<std::uintptr_t>(at)), &mi, sizeof(mi))) return false;
        if (mi.State != MEM_COMMIT || !readable_page(mi.Protect)) return false;
        const std::uint32_t end = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mi.BaseAddress) + mi.RegionSize);
        if (end <= at) return false;
        at = end;
    }
    std::memcpy(out, reinterpret_cast<const void*>(static_cast<std::uintptr_t>(va)), n);
    return true;
}
inline bool safe32(std::uint32_t va, std::uint32_t& v) { return safe_read(va, &v, 4); }

// One record: head then regions. Sizes are known before anything is written; a record that does not fit is dropped.
struct Region { std::uint32_t va, size; const unsigned char* data = nullptr; };   // data: already copied
inline void put_record(std::uint32_t type, std::int32_t lt, std::int32_t cmd_time, std::uint32_t extra,
                       const Region* rs, std::uint32_t nr, const unsigned char* pre = nullptr, std::uint32_t pre_size = 0) {
    std::size_t body = pre ? 8 + pre_size : 0;
    for (std::uint32_t i = 0; i < nr; ++i) body += 8 + rs[i].size;
    if (g.buf.size() + kRecHead + body > g.cap) { ++g.dropped; return; }
    auto& b = g.buf;
    const std::uint32_t nreg = nr + (pre ? 1 : 0);
    navmeasure::put32(b, type); navmeasure::put32(b, g.frame); navmeasure::put32(b, g.piece);
    navmeasure::puti32(b, lt); navmeasure::puti32(b, cmd_time); navmeasure::put32(b, g.ent);
    navmeasure::put32(b, g.piece_client); navmeasure::put32(b, extra); navmeasure::put32(b, nreg);
    const std::size_t bad_at = b.size();
    navmeasure::put32(b, 0); navmeasure::put32(b, static_cast<std::uint32_t>(body));
    std::uint32_t bad = 0;
    if (pre) { navmeasure::put32(b, 0); navmeasure::put32(b, pre_size); navmeasure::putbytes(b, pre, pre_size); }
    for (std::uint32_t i = 0; i < nr; ++i) {
        navmeasure::put32(b, rs[i].va); navmeasure::put32(b, rs[i].size);
        const std::size_t at = b.size(); b.resize(at + rs[i].size);
        if (rs[i].data) std::memcpy(b.data() + at, rs[i].data, rs[i].size);
        else if (!safe_read(rs[i].va, b.data() + at, rs[i].size)) { std::memset(b.data() + at, 0, rs[i].size); ++bad; }
    }
    std::memcpy(b.data() + bad_at, &bad, 4);
    g.unreadable += bad;
}

inline void fault_now(const char* where);

inline void on_entry_body(std::uint32_t esp) {
    ++g.entries;
    if (g.open) {   // the named entity's last piece left by another exit (0x4f9166 or 0x4f9195)
        put_record(kRecOpen, g.last_level, 0, 0, nullptr, 0);
        ++g.opens; g.open = false;
    }
    std::uint32_t args[2] = {};   // one checked read of both (every client's ENTRY pays it)
    if (!safe_read(esp + 4, args, 8)) { fault_now("entry: the arguments"); return; }
    const std::uint32_t ent = args[0], cmd = args[1];
    if (ent != g.ent) { ++g.others; return; }
    ++g.named_pieces;
    std::uint32_t lt = 0, client = 0, cmd_time = 0;
    const bool refused = g.refuse_at_piece && g.named_pieces == g.refuse_at_piece;   // the fake engine's test
    if (refused || !safe32(kLevel, lt) || !safe32(ent + kEntClientOff, client) || !safe32(cmd, cmd_time)) {
        fault_now("entry: the entity, its client, the command or level time"); return;
    }
    g.piece_client = client; g.piece_cmd = cmd;
    if (!g.have_level || std::int32_t(lt) != g.last_level) {
        ++g.frame; g.piece = 0; g.last_level = std::int32_t(lt); g.have_level = true;
        const Region rs[] = {{client, kClientSize}, {ent, kEntSize}, {kLevel, 12}, {cmd, kCmdSize},
                             {kAnim + g.entnum * kAnimSize, kAnimSize}, {kHandles, kHandlesSize}, {kSpawn, kSpawnSize},
                             {kFxRegion, kFxBytes, g_ch_fx}};
        put_record(kRecFrame, std::int32_t(lt), std::int32_t(cmd_time), g.entnum, rs, 8);
    }
    ++g.piece; g.open = true;
}

inline void on_step_body(std::uint32_t esp, const std::uint32_t* regs) {
    // the pushad block on the private stack, lowest first: edi, esi, ebp, esp, ebx, edx, ecx, eax
    const std::uint32_t ebx = regs[4], ebp = regs[2];
    if (!g.open || ebx != g.ent) return;
    ++g.steps;
    const std::uint32_t pm = esp + kPmFromStep;
    std::uint32_t slot = 0, seq = 0, touch = 0;
    if (!safe32(esp, slot) || !safe32(esp + kSeqFromStep, seq) || !safe32(pm + 0x60, touch) ||
        !safe_read(ebp, g_ch_window, kWindow)) {
        fault_now("step: the frame, the pmove_t or the window"); return;
    }
    g.scratch.clear();   // reserved at install: no allocation here
    navmeasure::put_step(g.scratch, g_ch_window, seq, static_cast<std::uint16_t>(touch > 0xFFFF ? 0xFFFF : touch), 0, 0);
    std::uint32_t cmd_time = 0;
    std::memcpy(&cmd_time, g_ch_window, 4);
    const Region rs[] = {{ebp, kWindow, g_ch_window}, {pm, kPmSize}, {g_gsc_rand_va, kGscRandSize}};
    put_record(kRecStep, g.last_level, std::int32_t(cmd_time), slot, rs, 3, g.scratch.data(), navmeasure::kMoveStep);
}

inline void on_return_body() {
    if (!g.open) return;
    ++g.returns;
    std::uint32_t cmd_time = 0;
    if (!safe32(g.piece_client, cmd_time)) { fault_now("return: the client"); return; }
    const Region rs[] = {{g.piece_client, kClientSize}, {g.ent, kEntSize}};
    put_record(kRecReturn, g.last_level, std::int32_t(cmd_time), 0, rs, 2);
    g.open = false;
}

// ------------------------------------------------------------------ patching
inline bool write_code(std::uint32_t va, const unsigned char* bytes, std::uint32_t n) {
    DWORD old = 0;
    void* p = reinterpret_cast<void*>(static_cast<std::uintptr_t>(va));
    if (!VirtualProtect(p, n, PAGE_EXECUTE_READWRITE, &old)) return false;
    std::memcpy(p, bytes, n);
    DWORD back = 0;
    VirtualProtect(p, n, old, &back);
    FlushInstructionCache(GetCurrentProcess(), p, n);
    return true;
}
// Puts every patched site back. Called from remove() and, on a fault, from inside a hook: each thunk jumps back past
// its own site, so restoring the sites while a thunk runs is safe.
inline bool unpatch_all() {
    bool ok = true;
    for (int i = 0; i < kSites; ++i) {
        if (!g.site_va[i]) continue;
        ok = write_code(g.site_va[i], g.site_orig[i], g.site_len[i]) && ok;
        unsigned char now[6] = {};
        ok = safe_read(g.site_va[i], now, g.site_len[i]) && std::memcmp(now, g.site_orig[i], g.site_len[i]) == 0 && ok;
        g.site_va[i] = 0;
    }
    g.installed = false;
    return ok;
}
// The fault's log line, inside a hook: a fixed buffer and WriteFile, no std::string and no allocation (out_fmt builds
// strings, and a bad_alloc on the private stack would crash the server instead of latching it).
inline void fault_line(const char* where, bool back) {
    char line[256];
    const int n = std::snprintf(line, sizeof(line), "chain: FAULT (%s) at frame %u piece %u: %s; latched off\r\n", where,
                                g.frame, g.piece, back ? "all three sites restored" : "A SITE WAS NOT RESTORED");
    if (n <= 0 || g_out == INVALID_HANDLE_VALUE) return;
    DWORD wrote = 0;
    WriteFile(g_out, line, DWORD(n < int(sizeof(line)) ? n : int(sizeof(line)) - 1), &wrote, nullptr);
}
inline void fault_now(const char* where) {
    g.fault = true; g.fault_at = where; g.open = false;
    const bool back = unpatch_all();
    g.fault_restored = back;
    g_latched_off = true;
    fault_line(where, back);
}

}  // namespace chain

extern "C" {
void __cdecl ch_on_entry(std::uint32_t esp, const std::uint32_t*) {
    if (chain::g.installed && !chain::g.fault) chain::on_entry_body(esp);
}
void __cdecl ch_on_step(std::uint32_t esp, const std::uint32_t* regs) {
    if (chain::g.installed && !chain::g.fault) chain::on_step_body(esp, regs);
}
void __cdecl ch_on_return(std::uint32_t, const std::uint32_t*) {
    if (chain::g.installed && !chain::g.fault) chain::on_return_body();
}

// The three thunks: identical but for the recorder, the replayed instruction and the way back.
__declspec(naked) void ch_thunk_entry() {
    __asm {
        mov  dword ptr [g_ch_esp], esp
        mov  esp, dword ptr [g_ch_top]
        pushfd
        pushad
        fxsave [g_ch_fx]
        mov  eax, esp
        push eax
        push dword ptr [g_ch_esp]
        call ch_on_entry
        add  esp, 8
        fxrstor [g_ch_fx]
        popad
        popfd
        mov  esp, dword ptr [g_ch_esp]
        sub  esp, 0x288
        jmp  dword ptr [g_ch_back]
    }
}
__declspec(naked) void ch_thunk_step() {
    __asm {
        mov  dword ptr [g_ch_esp], esp
        mov  esp, dword ptr [g_ch_top]
        pushfd
        pushad
        fxsave [g_ch_fx]
        mov  eax, esp
        push eax
        push dword ptr [g_ch_esp]
        call ch_on_step
        add  esp, 8
        fxrstor [g_ch_fx]
        popad
        popfd
        mov  esp, dword ptr [g_ch_esp]
        mov  eax, dword ptr ds:[0x01C6D980]
        jmp  dword ptr [g_ch_back + 4]
    }
}
__declspec(naked) void ch_thunk_return() {
    __asm {
        mov  dword ptr [g_ch_esp], esp
        mov  esp, dword ptr [g_ch_top]
        pushfd
        pushad
        fxsave [g_ch_fx]
        mov  eax, esp
        push eax
        push dword ptr [g_ch_esp]
        call ch_on_return
        add  esp, 8
        fxrstor [g_ch_fx]
        popad
        popfd
        mov  esp, dword ptr [g_ch_esp]
        add  esp, 0x288
        jmp  dword ptr [g_ch_back + 8]
    }
}
}

namespace chain {

// Installs the three hooks for entity number entnum, with room for cap bytes of records. sites: DB3's, or the fake
// engine's copy of the same bytes. Refuses (nothing patched) on any mismatch; returns the reason, empty when in.
// refuse_at: the fake engine's test only (refuse the entity read at that named piece: the fault path).
inline std::string install(const Site* sites, std::uint32_t entnum, std::size_t cap, std::uint32_t refuse_at = 0) {
    if (g.installed) return "already installed";
    if (g.fault) return "latched after a fault";
    for (int i = 0; i < kSites; ++i) {
        unsigned char now[6] = {};
        if (!safe_read(sites[i].va, now, sites[i].len)) return std::string("site ") + sites[i].name + " unreadable";
        if (std::memcmp(now, sites[i].orig, sites[i].len) != 0) {
            std::uint32_t k = 0;
            while (k < sites[i].len && now[k] == sites[i].orig[k]) ++k;
            out_fmt("chain: REFUSED: site %s 0x%08x is not DB3's bytes (+%u is %02x, want %02x): nothing patched",
                    sites[i].name, sites[i].va, k, now[k], sites[i].orig[k]);
            return std::string("site ") + sites[i].name + " differs";
        }
    }
    State fresh;
    fresh.buf.reserve(cap); fresh.cap = cap; fresh.scratch.reserve(4 * navmeasure::kMoveStep);
    if (fresh.buf.capacity() < cap) return "no room for the records";
    g = std::move(fresh);
    g.entnum = entnum; g.ent = kGEnts + entnum * kGEntStride; g.refuse_at_piece = refuse_at;
    const std::uintptr_t top = (reinterpret_cast<std::uintptr_t>(g_ch_stack) + kPrivateStack) & ~std::uintptr_t(15);
    g_ch_top = static_cast<std::uint32_t>(top) - 16;
    void (*thunks[kSites])() = {ch_thunk_entry, ch_thunk_step, ch_thunk_return};
    for (int i = 0; i < kSites; ++i) {
        std::memcpy(g.site_orig[i], sites[i].orig, 6); g.site_len[i] = sites[i].len;
        g_ch_back[i] = sites[i].va + sites[i].len;
    }
    for (int i = 0; i < kSites; ++i) {
        unsigned char jmp[6] = {0xE9, 0, 0, 0, 0, 0x90};
        const std::uint32_t rel = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(thunks[i])) -
                                  (sites[i].va + 5u);   // modulo 2^32, as the CPU adds it
        std::memcpy(jmp + 1, &rel, 4);
        if (!write_code(sites[i].va, jmp, sites[i].len)) {
            unpatch_all();
            out_fmt("chain: REFUSED: VirtualProtect failed at %s: the sites patched so far are restored", sites[i].name);
            return std::string("cannot write ") + sites[i].name;
        }
        g.site_va[i] = sites[i].va;
    }
    g.installed = true;
    out_fmt("chain: installed for entity %u (0x%08x): entry 0x%08x step 0x%08x return 0x%08x, %zu bytes of room",
            entnum, g.ent, sites[0].va, sites[1].va, sites[2].va, cap);
    return "";
}
// true when every site is DB3's bytes again: restored here, or by a fault's own restore.
inline bool remove() {
    const bool was = g.installed;
    const bool ok = was ? unpatch_all() : (!g.fault || g.fault_restored);
    out_fmt("chain: %s (%s): entries %u steps %u returns %u others %u open %u dropped %u unreadable %u, %zu bytes",
            was ? "removed" : g.fault ? "already out, restored by the fault" : "not installed",
            ok ? "all three sites as DB3 has them" : "A SITE WAS NOT RESTORED",
            g.entries, g.steps, g.returns, g.others, g.opens, g.dropped, g.unreadable, g.buf.size());
    return ok;
}

}  // namespace chain
