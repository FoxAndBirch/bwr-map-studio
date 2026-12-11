// The engine host, native: run calls into the game's own code (iw5mp.exe, DB3) in this 32-bit process, on the real
// x87 unit.
//
// THE GAME'S RANGE IS THIS EXE'S OWN FIRST SECTION. build_nhost.py links the host at base 0x400000 with an
// uninitialised section .game spanning exactly 0x401000..0x6C46000 (/LAST:.text puts the host's code after it), so
// the OS holds the range from process creation. Reserving it at the entry point does not work: when linked at
// 0x60000000, the host found 0x400000 already occupied before its C runtime ran (the process heap at 0x460000..
// 0x6B0000, loader worker-thread stacks, and mapped system files). The header page 0x400000 is the host's PE header,
// not the game's.
//
//     nhost.exe --launch EXE REQ RES   (the way to run it: a parent starts the host SUSPENDED and reserves SCRATCH,
//                                       the trap page and the dump span in it before any of its code runs)
//     nhost.exe EXE REQ RES            (the host itself; it reserves those ranges at entry if no parent did)
//     nhost.exe --launch-taken EXE REQ RES   (the known-bad: the parent reserves only 64 KB of SCRATCH, so the child
//                                       finds the range taken and must refuse, exit 2, before mapping anything)
// RES gets the result file (ehproto.py); RES.touch.tsv lists every page of .data's zero-fill part each call touched.
//
// THE ZERO-FILL PART OF .data IS NO-ACCESS. 0x8D6000..0x6C2D000 has no bytes on disk: g_entities, level, the clipMap
// root and the TLS index live there and would otherwise read 0 without faulting. Its pages stay no-access until the
// host's setup (the TLS index and CRT flag pages) or a request's write supplies them. A call that touches a closed page
// faults; the handler opens that page (it reads 0), logs the call, the page, the instruction and the address, and lets
// the instruction run again. Pages the game opened are closed again after each call, so every call logs its own
// touches. Unicorn's host does the same byte by byte.
//
// Start-up, in this order:
// 1. early_entry (the image's entry point, before the C runtime runs): check that 0x401000..0x6C46000 is this exe's
//    own .game section; VirtualQuery the other fixed ranges (SCRATCH, the trap page, the dump span) and reserve each
//    at its exact address. A range already taken is recorded and the host refuses later. The x87 word and MXCSR the
//    OS gave the thread are recorded, and every region below 0x7000000.
// 2. main: read EXE, refuse unless sha256 is DB3; copy every section into .game at its own address; point every IAT
//    slot at its trap (TRAP_BASE + 16 i: push slot; jmp trap_entry); set the two CRT maths flags to 1; give the game's
//    TLS index slot (0x6C28E70) the index 8 and make this thread's TLS vector (fs:[0x2c]) a copy with entry 8 = the
//    game's block (TLS_BLOCK, the 36-byte template); then the PE's own protections.
// 3. per call: writes, the call through tramp, reads. A fault anywhere inside the call reaches the vectored handler,
//    which records it and resumes at tramp_recover (the host's stack, SEH head, x87 and MXCSR restored).
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <string>

#pragma comment(lib, "bcrypt.lib")

static const uint32_t IMAGE_BASE = 0x400000, IMAGE_END = 0x6C46000;
static const uint32_t TLS_INDEX_SLOT = 0x6C28E70, CRT_SSE2_LIBM = 0x6C2BDBC, CRT_SSE2_FTOL = 0x6C2BDC0;
static const uint32_t SCRATCH = 0x20000000, SCRATCH_LEN = 0x100000, TLS_BLOCK = SCRATCH + 0xFF000;
static const uint32_t TRAP_BASE = 0x23000000, TRAP_LEN = 0x2000;
static const uint32_t DUMP_LO = 0x36E00000, DUMP_HI = 0x37800000;
static const uint32_t TLS_INDEX = 8, TLS_TEMPLATE_LEN = 36;
static const char* DB3 = "db3e87dcee15a172d393a32cd79159fd07bfef8b318a1e9bf3cf5fc98734bde2";

struct Range { uint32_t lo, hi; const char* name; bool was_free; uint32_t first_taken, taken_state, taken_type; };
#pragma bss_seg(".game")
char g_game_span[IMAGE_END - IMAGE_BASE - 0x1000];      // 0x401000..0x6C46000: the game's sections land here
#pragma bss_seg()
static Range g_ranges[] = {
    {IMAGE_BASE + 0x1000, IMAGE_END, "image", false, 0, 0, 0},
    {SCRATCH, SCRATCH + SCRATCH_LEN, "scratch", false, 0, 0, 0},
    {TRAP_BASE, TRAP_BASE + TRAP_LEN, "traps", false, 0, 0, 0},
    {DUMP_LO, DUMP_HI, "dump", false, 0, 0, 0},
};
static bool g_reserved[4], g_by_parent[4];
// Extra fixed ranges a request's world needs (a map's dump span, a template copy's address, weapon blocks,
// Plutonium's stub pages): --ranges lo-hi[:x],... (hex; :x = executable). Only a launching parent can reserve them
// before the child runs; the child refuses one the parent did not reserve, then commits it.
struct Extra { uint32_t lo, hi; bool x; };
static std::vector<Extra> g_extra;
static bool parse_ranges(const char* s) {
    while (*s) {
        char* e;
        unsigned long lo = strtoul(s, &e, 16);
        if (*e != '-') return false;
        unsigned long hi = strtoul(e + 1, &e, 16);
        bool x = false;
        if (*e == ':') { if (e[1] != 'x') return false; x = true; e += 2; }
        // a reservation's base is rounded down to the 64 KB allocation granularity: refuse rather than round
        if ((lo & 0xFFFF) || (hi & 0xFFFF) || hi <= lo) return false;
        for (const Range& r : g_ranges) if (lo < r.hi && r.lo < hi) return false;   // no overlap with a fixed range
        for (const Extra& o : g_extra) if (lo < o.hi && o.lo < hi) return false;
        g_extra.push_back({(uint32_t)lo, (uint32_t)hi, x});
        if (*e == ',') e++; else if (*e) return false;
        s = e;
    }
    return true;
}
// THE LANDED STOP (opt-in: nothing below runs unless the environment variable NHOST_LANDED_STOP is set, so every
// request without it is answered byte for byte as before). A walk-off row's calls carry call flag 8 (LANDED). After
// each such call the host reads three fields of the body's playerstate copy (ground entity, pm_flags, origin z) and
// tracks the first airborne run whose height changes by more than STEP between its last grounded step and where it
// next stands, or that never lands. A landing is the first later step that is grounded with pm_flags & 12 clear,
// provided the flight did not start at step 0 and a clear grounded takeoff step lies before it. From
// (landing step / FRAME + 1 + EXTRA) * FRAME on, the row's remaining LANDED calls are not run: each is written as a
// result record with status 5 and nothing else set (n2replay writes such a row with row status 2, 'landed stop').
// A FRESH call starts a new row. LANDED calls must carry no clears (a skipped call's clears are applied before it is
// skipped; n2replay refuses one). Format: "ground_va,flags_va,z_va,none,frame,extra,step" (hex addresses, then decimals).
struct LandedStop {
    bool on; uint32_t ground_va, flags_va, z_va; int32_t none; uint32_t frame, extra; double step;
    int k, phase, run_start, stop_at; float z_prev, run_z0;    // per row: step index, state, the stop step
    bool cur;                                                   // this call carries LANDED (set before it runs)
    bool clear_seen;                                            // a step before the flight was grounded, pm_flags & 12 clear
};
static LandedStop g_ls;
static bool parse_landed(const char* s) {
    unsigned g, f, z, fr, ex; int none; double st;
    if (sscanf(s, "%x,%x,%x,%d,%u,%u,%lf", &g, &f, &z, &none, &fr, &ex, &st) != 7 || !fr) return false;
    g_ls.on = true; g_ls.ground_va = g; g_ls.flags_va = f; g_ls.z_va = z; g_ls.none = none;
    g_ls.frame = fr; g_ls.extra = ex; g_ls.step = st;
    g_ls.stop_at = -1; g_ls.run_start = -1;                     // no stop before the first FRESH call
    return true;
}
// Every landed-stop step lives in a NON-INLINED function: main's own stack frame must stay identical to the stock host,
// or the stack depth at the game call shifts and scratch registers the game leaves pointing into the host's stack
// (ecx, edx) differ even with the flag off.
static __declspec(noinline) void landed_row_reset() { g_ls.k = 0; g_ls.phase = 0; g_ls.run_start = -1; g_ls.stop_at = -1; g_ls.z_prev = 0; g_ls.run_z0 = 0; g_ls.clear_seen = false; }
static void get_bytes(uint32_t a, uint32_t n, uint8_t* dst);
// a LANDED call at or past the stop step: write its record (status 5, all else 0, its reads as zeros); true when skipped
static __declspec(noinline) bool landed_skip(FILE* out, const std::vector<std::pair<uint32_t, uint32_t>>& reads) {
    if (g_ls.stop_at < 0 || g_ls.k < g_ls.stop_at) return false;
    uint32_t head5[5] = {5, 0, 0, 0, 0}, zr[7] = {0};
    int32_t esp0 = 0;
    uint8_t fpu[12 + 80] = {0};                                  // fcw fsw ftw 0 0 mxcsr, then ST0..ST7
    fwrite(head5, 4, 5, out); fwrite(zr, 4, 7, out); fwrite(&esp0, 4, 1, out); fwrite(fpu, 1, sizeof fpu, out);
    for (auto& r : reads) { std::vector<uint8_t> zb(r.second, 0); fwrite(zb.data(), 1, r.second, out); }
    g_ls.k++;
    return true;
}
// after a LANDED call ran: update the landing state machine (phase 0 searching, 1 in an airborne run,
// 2 flight found and awaiting clear landing, 3 stop step known)
static void die(const char* why);
static __declspec(noinline) void landed_init() {
    const char* ls = getenv("NHOST_LANDED_STOP");
    if (!ls) return;
    if (!parse_landed(ls)) die("bad NHOST_LANDED_STOP (ground_va,flags_va,z_va,none,frame,extra,step)");
    printf("landed stop: ON (ground %#x, pm_flags %#x, z %#x, none %d, frame %u, extra %u, step %g)\n", g_ls.ground_va,
           g_ls.flags_va, g_ls.z_va, g_ls.none, g_ls.frame, g_ls.extra, g_ls.step);
}
static __declspec(noinline) void landed_step() {
    int32_t ground; uint32_t fl; float z;
    get_bytes(g_ls.ground_va, 4, (uint8_t*)&ground);
    get_bytes(g_ls.flags_va, 4, (uint8_t*)&fl);
    get_bytes(g_ls.z_va, 4, (uint8_t*)&z);
    bool g = ground != g_ls.none;
    bool clear = g && !(fl & 12);                // read3's ground: grounded, not mantling (4), not on a ladder (8)
    int k = g_ls.k;
    if (g_ls.phase == 0 && !g) {                 // an airborne run starts: z0 = the step before it (step 0 itself at k 0)
        g_ls.phase = 1; g_ls.run_start = k; g_ls.run_z0 = k > 0 ? g_ls.z_prev : z;
    } else if (g_ls.phase == 1 && g) {           // the run comes down here
        if (fabs((double)z - (double)g_ls.run_z0) > g_ls.step)
            // the flight (flight_start's). read3 gives it a landing only if it does not start at step 0 (dep 0 reads as
            // no flight) and a clear grounded step lies before it (its takeoff); otherwise this row never stops (4)
            g_ls.phase = (g_ls.run_start > 0 && g_ls.clear_seen) ? 2 : 4;
        else g_ls.phase = 0;                     // a blip: search on
    }
    if (g_ls.phase == 0 && clear) g_ls.clear_seen = true;      // only steps before the flight (phase 0) count
    if (g_ls.phase == 2 && clear) {              // read3's landing: the first clear grounded step after the flight starts
        g_ls.stop_at = (int)((k / g_ls.frame + 1 + g_ls.extra) * g_ls.frame);
        g_ls.phase = 3;
    }
    g_ls.z_prev = z;
    g_ls.k = k + 1;
}
// main's two hooks. Neither keeps a local of main's alive across the game call: testing `flags` after the call would
// hold it in an extra stack slot (shifting main's sub esp and ecx/edx by 4 bytes). The call's LANDED bit is kept in
// g_ls.cur instead. landed_pre: before the call (true: the call is skipped and its record written).
static __declspec(noinline) bool landed_pre(uint32_t flags, FILE* out, const std::vector<std::pair<uint32_t, uint32_t>>& reads) {
    if (!g_ls.on) return false;
    g_ls.cur = (flags & 8) != 0;
    if (flags & 1) landed_row_reset();
    return g_ls.cur && landed_skip(out, reads);
}
static __declspec(noinline) void landed_after() { if (g_ls.on && g_ls.cur) landed_step(); }
static uint16_t g_entry_cw;
static uint32_t g_entry_mx;
// What already sits low in the address space at entry (in case 0x400000 is already occupied before the C runtime runs):
// every region below 0x7000000, and the thread's stack and the process heap to name them by.
struct Region { uint32_t base, size, alloc_base, state, type, protect; };
static Region g_low[64];
static int g_nlow;
static uint32_t g_stack_base, g_stack_limit, g_stack_dealloc, g_heap;

extern "C" DWORD __cdecl mainCRTStartup(void*);

// ----- 1. before the C runtime
static void probe_and_reserve() {
    for (uint32_t a = 0x10000; a < 0x7000000 && g_nlow < 64;) {
        MEMORY_BASIC_INFORMATION m;
        if (!VirtualQuery((void*)(uintptr_t)a, &m, sizeof m)) break;
        if (m.State != MEM_FREE)
            g_low[g_nlow++] = {(uint32_t)(uintptr_t)m.BaseAddress, (uint32_t)m.RegionSize,
                               (uint32_t)(uintptr_t)m.AllocationBase, m.State, m.Type, m.Protect};
        a = (uint32_t)(uintptr_t)m.BaseAddress + (uint32_t)m.RegionSize;
    }
    uint32_t sb, sl, sd, peb;
    __asm { mov eax, fs:[4] }
    __asm { mov sb, eax }
    __asm { mov eax, fs:[8] }
    __asm { mov sl, eax }
    __asm { mov eax, fs:[0xE0C] }
    __asm { mov sd, eax }
    __asm { mov eax, fs:[0x30] }
    __asm { mov peb, eax }
    g_stack_base = sb; g_stack_limit = sl; g_stack_dealloc = sd;
    g_heap = *(uint32_t*)(uintptr_t)(peb + 0x18);
    {   // the image range: it must be this exe's own .game section, one image region from 0x401000 to 0x6C46000
        Range& r = g_ranges[0];
        MEMORY_BASIC_INFORMATION m;
        bool ours = (uintptr_t)g_game_span == r.lo && VirtualQuery((void*)(uintptr_t)r.lo, &m, sizeof m) &&
                    m.Type == MEM_IMAGE && (uintptr_t)m.AllocationBase == IMAGE_BASE &&
                    (uintptr_t)m.BaseAddress + m.RegionSize >= r.hi;
        r.was_free = ours; g_reserved[0] = ours;
        if (!ours) { r.first_taken = (uint32_t)(uintptr_t)g_game_span; r.taken_type = m.Type; r.taken_state = m.State; }
    }
    for (int i = 1; i < 4; i++) {
        Range& r = g_ranges[i];
        MEMORY_BASIC_INFORMATION m0;
        if (VirtualQuery((void*)(uintptr_t)r.lo, &m0, sizeof m0) && m0.State == MEM_RESERVE &&
            (uintptr_t)m0.AllocationBase == r.lo && (uintptr_t)m0.BaseAddress + m0.RegionSize >= r.hi) {
            r.was_free = true; g_reserved[i] = true; g_by_parent[i] = true;   // the launching parent reserved it
            continue;
        }
        r.was_free = true;
        for (uint32_t a = r.lo; a < r.hi;) {
            MEMORY_BASIC_INFORMATION m;
            if (!VirtualQuery((void*)(uintptr_t)a, &m, sizeof m)) { r.was_free = false; r.first_taken = a; break; }
            if (m.State != MEM_FREE) {
                r.was_free = false; r.first_taken = a; r.taken_state = m.State; r.taken_type = m.Type; break;
            }
            a = (uint32_t)(uintptr_t)m.BaseAddress + (uint32_t)m.RegionSize;
        }
        if (r.was_free)
            g_reserved[i] = VirtualAlloc((void*)(uintptr_t)r.lo, r.hi - r.lo, MEM_RESERVE, PAGE_NOACCESS) ==
                            (void*)(uintptr_t)r.lo;
    }
}

extern "C" DWORD WINAPI early_entry(void* peb) {
    uint16_t cw; uint32_t mx;
    __asm { fnstcw cw }
    __asm { stmxcsr mx }
    g_entry_cw = cw; g_entry_mx = mx;
    probe_and_reserve();
    return mainCRTStartup(peb);
}

// ----- the call trampoline (numeric offsets of CallIn below)
#pragma pack(push, 1)
struct CallIn {              // offsets: target 0, regs 4 (eax ecx edx ebx esi edi ebp), fcw 32, mxcsr 36,
    uint32_t target;         // nargs 40, args 44
    uint32_t regs[7];
    uint16_t fcw, z;
    uint32_t mxcsr;
    uint32_t nargs;
    uint32_t args[64];
};
#pragma pack(pop)

extern "C" {
CallIn* g_in;
uint32_t g_out_regs[7];
uint32_t g_esp_save, g_esp_args, g_esp_after, g_target, g_tmp, g_seh_save;
uint32_t g_status, g_fault_eip, g_fault_kind, g_fault_addr, g_trap_slot;
volatile LONG g_in_call;
uint16_t g_host_cw = 0x27F;
uint32_t g_host_mx = 0x1F80;
__declspec(align(16)) uint8_t g_fx[512];
}

extern "C" __declspec(naked) void tramp_recover() {
    __asm {
        fninit
        fldcw g_host_cw
        ldmxcsr g_host_mx
        mov esp, g_esp_save
        mov eax, g_seh_save
        mov fs:[0], eax
        popad
        ret
    }
}

extern "C" __declspec(naked) void tramp() {
    __asm {
        pushad
        mov eax, fs:[0]
        mov g_seh_save, eax
        mov g_esp_save, esp
        mov eax, g_in
        mov ecx, [eax + 40]
    push_loop:
        test ecx, ecx
        jz pushed
        push dword ptr [eax + 40 + ecx * 4]
        dec ecx
        jmp push_loop
    pushed:
        mov g_esp_args, esp
        mov ecx, [eax]
        mov g_target, ecx
        fninit
        fldcw word ptr [eax + 32]
        ldmxcsr dword ptr [eax + 36]
        mov ecx, [eax + 8]
        mov edx, [eax + 12]
        mov ebx, [eax + 16]
        mov esi, [eax + 20]
        mov edi, [eax + 24]
        mov ebp, [eax + 28]
        mov eax, [eax + 4]
        call dword ptr [g_target]
        mov g_tmp, eax
        mov g_esp_after, esp
        fxsave g_fx
        mov eax, g_tmp
        mov g_out_regs[0], eax
        mov g_out_regs[4], ecx
        mov g_out_regs[8], edx
        mov g_out_regs[12], ebx
        mov g_out_regs[16], esi
        mov g_out_regs[20], edi
        mov g_out_regs[24], ebp
        mov g_status, 0
        jmp tramp_recover
    }
}

// The IAT trap: each slot's stub pushes its slot address and jumps here, with the game's return address under it.
extern "C" __declspec(naked) void trap_entry() {
    __asm {
        pop eax
        mov g_trap_slot, eax
        mov eax, [esp]
        mov g_fault_eip, eax
        mov g_status, 2
        jmp tramp_recover
    }
}

// ----- the zero-fill part of .data: page states 0 closed, 1 host-supplied, 2 request-supplied, 3 opened by the game
static const uint32_t BSS_PAGE_LO = 0x8D6000, BSS_HI = 0x6C2D000, NBSS = (BSS_HI - BSS_PAGE_LO) / 0x1000;
static uint8_t g_bss[NBSS];
struct Touch { uint32_t call, page, eip, addr, kind; };
static Touch* g_touch;
static uint32_t g_ntouch, g_touch_cap = 1 << 20, g_call_index;
static uint32_t* g_game_open;
static uint32_t g_ngame_open;
static bool g_strict;                // the call's STRICT flag: a first-touch READ stops the call
static bool in_bss(uint32_t a) { return a >= BSS_PAGE_LO && a < BSS_HI; }
static void bss_protect(uint32_t i, DWORD prot) {
    DWORD o;
    VirtualProtect((void*)(uintptr_t)(BSS_PAGE_LO + (i << 12)), 0x1000, prot, &o);
}
// GUARDED PAGES: the zero-fill part of .data, every extra range, and the fixed dump reserve use one state byte per
// page as above. Keeping the reserve and extra ranges no-access by default ensures reads of unwritten bytes (such as
// world leaf-brush lists absent from a DUMP) fault instead of silently returning 0: the first touch of an unwritten
// page is logged and opened (or stops the call under STRICT), and an instruction fetch from a closed page always
// stops. Note that a partly written page is open whole; within such a page only a byte-level emulator log sees an
// unsupplied byte (e.g., weapon 28's block ends at 0x3A87113C in the same page as attachment data at 0x3A871CA0).
struct Guard { uint32_t lo, hi; DWORD open; uint8_t* st; };
static std::vector<Guard> g_guard;   // [0] is .data's zero-fill part (g_bss)
static Guard* guard_of(uint32_t a) {
    for (Guard& g : g_guard) if (a >= g.lo && a < g.hi) return &g;
    return nullptr;
}
static void page_protect(uint32_t page, DWORD prot) {
    DWORD o;
    VirtualProtect((void*)(uintptr_t)page, 0x1000, prot, &o);
}

static LONG CALLBACK veh(EXCEPTION_POINTERS* ep) {
    if (!g_in_call) return EXCEPTION_CONTINUE_SEARCH;
    EXCEPTION_RECORD* er = ep->ExceptionRecord;
    Guard* gd = (er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && er->NumberParameters >= 2)
                    ? guard_of((uint32_t)er->ExceptionInformation[1]) : nullptr;
    uint32_t eip = (uint32_t)(uintptr_t)er->ExceptionAddress;
    if (gd && eip != (uint32_t)er->ExceptionInformation[1]) {   // a data access, not a fetch of the page itself
        uint32_t a = (uint32_t)er->ExceptionInformation[1], page = a & ~0xFFFu, i = (page - gd->lo) >> 12;
        if (gd->st[i] == 0 && g_strict && er->ExceptionInformation[0] == 0) {   // STRICT: an unsupplied read stops
            if (g_ntouch < g_touch_cap) g_touch[g_ntouch++] = {g_call_index, page, eip, a, 0};
            g_status = 1; g_fault_kind = 0; g_fault_addr = a;
            g_fault_eip = eip;
            ep->ContextRecord->Eip = (DWORD)(uintptr_t)&tramp_recover;
            return EXCEPTION_CONTINUE_EXECUTION;
        }
        if (gd->st[i] == 0) {                // a first touch of a closed page: open it, log it, run the instruction again
            page_protect(page, gd->open);
            gd->st[i] = 3;
            g_game_open[g_ngame_open++] = page;
            if (g_ntouch < g_touch_cap)
                g_touch[g_ntouch++] = {g_call_index, page, eip, a, (uint32_t)er->ExceptionInformation[0]};
            return EXCEPTION_CONTINUE_EXECUTION;
        }
    }
    if (er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && er->NumberParameters >= 2) {
        g_status = 1; g_fault_kind = (uint32_t)er->ExceptionInformation[0];
        g_fault_addr = (uint32_t)er->ExceptionInformation[1];
    } else {
        g_status = 3; g_fault_kind = 0; g_fault_addr = er->ExceptionCode;
    }
    g_fault_eip = (uint32_t)(uintptr_t)er->ExceptionAddress;
    ep->ContextRecord->Eip = (DWORD)(uintptr_t)&tramp_recover;
    return EXCEPTION_CONTINUE_EXECUTION;
}

// ----- helpers
static void die(const char* why) { fprintf(stderr, "REFUSED: %s\n", why); exit(2); }

static std::vector<uint8_t> read_file(const char* path) {
    FILE* f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(2); }
    std::vector<uint8_t> b;
    uint8_t buf[1 << 16];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) b.insert(b.end(), buf, buf + n);
    fclose(f);
    return b;
}

static std::string sha256_hex(const std::vector<uint8_t>& b) {
    BCRYPT_ALG_HANDLE alg; BCRYPT_HASH_HANDLE h; uint8_t d[32];
    BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, nullptr, 0);
    BCryptCreateHash(alg, &h, nullptr, 0, nullptr, 0, 0);
    BCryptHashData(h, (PUCHAR)b.data(), (ULONG)b.size(), 0);
    BCryptFinishHash(h, d, 32, 0);
    BCryptDestroyHash(h); BCryptCloseAlgorithmProvider(alg, 0);
    char s[65];
    for (int i = 0; i < 32; i++) sprintf(s + 2 * i, "%02x", d[i]);
    return std::string(s, 64);
}

static uint32_t rd32(const std::vector<uint8_t>& b, size_t o) { uint32_t v; memcpy(&v, &b[o], 4); return v; }
static uint16_t rd16(const std::vector<uint8_t>& b, size_t o) { uint16_t v; memcpy(&v, &b[o], 2); return v; }

struct Sec { char name[9]; uint32_t va, vsz, raw, rsz, ch; };
static std::vector<Sec> g_secs;

static bool in_committed(uint32_t a, uint32_t n) {
    uint64_t e = (uint64_t)a + n;
    if (a >= SCRATCH && e <= SCRATCH + SCRATCH_LEN) return true;
    if (a >= DUMP_LO && e <= DUMP_HI) return true;
    if (a >= IMAGE_BASE && e <= IMAGE_END) return true;
    for (const Extra& x : g_extra) if (a >= x.lo && e <= x.hi) return true;
    return false;
}

// Writes (src non-null: supplied) and clears (src null: zero-filled, not supplied) page by page. A zero-fill .data
// page a request writes becomes request-supplied and stays open; a cleared one is closed again. Elsewhere the old
// protection is restored after the copy (a request may patch .text or .rdata, for example with an int3).
static bool g_base;                  // the call's BASE flag: zero-fill pages it writes stay open like the host's
static void put_bytes(uint32_t a, uint32_t n, const uint8_t* src, bool supply) {
    uint32_t done = 0;
    while (done < n) {
        uint32_t at = a + done, page = at & ~0xFFFu, chunk = page + 0x1000 - at;
        if (chunk > n - done) chunk = n - done;
        if (Guard* gd = guard_of(at)) {
            uint32_t i = (page - gd->lo) >> 12;
            page_protect(page, gd->open);
            if (src) memcpy((void*)(uintptr_t)at, src + done, chunk); else memset((void*)(uintptr_t)at, 0, chunk);
            if (supply) gd->st[i] = (gd->st[i] == 1 || g_base) ? 1 : 2;
            else if (gd->st[i] != 1) { gd->st[i] = 0; page_protect(page, PAGE_NOACCESS); }
        } else {
            DWORD o;
            VirtualProtect((void*)(uintptr_t)page, 0x1000, PAGE_EXECUTE_READWRITE, &o);
            if (src) memcpy((void*)(uintptr_t)at, src + done, chunk); else memset((void*)(uintptr_t)at, 0, chunk);
            VirtualProtect((void*)(uintptr_t)page, 0x1000, o, &o);
        }
        done += chunk;
    }
}

// The host's own reads of results: a closed zero-fill page is opened read-only for the copy and closed again.
static void get_bytes(uint32_t a, uint32_t n, uint8_t* dst) {
    uint32_t done = 0;
    while (done < n) {
        uint32_t at = a + done, page = at & ~0xFFFu, chunk = page + 0x1000 - at;
        if (chunk > n - done) chunk = n - done;
        Guard* gd = guard_of(at);
        bool closed = gd && gd->st[(page - gd->lo) >> 12] == 0;
        if (closed) page_protect(page, PAGE_READONLY);
        memcpy(dst + done, (void*)(uintptr_t)at, chunk);
        if (closed) page_protect(page, PAGE_NOACCESS);
        done += chunk;
    }
}

// The host's own implicit-TLS index, from its PE TLS directory (none: -1).
static int host_tls_index() {
    uint8_t* me = (uint8_t*)GetModuleHandleA(nullptr);
    uint32_t pe = *(uint32_t*)(me + 0x3C);
    uint32_t rva = *(uint32_t*)(me + pe + 24 + 96 + 9 * 8), sz = *(uint32_t*)(me + pe + 24 + 96 + 9 * 8 + 4);
    if (!rva || !sz) return -1;
    uint32_t* dir = (uint32_t*)(me + rva);           // start, end, AddressOfIndex, callbacks, zerofill, ch
    return (int)*(uint32_t*)(uintptr_t)dir[2];
}

static int launch(int argc, char** argv, bool taken) {
    std::string ranges;
    if (argc == 7 && !strcmp(argv[2], "--ranges")) {
        if (!parse_ranges(argv[3])) { fprintf(stderr, "bad --ranges %s\n", argv[3]); return 2; }
        ranges = argv[3];
        argv += 2; argc -= 2;
    }
    if (argc != 5) { fprintf(stderr, "usage: nhost.exe --launch [--ranges lo-hi[:x],...] EXE REQ RES\n"); return 2; }
    char self[MAX_PATH];
    GetModuleFileNameA(nullptr, self, MAX_PATH);
    std::string cmd = std::string("\"") + self + "\" " + (ranges.empty() ? "" : "--ranges " + ranges + " ") + "\"" +
                      argv[2] + "\" \"" + argv[3] + "\" \"" + argv[4] + "\"";
    STARTUPINFOA si{}; si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    if (!CreateProcessA(self, &cmd[0], nullptr, nullptr, TRUE, CREATE_SUSPENDED, nullptr, nullptr, &si, &pi))
        die("CreateProcess");
    bool all = true;
    printf("launch: the child is suspended; the parent reserves");
    for (int i = 1; i < 4; i++) {
        Range& r = g_ranges[i];
        uint32_t size = (taken && i == 1) ? 0x10000 : r.hi - r.lo;   // the known-bad: only part of SCRATCH
        bool ok = VirtualAllocEx(pi.hProcess, (void*)(uintptr_t)r.lo, size, MEM_RESERVE, PAGE_NOACCESS) ==
                  (void*)(uintptr_t)r.lo;
        printf(" %s %s", r.name, ok ? "yes" : "NO");
        all = all && ok;
    }
    for (const Extra& x : g_extra) {
        bool ok = VirtualAllocEx(pi.hProcess, (void*)(uintptr_t)x.lo, x.hi - x.lo, MEM_RESERVE, PAGE_NOACCESS) ==
                  (void*)(uintptr_t)x.lo;
        printf(" extra %#x..%#x %s", x.lo, x.hi, ok ? "yes" : "NO");
        all = all && ok;
    }
    printf("\n");
    fflush(stdout);
    if (!all) { TerminateProcess(pi.hProcess, 3); die("the parent could not reserve a range in the child"); }
    ResumeThread(pi.hThread);
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD rc = 1;
    GetExitCodeProcess(pi.hProcess, &rc);
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
    return (int)rc;
}

int main(int argc, char** argv) {
    if (argc >= 2 && !strcmp(argv[1], "--launch")) return launch(argc, argv, false);
    if (argc >= 2 && !strcmp(argv[1], "--launch-taken")) return launch(argc, argv, true);
    if (argc == 6 && !strcmp(argv[1], "--ranges")) {
        if (!parse_ranges(argv[2])) { fprintf(stderr, "bad --ranges %s\n", argv[2]); return 2; }
        argv += 2; argc -= 2;
    }
    if (argc != 4) { fprintf(stderr, "usage: nhost.exe [--launch] [--ranges lo-hi[:x],...] EXE REQ RES\n"); return 2; }
    uint16_t main_cw; uint32_t main_mx;
    __asm { fnstcw main_cw }
    __asm { stmxcsr main_mx }
    printf("startup: x87 word at entry %#x, mxcsr %#x; after the C runtime %#x, %#x\n", g_entry_cw, g_entry_mx,
           main_cw, main_mx);
    printf("at entry: stack %#x..%#x (allocation %#x), process heap %#x; regions below 0x7000000:\n", g_stack_limit,
           g_stack_base, g_stack_dealloc, g_heap);
    for (int i = 0; i < g_nlow; i++) {
        const Region& r = g_low[i];
        const char* what = (r.alloc_base == g_stack_dealloc) ? "the thread's stack"
                         : (r.alloc_base == g_heap) ? "the process heap" : "";
        printf("  %#010x..%#010x alloc %#010x state %#x type %#x protect %#x %s\n", r.base, r.base + r.size,
               r.alloc_base, r.state, r.type, r.protect, what);
    }
    bool ok = true;
    for (int i = 0; i < 4; i++) {
        Range& r = g_ranges[i];
        printf("range %-7s %#010x..%#010x: %s", r.name, r.lo, r.hi,
               i == 0 ? (r.was_free ? "this exe's .game section" : "NOT this exe's .game section")
                      : g_by_parent[i] ? "reserved by the launching parent before this process ran"
                      : (r.was_free ? "free at entry" : "TAKEN"));
        if (!r.was_free) printf(" (first at %#x, state %#x, type %#x)", r.first_taken, r.taken_state, r.taken_type);
        printf(", reserved %s\n", g_reserved[i] ? "yes" : "NO");
        ok = ok && g_reserved[i];
    }
    if (!ok) die("a fixed range was taken before the C runtime ran; nothing was mapped");

    std::vector<uint8_t> b = read_file(argv[1]);
    std::string sha = sha256_hex(b);
    if (sha != DB3) die("the exe is not DB3");
    uint32_t pe = rd32(b, 0x3C);
    uint16_t nsec = rd16(b, pe + 6), optsz = rd16(b, pe + 20);
    if (rd32(b, pe + 24 + 28) != IMAGE_BASE) die("image base");
    // the header page stays the host's own (see the top of this file)
    for (int i = 0; i < nsec; i++) {
        size_t so = pe + 24 + optsz + 40 * i;
        Sec s{};
        memcpy(s.name, &b[so], 8);
        s.vsz = rd32(b, so + 8); s.va = IMAGE_BASE + rd32(b, so + 12); s.rsz = rd32(b, so + 16);
        s.raw = rd32(b, so + 20); s.ch = rd32(b, so + 36);
        uint32_t size = ((s.vsz > s.rsz ? s.vsz : s.rsz) + 0xFFF) & ~0xFFFu;
        DWORD o0;
        if (s.va < IMAGE_BASE + 0x1000 || s.va + size > IMAGE_END) die("a section outside .game");
        if (!VirtualProtect((void*)(uintptr_t)s.va, size, PAGE_READWRITE, &o0)) die("unprotect section");
        uint32_t n = s.vsz ? (s.rsz < s.vsz ? s.rsz : s.vsz) : s.rsz;
        memcpy((void*)(uintptr_t)s.va, &b[s.raw], n);
        g_secs.push_back(s);
    }
    // traps: the IAT is the import directory's first-thunk arrays; every nonzero slot gets its stub
    uint8_t* tp = (uint8_t*)VirtualAlloc((void*)(uintptr_t)TRAP_BASE, TRAP_LEN, MEM_COMMIT, PAGE_EXECUTE_READWRITE);
    if (!tp) die("commit traps");
    memset(tp, 0xCC, TRAP_LEN);
    uint32_t imp_rva = rd32(b, pe + 24 + 96 + 8);
    std::vector<uint32_t> slots;
    for (uint32_t k = 0;; k++) {
        uint32_t* d = (uint32_t*)(uintptr_t)(IMAGE_BASE + imp_rva + 20 * k);
        if (!d[3]) break;
        for (uint32_t* t = (uint32_t*)(uintptr_t)(IMAGE_BASE + d[4]); *t; t++) slots.push_back((uint32_t)(uintptr_t)t);
    }
    for (size_t i = 1; i < slots.size(); i++)        // insertion sort: ascending slot address, as ehproto numbers them
        for (size_t j = i; j > 0 && slots[j - 1] > slots[j]; j--) std::swap(slots[j - 1], slots[j]);
    if (slots.size() * 16 > TRAP_LEN) die("too many IAT slots for the trap page");
    for (size_t i = 0; i < slots.size(); i++) {
        uint8_t* st = tp + 16 * i;
        uint32_t at = TRAP_BASE + 16 * (uint32_t)i;
        st[0] = 0x68; memcpy(st + 1, &slots[i], 4);                 // push slot
        int32_t rel = (int32_t)((uintptr_t)&trap_entry - (at + 10));
        st[5] = 0xE9; memcpy(st + 6, &rel, 4);                      // jmp trap_entry
        *(uint32_t*)(uintptr_t)slots[i] = at;
    }
    *(uint32_t*)(uintptr_t)CRT_SSE2_LIBM = 1;
    *(uint32_t*)(uintptr_t)CRT_SSE2_FTOL = 1;
    // scratch and the game's TLS
    if (!VirtualAlloc((void*)(uintptr_t)SCRATCH, SCRATCH_LEN, MEM_COMMIT, PAGE_READWRITE)) die("commit scratch");
    if (!VirtualAlloc((void*)(uintptr_t)DUMP_LO, DUMP_HI - DUMP_LO, MEM_COMMIT, PAGE_READWRITE)) die("commit dump");
    for (const Extra& x : g_extra) {   // each must be the launching parent's reservation, whole
        MEMORY_BASIC_INFORMATION m;
        bool parent = VirtualQuery((void*)(uintptr_t)x.lo, &m, sizeof m) && m.State == MEM_RESERVE &&
                      (uintptr_t)m.AllocationBase == x.lo && (uintptr_t)m.BaseAddress + m.RegionSize >= x.hi;
        printf("range extra   %#010x..%#010x: %s", x.lo, x.hi, parent ? "reserved by the launching parent" : "NOT reserved");
        if (!parent) { printf("\n"); die("an extra range was not reserved by a launching parent"); }
        bool ok = VirtualAlloc((void*)(uintptr_t)x.lo, x.hi - x.lo, MEM_COMMIT,
                               x.x ? PAGE_EXECUTE_READWRITE : PAGE_READWRITE) == (void*)(uintptr_t)x.lo;
        printf(", committed %s%s\n", ok ? "yes" : "NO", x.x ? " (executable)" : "");
        if (!ok) die("commit an extra range");
    }
    const Sec* tls = nullptr;
    for (auto& s : g_secs) if (!strcmp(s.name, ".tls")) tls = &s;
    if (!tls) die("no .tls section");
    memcpy((void*)(uintptr_t)TLS_BLOCK, &b[tls->raw], TLS_TEMPLATE_LEN);
    int hidx = host_tls_index();
    uint32_t* oldv;
    __asm { mov eax, fs:[0x2c] }
    __asm { mov oldv, eax }
    if (hidx >= (int)TLS_INDEX) die("the host's own TLS index is 8 or more");
    uint32_t* nv = (uint32_t*)VirtualAlloc(nullptr, 0x1000, MEM_COMMIT, PAGE_READWRITE);
    for (int i = 0; i <= hidx; i++) nv[i] = oldv ? oldv[i] : 0;
    nv[TLS_INDEX] = TLS_BLOCK;
    __asm { mov eax, nv }
    __asm { mov fs:[0x2c], eax }
    *(uint32_t*)(uintptr_t)TLS_INDEX_SLOT = TLS_INDEX;
    printf("tls: host index %d, old vector %p, new vector %p, game index %u -> block %#x\n", hidx, (void*)oldv,
           (void*)nv, TLS_INDEX, TLS_BLOCK);
    // the PE's own protections
    DWORD old;
    for (auto& s : g_secs) {
        uint32_t size = ((s.vsz > s.rsz ? s.vsz : s.rsz) + 0xFFF) & ~0xFFFu;
        DWORD prot = (s.ch & 0x20000000) ? PAGE_EXECUTE_READ : (s.ch & 0x80000000) ? PAGE_READWRITE : PAGE_READONLY;
        if (!VirtualProtect((void*)(uintptr_t)s.va, size, prot, &old)) die("protect");
    }
    printf("image: %d sections, %zu IAT slots trapped, CRT flags set\n", nsec, slots.size());
    uint32_t nguard = NBSS + ((DUMP_HI - DUMP_LO) >> 12);
    for (const Extra& x : g_extra) nguard += (x.hi - x.lo) >> 12;
    g_touch = (Touch*)VirtualAlloc(nullptr, g_touch_cap * sizeof(Touch), MEM_COMMIT, PAGE_READWRITE);
    g_game_open = (uint32_t*)VirtualAlloc(nullptr, nguard * 4, MEM_COMMIT, PAGE_READWRITE);
    if (!g_touch || !g_game_open) die("touch log");
    if (!VirtualProtect((void*)(uintptr_t)BSS_PAGE_LO, BSS_HI - BSS_PAGE_LO, PAGE_NOACCESS, &old)) die("close bss");
    g_guard.push_back({BSS_PAGE_LO, BSS_HI, PAGE_READWRITE, g_bss});
    for (uint32_t a : {TLS_INDEX_SLOT, CRT_SSE2_LIBM, CRT_SSE2_FTOL}) {   // the pages the host's setup wrote
        uint32_t i = (a - BSS_PAGE_LO) >> 12;
        g_bss[i] = 1; bss_protect(i, PAGE_READWRITE);
    }
    printf("bss: %u pages 0x8D6000..0x6C2D000 closed; open by the host: the TLS index and CRT flag pages\n", NBSS);
    for (const Extra& x : g_extra) {   // closed too: a page opens when a request writes it
        if (!VirtualProtect((void*)(uintptr_t)x.lo, x.hi - x.lo, PAGE_NOACCESS, &old)) die("close an extra range");
        uint8_t* st = (uint8_t*)VirtualAlloc(nullptr, (x.hi - x.lo) >> 12, MEM_COMMIT, PAGE_READWRITE);
        if (!st) die("extra range page states");
        g_guard.push_back({x.lo, x.hi, x.x ? (DWORD)PAGE_EXECUTE_READWRITE : (DWORD)PAGE_READWRITE, st});
    }
    if (!g_extra.empty()) printf("extra ranges: %zu, every page closed until a request writes it\n", g_extra.size());
    {   // the dump reserve: closed too, so a DUMP array a world leaves out is a first touch, not a silent zero
        if (!VirtualProtect((void*)(uintptr_t)DUMP_LO, DUMP_HI - DUMP_LO, PAGE_NOACCESS, &old)) die("close the dump reserve");
        uint8_t* st = (uint8_t*)VirtualAlloc(nullptr, (DUMP_HI - DUMP_LO) >> 12, MEM_COMMIT, PAGE_READWRITE);
        if (!st) die("dump reserve page states");
        g_guard.push_back({DUMP_LO, DUMP_HI, PAGE_READWRITE, st});
        printf("dump: %u pages %#x..%#x closed until a request writes them\n", (DUMP_HI - DUMP_LO) >> 12, DUMP_LO, DUMP_HI);
    }
    AddVectoredExceptionHandler(1, veh);

    landed_init();                                               // OPT-IN (above); unset: no line printed, nothing changed

    // ----- requests
    std::vector<uint8_t> q = read_file(argv[2]);
    if (q.size() < 8 || memcmp(q.data(), "EHQ1", 4)) die("not a request file");
    uint32_t ncalls = rd32(q, 4);
    size_t p = 8;
    FILE* out = fopen(argv[3], "wb");
    if (!out) die("cannot write the result");
    fwrite("EHR1", 1, 4, out); fwrite(&ncalls, 4, 1, out);
    uint32_t returned = 0;
    for (uint32_t c = 0; c < ncalls; c++) {
        CallIn in{};
        in.target = rd32(q, p);
        for (int r = 0; r < 7; r++) in.regs[r] = rd32(q, p + 4 + 4 * r);
        in.fcw = rd16(q, p + 32); in.mxcsr = rd32(q, p + 36);
        p += 40;
        in.nargs = rd32(q, p);
        if (in.nargs > 64) die("more than 64 arguments");
        for (uint32_t i = 0; i < in.nargs; i++) in.args[i] = rd32(q, p + 4 + 4 * i);
        p += 4 + 4 * in.nargs;
        uint32_t nw = rd32(q, p); p += 4;
        std::vector<std::pair<uint32_t, uint32_t>> writes;       // (addr, len) with its bytes at q[off]
        std::vector<size_t> woff;
        for (uint32_t w = 0; w < nw; w++) {
            uint32_t a = rd32(q, p), n = rd32(q, p + 4);
            if (!in_committed(a, n)) die("a write outside the image and scratch");
            writes.push_back({a, n}); woff.push_back(p + 8);
            p += 8 + n;
        }
        uint32_t nr = rd32(q, p); p += 4;
        std::vector<std::pair<uint32_t, uint32_t>> reads;
        for (uint32_t r = 0; r < nr; r++) { reads.push_back({rd32(q, p), rd32(q, p + 4)}); p += 8; }
        uint32_t nc = rd32(q, p); p += 4;
        for (uint32_t k = 0; k < nc; k++) {                      // clears: zero-filled, NOT supplied
            uint32_t a = rd32(q, p), n = rd32(q, p + 4);
            p += 8;
            if (!in_committed(a, n)) die("a clear outside the image and scratch");
            put_bytes(a, n, nullptr, false);
        }
        uint32_t ns = rd32(q, p); p += 4;                       // restores: saved after the writes, put back after the reads
        std::vector<std::pair<uint32_t, uint32_t>> restores;
        for (uint32_t k = 0; k < ns; k++) {
            uint32_t a = rd32(q, p), n = rd32(q, p + 4);
            p += 8;
            if (!in_committed(a, n)) die("a restore outside the image and scratch");
            restores.push_back({a, n});
        }
        uint32_t flags = rd32(q, p); p += 4;
        // the landed stop (opt-in, above): FRESH starts a row; a LANDED call at or past the row's stop step is not run
        // and is written as status 5 with every other field 0 and its reads as zeros, the record's own size
        if (landed_pre(flags, out, reads)) continue;
        if (flags & 1)                                           // FRESH: close every request-supplied page again
            for (Guard& g : g_guard)
                for (uint32_t i = 0; i < ((g.hi - g.lo) >> 12); i++)
                    if (g.st[i] == 2) { g.st[i] = 0; page_protect(g.lo + (i << 12), PAGE_NOACCESS); }
        g_strict = (flags & 2) != 0;
        g_base = (flags & 4) != 0;
        for (size_t w = 0; w < writes.size(); w++) put_bytes(writes[w].first, writes[w].second, &q[woff[w]], true);
        std::vector<std::vector<uint8_t>> saved(restores.size());
        for (size_t k = 0; k < restores.size(); k++) {
            saved[k].resize(restores[k].second);
            get_bytes(restores[k].first, restores[k].second, saved[k].data());
        }
        g_call_index = c;

        g_in = &in;
        g_status = 0xFFFFFFFF; g_fault_eip = g_fault_kind = g_fault_addr = g_trap_slot = 0;
        memset(g_out_regs, 0, sizeof g_out_regs);
        memset(g_fx, 0, sizeof g_fx);
        InterlockedExchange(&g_in_call, 1);
        tramp();
        InterlockedExchange(&g_in_call, 0);
        int32_t esp_delta = 0;
        if (g_status == 0) { esp_delta = (int32_t)(g_esp_after - (g_esp_args + 4 * in.nargs)); returned++; }
        else { memset(g_out_regs, 0, sizeof g_out_regs); memset(g_fx, 0, sizeof g_fx); }
        uint32_t head[5] = {g_status, g_fault_eip, g_fault_kind, g_fault_addr, g_trap_slot};
        fwrite(head, 4, 5, out);
        fwrite(g_out_regs, 4, 7, out);
        fwrite(&esp_delta, 4, 1, out);
        uint16_t fcw = *(uint16_t*)&g_fx[0], fsw = *(uint16_t*)&g_fx[2];
        uint8_t ftw = g_fx[4], z8 = 0; uint16_t z16 = 0;
        uint32_t mx = *(uint32_t*)&g_fx[24];
        fwrite(&fcw, 2, 1, out); fwrite(&fsw, 2, 1, out); fwrite(&ftw, 1, 1, out); fwrite(&z8, 1, 1, out);
        fwrite(&z16, 2, 1, out); fwrite(&mx, 4, 1, out);
        for (int i = 0; i < 8; i++) fwrite(&g_fx[32 + 16 * i], 1, 10, out);
        for (uint32_t k = 0; k < g_ngame_open; k++) {           // the pages the game opened close again
            uint32_t page = g_game_open[k];
            Guard* gd = guard_of(page);
            page_protect(page, PAGE_NOACCESS);
            gd->st[(page - gd->lo) >> 12] = 0;
        }
        g_ngame_open = 0;
        for (auto& r : reads) {
            if (!in_committed(r.first, r.second)) die("a read outside the image and scratch");
            std::vector<uint8_t> buf(r.second);
            get_bytes(r.first, r.second, buf.data());
            fwrite(buf.data(), 1, r.second, out);
        }
        for (size_t k = 0; k < restores.size(); k++)               // undo the call's writes there, keep the supply
            put_bytes(restores[k].first, restores[k].second, saved[k].data(), true);
        landed_after();                                              // the landed stop's walk, after the step's reads
    }
    fclose(out);
    if (p != q.size()) die("request file has trailing bytes");
    std::string tp2 = std::string(argv[3]) + ".touch.tsv";
    FILE* tf = fopen(tp2.c_str(), "w");
    if (tf) {
        fprintf(tf, "call\tpage\tfirst_eip\taddr\tkind\n");
        for (uint32_t k = 0; k < g_ntouch; k++)
            fprintf(tf, "%u\t%#x\t%#x\t%#x\t%s\n", g_touch[k].call, g_touch[k].page, g_touch[k].eip, g_touch[k].addr,
                    g_touch[k].kind == 1 ? "write" : g_touch[k].kind == 8 ? "execute" : "read");
        fclose(tf);
    }
    printf("bss: %u first touches logged in %s\n", g_ntouch, tp2.c_str());
    printf("nhost: %u calls, %u returned\n", ncalls, returned);
    return 0;
}
