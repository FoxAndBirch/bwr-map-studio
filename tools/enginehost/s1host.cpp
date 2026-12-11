// Native interactive Pmove host (s1host.exe).
// Reuses nhost.cpp's exact PE layout (base 0x400000, .game 0x401000..0x6C46000, --launch parent
// reservation, DB3 SHA-256 check, IAT traps, VEH page guards, STRICT, fninit/fldcw/ldmxcsr).
// Leaves nhost.exe and n2replay.py untouched and bit-identical.
//
// Enforced invariants:
//   - stdin and stdout switched to _O_BINARY; ALL diagnostics strictly to stderr.
//   - FRESH page close on every INIT_ROW (nhost.cpp:745-748).
//   - TLS_BLOCK+4 = BGS_VA written before every Pmove call.
//   - ps.speed written before every Pmove call.
//   - BGS_VA save/restore around every Pmove call when restore_bgs != 0.
//   - g_game_open page re-close after EVERY Pmove call.
//   - Exact 44-byte oldcmd carry and exact float32/x87 angle_to_cmd.
//
// Usage:
//   s1host.exe --launch [--ranges lo-hi[:x],...] EXE BASE_EHQ1
//   s1host.exe [--ranges lo-hi[:x],...] EXE BASE_EHQ1
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#include <fcntl.h>
#include <io.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#pragma comment(lib, "bcrypt.lib")

static const uint32_t IMAGE_BASE = 0x400000, IMAGE_END = 0x6C46000;
static const uint32_t TLS_INDEX_SLOT = 0x6C28E70, CRT_SSE2_LIBM = 0x6C2BDBC, CRT_SSE2_FTOL = 0x6C2BDC0;
static const uint32_t SCRATCH = 0x20000000, SCRATCH_LEN = 0x100000, TLS_BLOCK = SCRATCH + 0xFF000;
static const uint32_t TRAP_BASE = 0x23000000, TRAP_LEN = 0x2000;
static const uint32_t DUMP_LO = 0x36E00000, DUMP_HI = 0x37800000;
static const uint32_t TLS_INDEX = 8, TLS_TEMPLATE_LEN = 36;
static const char* DB3 = "db3e87dcee15a172d393a32cd79159fd07bfef8b318a1e9bf3cf5fc98734bde2";
static const uint32_t PS_COPY_SIZE = 0x3800;
static const uint32_t PMOVE_SIZE = 0x138;
static const uint32_t STEP_READ_SIZE = 0x240;

struct Range { uint32_t lo, hi; const char* name; bool was_free; uint32_t first_taken, taken_state, taken_type; };
#pragma bss_seg(".game")
char g_game_span[IMAGE_END - IMAGE_BASE - 0x1000];
#pragma bss_seg()
static Range g_ranges[] = {
    {IMAGE_BASE + 0x1000, IMAGE_END, "image", false, 0, 0, 0},
    {SCRATCH, SCRATCH + SCRATCH_LEN, "scratch", false, 0, 0, 0},
    {TRAP_BASE, TRAP_BASE + TRAP_LEN, "traps", false, 0, 0, 0},
    {DUMP_LO, DUMP_HI, "dump", false, 0, 0, 0},
};
static bool g_reserved[4], g_by_parent[4];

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
        if ((lo & 0xFFFF) || (hi & 0xFFFF) || hi <= lo) return false;
        for (const Range& r : g_ranges) if (lo < r.hi && r.lo < hi) return false;
        for (const Extra& o : g_extra) if (lo < o.hi && o.lo < hi) return false;
        g_extra.push_back({(uint32_t)lo, (uint32_t)hi, x});
        if (*e == ',') e++; else if (*e) return false;
        s = e;
    }
    return true;
}

static uint16_t g_entry_cw;
static uint32_t g_entry_mx;
struct Region { uint32_t base, size, alloc_base, state, type, protect; };
static Region g_low[64];
static int g_nlow;
static uint32_t g_stack_base, g_stack_limit, g_stack_dealloc, g_heap;

extern "C" DWORD __cdecl mainCRTStartup(void*);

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
    {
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
            r.was_free = true; g_reserved[i] = true; g_by_parent[i] = true;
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

#pragma pack(push, 1)
struct CallIn {
    uint32_t target;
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

static const uint32_t BSS_PAGE_LO = 0x8D6000, BSS_HI = 0x6C2D000, NBSS = (BSS_HI - BSS_PAGE_LO) / 0x1000;
static uint8_t g_bss[NBSS];
struct Touch { uint32_t call, page, eip, addr, kind; };
static Touch* g_touch;
static uint32_t g_ntouch, g_touch_cap = 1 << 20, g_call_index;
static uint32_t* g_game_open;
static uint32_t g_ngame_open;
static bool g_strict;

struct Guard { uint32_t lo, hi; DWORD open; uint8_t* st; };
static std::vector<Guard> g_guard;
static Guard* guard_of(uint32_t a) {
    for (Guard& g : g_guard) if (a >= g.lo && a < g.hi) return &g;
    return nullptr;
}
static void page_protect(uint32_t page, DWORD prot) {
    DWORD o;
    VirtualProtect((void*)(uintptr_t)page, 0x1000, prot, &o);
}
static void bss_protect(uint32_t i, DWORD prot) { page_protect(BSS_PAGE_LO + (i << 12), prot); }

static LONG CALLBACK veh(EXCEPTION_POINTERS* ep) {
    if (!g_in_call) return EXCEPTION_CONTINUE_SEARCH;
    EXCEPTION_RECORD* er = ep->ExceptionRecord;
    Guard* gd = (er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && er->NumberParameters >= 2)
                    ? guard_of((uint32_t)er->ExceptionInformation[1]) : nullptr;
    uint32_t eip = (uint32_t)(uintptr_t)er->ExceptionAddress;
    if (gd && eip != (uint32_t)er->ExceptionInformation[1]) {
        uint32_t a = (uint32_t)er->ExceptionInformation[1], page = a & ~0xFFFu, i = (page - gd->lo) >> 12;
        if (gd->st[i] == 0 && g_strict && er->ExceptionInformation[0] == 0) {
            if (g_ntouch < g_touch_cap) g_touch[g_ntouch++] = {g_call_index, page, eip, a, 0};
            g_status = 1; g_fault_kind = 0; g_fault_addr = a;
            g_fault_eip = eip;
            ep->ContextRecord->Eip = (DWORD)(uintptr_t)&tramp_recover;
            return EXCEPTION_CONTINUE_EXECUTION;
        }
        if (gd->st[i] == 0) {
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

static void die(const char* why) { fprintf(stderr, "REFUSED: %s\n", why); fflush(stderr); exit(2); }

static std::vector<uint8_t> read_file(const char* path) {
    FILE* f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); fflush(stderr); exit(2); }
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
static uint32_t u32_at(const uint8_t* p, size_t o) { uint32_t v; memcpy(&v, p + o, 4); return v; }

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

static bool g_base;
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

static void close_fresh_pages() {
    for (Guard& g : g_guard)
        for (uint32_t i = 0; i < ((g.hi - g.lo) >> 12); i++)
            if (g.st[i] == 2) { g.st[i] = 0; page_protect(g.lo + (i << 12), PAGE_NOACCESS); }
}

static void reclose_game_open() {
    for (uint32_t k = 0; k < g_ngame_open; k++) {
        uint32_t page = g_game_open[k];
        Guard* gd = guard_of(page);
        page_protect(page, PAGE_NOACCESS);
        gd->st[(page - gd->lo) >> 12] = 0;
    }
    g_ngame_open = 0;
}

static int host_tls_index() {
    uint8_t* me = (uint8_t*)GetModuleHandleA(nullptr);
    uint32_t pe = *(uint32_t*)(me + 0x3C);
    uint32_t rva = *(uint32_t*)(me + pe + 24 + 96 + 9 * 8), sz = *(uint32_t*)(me + pe + 24 + 96 + 9 * 8 + 4);
    if (!rva || !sz) return -1;
    uint32_t* dir = (uint32_t*)(me + rva);
    return (int)*(uint32_t*)(uintptr_t)dir[2];
}

// Convert view angle delta to 16-bit usercmd angle (float32 subtraction, double scale, lround, & 0xFFFF).
static int32_t angle_to_cmd(float view, float delta) {
    float diff = view - delta;
    double x = (double)diff * (65536.0 / 360.0);
    int64_t r = (x >= 0.0) ? (int64_t)std::floor(x + 0.5) : -(int64_t)std::floor(-x + 0.5);
    return (int32_t)(r & 0xFFFF);
}

// Pack 104-byte MOVE_STEP record from playerState buffer.
static void pack_move_step(const uint8_t* s, uint32_t seq_before, uint32_t num_touch, uint8_t out[104]) {
    uint32_t seq_after = u32_at(s, 0xFC);
    uint32_t n = seq_after - seq_before;
    uint32_t shown = n < 4u ? n : 4u;
    uint16_t ev[4] = {0, 0, 0, 0};
    uint32_t pa[4] = {0, 0, 0, 0};
    for (uint32_t k = 0; k < shown; k++) {
        uint32_t slot = (seq_after - shown + k) & 3u;
        uint32_t e = u32_at(s, 0x100 + 4 * slot);
        ev[k] = (uint16_t)(e > 0xFFFFu ? 0xFFFFu : e);
        pa[k] = u32_at(s, 0x110 + 4 * slot);
    }
    memcpy(out + 0,  s + 0x00, 4);    // command_time
    memcpy(out + 4,  s + 0x1C, 12);   // origin
    memcpy(out + 16, s + 0x28, 12);   // velocity
    memcpy(out + 28, s + 0x158, 12);  // view
    memcpy(out + 40, s + 0x0C, 4);    // pm_flags
    memcpy(out + 44, s + 0x04, 4);    // pm_type
    memcpy(out + 48, s + 0x08, 4);    // pm_time
    memcpy(out + 52, s + 0xF8, 4);    // stance_bits
    memcpy(out + 56, s + 0x238, 4);   // mantle_flags
    memcpy(out + 60, s + 0x6C, 4);    // ground_entity
    memcpy(out + 64, s + 0x70, 12);   // ladder_normal
    uint16_t n16 = (uint16_t)(n > 0xFFFFu ? 0xFFFFu : n);
    uint16_t nt16 = (uint16_t)(num_touch > 0xFFFFu ? 0xFFFFu : num_touch);
    memcpy(out + 76, &n16, 2);
    memcpy(out + 78, &nt16, 2);
    memcpy(out + 80, ev, 8);
    memcpy(out + 88, pa, 16);
}

static bool read_exact(void* dst, size_t n) {
    uint8_t* p = (uint8_t*)dst;
    size_t got = 0;
    while (got < n) {
        size_t r = fread(p + got, 1, n - got, stdin);
        if (r == 0) return false;
        got += r;
    }
    return true;
}

static void write_exact(const void* src, size_t n) {
    if (fwrite(src, 1, n, stdout) != n) die("stdout write failed");
}

static int launch(int argc, char** argv) {
    std::string ranges;
    if (argc == 6 && !strcmp(argv[2], "--ranges")) {
        if (!parse_ranges(argv[3])) { fprintf(stderr, "bad --ranges %s\n", argv[3]); return 2; }
        ranges = argv[3];
        argv += 2; argc -= 2;
    }
    if (argc != 4) { fprintf(stderr, "usage: s1host.exe --launch [--ranges lo-hi[:x],...] EXE BASE_EHQ1\n"); return 2; }
    char self[MAX_PATH];
    GetModuleFileNameA(nullptr, self, MAX_PATH);
    std::string cmd = std::string("\"") + self + "\" " + (ranges.empty() ? "" : "--ranges " + ranges + " ") + "\"" +
                      argv[2] + "\" \"" + argv[3] + "\"";
    STARTUPINFOA si{};
    si.cb = sizeof si;
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
    si.hStdOutput = GetStdHandle(STD_OUTPUT_HANDLE);
    si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
    PROCESS_INFORMATION pi{};
    if (!CreateProcessA(self, &cmd[0], nullptr, nullptr, TRUE, CREATE_SUSPENDED | CREATE_NO_WINDOW,
                        nullptr, nullptr, &si, &pi))
        die("CreateProcess");
    bool all = true;
    fprintf(stderr, "s1host launch: reserving ranges in suspended child:");
    for (int i = 1; i < 4; i++) {
        Range& r = g_ranges[i];
        bool ok = VirtualAllocEx(pi.hProcess, (void*)(uintptr_t)r.lo, r.hi - r.lo, MEM_RESERVE, PAGE_NOACCESS) ==
                  (void*)(uintptr_t)r.lo;
        fprintf(stderr, " %s=%s", r.name, ok ? "ok" : "NO");
        all = all && ok;
    }
    for (const Extra& x : g_extra) {
        bool ok = VirtualAllocEx(pi.hProcess, (void*)(uintptr_t)x.lo, x.hi - x.lo, MEM_RESERVE, PAGE_NOACCESS) ==
                  (void*)(uintptr_t)x.lo;
        fprintf(stderr, " extra(%#x..%#x)=%s", x.lo, x.hi, ok ? "ok" : "NO");
        all = all && ok;
    }
    fprintf(stderr, "\n");
    fflush(stderr);
    if (!all) { TerminateProcess(pi.hProcess, 3); die("parent could not reserve a range in child"); }
    ResumeThread(pi.hThread);
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD rc = 1;
    GetExitCodeProcess(pi.hProcess, &rc);
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
    return (int)rc;
}

static void run_base_ehq1(const char* path) {
    std::vector<uint8_t> q = read_file(path);
    if (q.size() < 8 || memcmp(q.data(), "EHQ1", 4)) die("BASE_EHQ1 is not EHQ1");
    uint32_t ncalls = rd32(q, 4);
    size_t p = 8;
    for (uint32_t c = 0; c < ncalls; c++) {
        CallIn in{};
        in.target = rd32(q, p);
        for (int r = 0; r < 7; r++) in.regs[r] = rd32(q, p + 4 + 4 * r);
        in.fcw = rd16(q, p + 32); in.mxcsr = rd32(q, p + 36);
        p += 40;
        in.nargs = rd32(q, p);
        if (in.nargs > 64) die("base call >64 args");
        for (uint32_t i = 0; i < in.nargs; i++) in.args[i] = rd32(q, p + 4 + 4 * i);
        p += 4 + 4 * in.nargs;
        uint32_t nw = rd32(q, p); p += 4;
        std::vector<std::pair<uint32_t, uint32_t>> writes;
        std::vector<size_t> woff;
        for (uint32_t w = 0; w < nw; w++) {
            uint32_t a = rd32(q, p), n = rd32(q, p + 4);
            if (!in_committed(a, n)) die("base write outside committed");
            writes.push_back({a, n}); woff.push_back(p + 8);
            p += 8 + n;
        }
        uint32_t nr = rd32(q, p); p += 4 + 8 * nr;
        uint32_t nc = rd32(q, p); p += 4;
        for (uint32_t k = 0; k < nc; k++) {
            uint32_t a = rd32(q, p), n = rd32(q, p + 4); p += 8;
            if (!in_committed(a, n)) die("base clear outside committed");
            put_bytes(a, n, nullptr, false);
        }
        uint32_t ns = rd32(q, p); p += 4;
        std::vector<std::pair<uint32_t, uint32_t>> restores;
        for (uint32_t k = 0; k < ns; k++) {
            uint32_t a = rd32(q, p), n = rd32(q, p + 4); p += 8;
            if (!in_committed(a, n)) die("base restore outside committed");
            restores.push_back({a, n});
        }
        uint32_t flags = rd32(q, p); p += 4;
        if (flags & 1) close_fresh_pages();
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
        reclose_game_open();
        for (size_t k = 0; k < restores.size(); k++)
            put_bytes(restores[k].first, restores[k].second, saved[k].data(), true);
        if (g_status != 0) {
            fprintf(stderr, "REFUSED: base call %u failed status=%u eip=%#x kind=%u addr=%#x slot=%#x\n",
                    c, g_status, g_fault_eip, g_fault_kind, g_fault_addr, g_trap_slot);
            fflush(stderr);
            exit(2);
        }
    }
    if (p != q.size()) die("BASE_EHQ1 has trailing bytes");
    fprintf(stderr, "s1host: base init complete (%u calls ok)\n", ncalls);
    fflush(stderr);
}

#pragma pack(push, 1)
struct InitRowMsg {
    uint32_t stub_va, copy_va, pm_va, bgs_va, bgs_len, restore_bgs;
    uint32_t pm_mask, speed, fcw, mxcsr, flags;
    uint8_t ent58[8];
    uint8_t oldcmd[44];
    uint8_t cmd_tpl[44];
    uint32_t ps_len;
};
struct StepCmd {
    int32_t msec;
    int8_t fwd;
    int8_t right;
    uint16_t pad;
    uint32_t buttons;
    float view[3];
};
struct StepReplyHead {
    uint32_t done_steps, last_status, fault_eip, fault_kind, fault_addr, trap_slot;
};
struct StepOutRec {
    uint8_t move_step[104];
    int32_t sprint_words[5];
};
#pragma pack(pop)

int main(int argc, char** argv) {
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
    if (argc >= 2 && !strcmp(argv[1], "--launch")) return launch(argc, argv);
    if (argc == 5 && !strcmp(argv[1], "--ranges")) {
        if (!parse_ranges(argv[2])) { fprintf(stderr, "bad --ranges %s\n", argv[2]); return 2; }
        argv += 2; argc -= 2;
    }
    if (argc != 3) { fprintf(stderr, "usage: s1host.exe [--launch] [--ranges lo-hi[:x],...] EXE BASE_EHQ1\n"); return 2; }

    bool ok = true;
    for (int i = 0; i < 4; i++) ok = ok && g_reserved[i];
    if (!ok) die("a fixed range was taken before CRT startup");

    std::vector<uint8_t> b = read_file(argv[1]);
    if (sha256_hex(b) != DB3) die("exe is not DB3");
    uint32_t pe = rd32(b, 0x3C);
    uint16_t nsec = rd16(b, pe + 6), optsz = rd16(b, pe + 20);
    if (rd32(b, pe + 24 + 28) != IMAGE_BASE) die("image base");
    for (int i = 0; i < nsec; i++) {
        size_t so = pe + 24 + optsz + 40 * i;
        Sec s{};
        memcpy(s.name, &b[so], 8);
        s.vsz = rd32(b, so + 8); s.va = IMAGE_BASE + rd32(b, so + 12); s.rsz = rd32(b, so + 16);
        s.raw = rd32(b, so + 20); s.ch = rd32(b, so + 36);
        uint32_t size = ((s.vsz > s.rsz ? s.vsz : s.rsz) + 0xFFF) & ~0xFFFu;
        DWORD o0;
        if (s.va < IMAGE_BASE + 0x1000 || s.va + size > IMAGE_END) die("section outside .game");
        if (!VirtualProtect((void*)(uintptr_t)s.va, size, PAGE_READWRITE, &o0)) die("unprotect section");
        uint32_t n = s.vsz ? (s.rsz < s.vsz ? s.rsz : s.vsz) : s.rsz;
        memcpy((void*)(uintptr_t)s.va, &b[s.raw], n);
        g_secs.push_back(s);
    }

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
    for (size_t i = 1; i < slots.size(); i++)
        for (size_t j = i; j > 0 && slots[j - 1] > slots[j]; j--) std::swap(slots[j - 1], slots[j]);
    if (slots.size() * 16 > TRAP_LEN) die("too many IAT slots");
    for (size_t i = 0; i < slots.size(); i++) {
        uint8_t* st = tp + 16 * i;
        uint32_t at = TRAP_BASE + 16 * (uint32_t)i;
        st[0] = 0x68; memcpy(st + 1, &slots[i], 4);
        int32_t rel = (int32_t)((uintptr_t)&trap_entry - (at + 10));
        st[5] = 0xE9; memcpy(st + 6, &rel, 4);
        *(uint32_t*)(uintptr_t)slots[i] = at;
    }
    *(uint32_t*)(uintptr_t)CRT_SSE2_LIBM = 1;
    *(uint32_t*)(uintptr_t)CRT_SSE2_FTOL = 1;

    if (!VirtualAlloc((void*)(uintptr_t)SCRATCH, SCRATCH_LEN, MEM_COMMIT, PAGE_READWRITE)) die("commit scratch");
    if (!VirtualAlloc((void*)(uintptr_t)DUMP_LO, DUMP_HI - DUMP_LO, MEM_COMMIT, PAGE_READWRITE)) die("commit dump");
    for (const Extra& x : g_extra) {
        MEMORY_BASIC_INFORMATION m;
        bool parent = VirtualQuery((void*)(uintptr_t)x.lo, &m, sizeof m) && m.State == MEM_RESERVE &&
                      (uintptr_t)m.AllocationBase == x.lo && (uintptr_t)m.BaseAddress + m.RegionSize >= x.hi;
        if (!parent) die("extra range not reserved by parent");
        if (VirtualAlloc((void*)(uintptr_t)x.lo, x.hi - x.lo, MEM_COMMIT,
                         x.x ? PAGE_EXECUTE_READWRITE : PAGE_READWRITE) != (void*)(uintptr_t)x.lo)
            die("commit extra range");
    }

    const Sec* tls = nullptr;
    for (auto& s : g_secs) if (!strcmp(s.name, ".tls")) tls = &s;
    if (!tls) die("no .tls section");
    memcpy((void*)(uintptr_t)TLS_BLOCK, &b[tls->raw], TLS_TEMPLATE_LEN);
    int hidx = host_tls_index();
    uint32_t* oldv;
    __asm { mov eax, fs:[0x2c] }
    __asm { mov oldv, eax }
    if (hidx >= (int)TLS_INDEX) die("host TLS index >= 8");
    uint32_t* nv = (uint32_t*)VirtualAlloc(nullptr, 0x1000, MEM_COMMIT, PAGE_READWRITE);
    for (int i = 0; i <= hidx; i++) nv[i] = oldv ? oldv[i] : 0;
    nv[TLS_INDEX] = TLS_BLOCK;
    __asm { mov eax, nv }
    __asm { mov fs:[0x2c], eax }
    *(uint32_t*)(uintptr_t)TLS_INDEX_SLOT = TLS_INDEX;

    DWORD old;
    for (auto& s : g_secs) {
        uint32_t size = ((s.vsz > s.rsz ? s.vsz : s.rsz) + 0xFFF) & ~0xFFFu;
        DWORD prot = (s.ch & 0x20000000) ? PAGE_EXECUTE_READ : (s.ch & 0x80000000) ? PAGE_READWRITE : PAGE_READONLY;
        if (!VirtualProtect((void*)(uintptr_t)s.va, size, prot, &old)) die("protect section");
    }

    uint32_t nguard = NBSS + ((DUMP_HI - DUMP_LO) >> 12);
    for (const Extra& x : g_extra) nguard += (x.hi - x.lo) >> 12;
    g_touch = (Touch*)VirtualAlloc(nullptr, g_touch_cap * sizeof(Touch), MEM_COMMIT, PAGE_READWRITE);
    g_game_open = (uint32_t*)VirtualAlloc(nullptr, nguard * 4, MEM_COMMIT, PAGE_READWRITE);
    if (!g_touch || !g_game_open) die("touch log alloc");
    if (!VirtualProtect((void*)(uintptr_t)BSS_PAGE_LO, BSS_HI - BSS_PAGE_LO, PAGE_NOACCESS, &old)) die("close bss");
    g_guard.push_back({BSS_PAGE_LO, BSS_HI, PAGE_READWRITE, g_bss});
    for (uint32_t a : {TLS_INDEX_SLOT, CRT_SSE2_LIBM, CRT_SSE2_FTOL}) {
        uint32_t i = (a - BSS_PAGE_LO) >> 12;
        g_bss[i] = 1; bss_protect(i, PAGE_READWRITE);
    }
    for (const Extra& x : g_extra) {
        if (!VirtualProtect((void*)(uintptr_t)x.lo, x.hi - x.lo, PAGE_NOACCESS, &old)) die("close extra");
        uint8_t* st = (uint8_t*)VirtualAlloc(nullptr, (x.hi - x.lo) >> 12, MEM_COMMIT, PAGE_READWRITE);
        if (!st) die("extra state alloc");
        g_guard.push_back({x.lo, x.hi, x.x ? (DWORD)PAGE_EXECUTE_READWRITE : (DWORD)PAGE_READWRITE, st});
    }
    {
        if (!VirtualProtect((void*)(uintptr_t)DUMP_LO, DUMP_HI - DUMP_LO, PAGE_NOACCESS, &old)) die("close dump");
        uint8_t* st = (uint8_t*)VirtualAlloc(nullptr, (DUMP_HI - DUMP_LO) >> 12, MEM_COMMIT, PAGE_READWRITE);
        if (!st) die("dump state alloc");
        g_guard.push_back({DUMP_LO, DUMP_HI, PAGE_READWRITE, st});
    }
    AddVectoredExceptionHandler(1, veh);

    run_base_ehq1(argv[2]);

    // Ready banner on binary stdout
    const uint8_t ready[8] = {'S', '1', 'R', 'D', 1, 0, 0, 0};
    write_exact(ready, 8);
    fflush(stdout);

    // Row state carried across STEP_BATCH calls
    bool row_ready = false;
    InitRowMsg cfg{};
    int32_t t_now = 0;
    uint32_t event_seq = 0;
    float delta_angles[3] = {0, 0, 0};
    uint8_t oldcmd[44] = {};
    uint8_t ps_buf[PS_COPY_SIZE];
    uint8_t step_read_buf[STEP_READ_SIZE];
    uint8_t pm_buf[PMOVE_SIZE];
    std::vector<uint8_t> bgs_save;
    std::vector<StepOutRec> out_recs;
    std::vector<StepCmd> step_cmds;
    std::vector<uint8_t> raw_cmds;

    uint32_t op = 0;
    while (read_exact(&op, 4)) {
        if (op == 0) {
            break;
        } else if (op == 1) {
            // INIT_ROW
            if (!read_exact(&cfg, sizeof cfg)) die("short INIT_ROW header");
            if (cfg.ps_len != PS_COPY_SIZE) die("INIT_ROW ps_len != 0x3800");
            if (!read_exact(ps_buf, PS_COPY_SIZE)) die("short INIT_ROW ps");
            if (!in_committed(cfg.copy_va, PS_COPY_SIZE) || !in_committed(cfg.pm_va, PMOVE_SIZE))
                die("INIT_ROW copy_va or pm_va outside committed");
            if (cfg.restore_bgs && !in_committed(cfg.bgs_va, cfg.bgs_len))
                die("INIT_ROW bgs_va outside committed");

            close_fresh_pages();
            g_base = false;
            put_bytes(cfg.copy_va, PS_COPY_SIZE, ps_buf, true);
            put_bytes(cfg.copy_va + 0x5C, 4, (const uint8_t*)&cfg.speed, true);
            memcpy(&t_now, ps_buf + 0x00, 4);
            memcpy(delta_angles, ps_buf + 0x60, 12);
            memcpy(&event_seq, ps_buf + 0xFC, 4);
            memcpy(oldcmd, cfg.oldcmd, 44);
            if (cfg.restore_bgs) bgs_save.resize(cfg.bgs_len);
            row_ready = true;

            uint32_t init_rep[6];
            init_rep[0] = 0;
            memcpy(&init_rep[1], ps_buf + 0x20C, 20);
            write_exact(init_rep, sizeof init_rep);
            fflush(stdout);
        } else if (op == 2) {
            // STEP_BATCH
            if (!row_ready) die("STEP_BATCH before INIT_ROW");
            uint32_t hdr[2];
            if (!read_exact(hdr, 8)) die("short STEP_BATCH header");
            uint32_t n_steps = hdr[0], flags_out = hdr[1];
            bool return_all = (flags_out & 1u) != 0;
            bool raw_mode = (flags_out & 2u) != 0;
            if (n_steps == 0 || n_steps > 100000) die("bad STEP_BATCH n_steps");

            if (raw_mode) {
                raw_cmds.resize((size_t)n_steps * 44);
                if (!read_exact(raw_cmds.data(), raw_cmds.size())) die("short STEP_BATCH raw_cmds");
            } else {
                step_cmds.resize(n_steps);
                if (!read_exact(step_cmds.data(), (size_t)n_steps * sizeof(StepCmd))) die("short STEP_BATCH step_cmds");
            }
            out_recs.clear();
            if (return_all) out_recs.reserve(n_steps);

            StepReplyHead rep{0, 0, 0, 0, 0, 0};
            StepOutRec last_rec{};
            CallIn in{};
            in.target = cfg.stub_va;
            in.fcw = (uint16_t)cfg.fcw;
            in.mxcsr = cfg.mxcsr;
            in.nargs = 1;
            in.args[0] = cfg.pm_va;

            for (uint32_t si = 0; si < n_steps; si++) {
                uint8_t cmd[44];
                if (raw_mode) {
                    memcpy(cmd, raw_cmds.data() + (size_t)si * 44, 44);
                    memcpy(&t_now, cmd, 4);
                } else {
                    const StepCmd& sc = step_cmds[si];
                    memcpy(cmd, cfg.cmd_tpl, 44);
                    t_now += sc.msec;
                    memcpy(cmd + 0, &t_now, 4);
                    memcpy(cmd + 4, &sc.buttons, 4);
                    for (int ax = 0; ax < 3; ax++) {
                        int32_t enc = angle_to_cmd(sc.view[ax], delta_angles[ax]);
                        memcpy(cmd + 8 + 4 * ax, &enc, 4);
                    }
                    cmd[0x1C] = (uint8_t)sc.fwd;
                    cmd[0x1D] = (uint8_t)sc.right;
                }

                // Exact n2replay.py:624-640 per-step writes
                g_base = false;
                put_bytes(cfg.copy_va + 0x5C, 4, (const uint8_t*)&cfg.speed, true);
                memset(pm_buf, 0, PMOVE_SIZE);
                memcpy(pm_buf + 0, &cfg.copy_va, 4);
                memcpy(pm_buf + 4, cmd, 44);
                memcpy(pm_buf + 0x30, oldcmd, 44);
                memcpy(pm_buf + 0x5C, &cfg.pm_mask, 4);
                memcpy(pm_buf + 0x124, cfg.ent58, 8);
                pm_buf[0x134] = 1;
                put_bytes(cfg.pm_va, PMOVE_SIZE, pm_buf, true);
                put_bytes(TLS_BLOCK + 4, 4, (const uint8_t*)&cfg.bgs_va, true);

                if (cfg.restore_bgs) get_bytes(cfg.bgs_va, cfg.bgs_len, bgs_save.data());

                g_strict = (cfg.flags & 2u) != 0;
                g_call_index++;
                g_in = &in;
                g_status = 0xFFFFFFFF; g_fault_eip = g_fault_kind = g_fault_addr = g_trap_slot = 0;
                memset(g_out_regs, 0, sizeof g_out_regs);
                memset(g_fx, 0, sizeof g_fx);
                InterlockedExchange(&g_in_call, 1);
                tramp();
                InterlockedExchange(&g_in_call, 0);

                // Re-close every page opened by the game after every call.
                reclose_game_open();

                uint32_t num_touch = 0;
                get_bytes(cfg.copy_va, STEP_READ_SIZE, step_read_buf);
                get_bytes(cfg.pm_va + 0x60, 4, (uint8_t*)&num_touch);
                if (cfg.restore_bgs) put_bytes(cfg.bgs_va, cfg.bgs_len, bgs_save.data(), true);

                rep.done_steps = si + 1;
                rep.last_status = g_status;
                rep.fault_eip = g_fault_eip;
                rep.fault_kind = g_fault_kind;
                rep.fault_addr = g_fault_addr;
                rep.trap_slot = g_trap_slot;

                if (g_status == 0) {
                    pack_move_step(step_read_buf, event_seq, num_touch, last_rec.move_step);
                    memcpy(last_rec.sprint_words, step_read_buf + 0x20C, 20);
                    event_seq = u32_at(step_read_buf, 0xFC);
                    memcpy(oldcmd, cmd, 44);
                    if (return_all) out_recs.push_back(last_rec);
                } else {
                    if (return_all) {
                        memset(&last_rec, 0, sizeof last_rec);
                        out_recs.push_back(last_rec);
                    }
                    break;
                }
            }

            write_exact(&rep, sizeof rep);
            if (return_all) {
                if (!out_recs.empty()) write_exact(out_recs.data(), out_recs.size() * sizeof(StepOutRec));
            } else if (rep.done_steps > 0) {
                write_exact(&last_rec, sizeof last_rec);
            }
            fflush(stdout);
        } else if (op == 3) {
            // PATCH_STATE: write raw bytes into copy_va + offset
            if (!row_ready) die("PATCH_STATE before INIT_ROW");
            uint32_t hdr[2];
            if (!read_exact(hdr, 8)) die("short PATCH_STATE header");
            uint32_t off = hdr[0], len = hdr[1];
            if ((uint64_t)off + len > PS_COPY_SIZE) die("PATCH_STATE out of bounds");
            std::vector<uint8_t> buf(len);
            if (len > 0 && !read_exact(buf.data(), len)) die("short PATCH_STATE bytes");
            g_base = false;
            if (len > 0) put_bytes(cfg.copy_va + off, len, buf.data(), true);
            if (off < 0x6C && off + len > 0x60) get_bytes(cfg.copy_va + 0x60, 12, (uint8_t*)delta_angles);
            if (off < 0x04 && off + len > 0x00) get_bytes(cfg.copy_va + 0x00, 4, (uint8_t*)&t_now);
            if (off < 0x100 && off + len > 0xFC) get_bytes(cfg.copy_va + 0xFC, 4, (uint8_t*)&event_seq);
            uint32_t ok0 = 0;
            write_exact(&ok0, 4);
            fflush(stdout);
        } else {
            die("unknown pipe opcode");
        }
    }
    return 0;
}
