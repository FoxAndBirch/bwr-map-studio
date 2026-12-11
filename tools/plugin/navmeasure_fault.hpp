// navmeasure's fault record: what an exception inside an engine call was and where.
// Shared by navmeasure.dll and navmeasure_host.exe, whose "fault" mode raises known
// faults so the selftest can prove the record before a lab run depends on it.
// Windows only. fault_filter runs inside an SEH frame: plain data, no allocation.
#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "navmeasure_core.hpp"

namespace navmeasure {

struct Fault { bool have; DWORD code; std::uint32_t addr, av_kind, av_addr; CONTEXT ctx; };
inline Fault g_fault{};
// The FIRST exception is kept (the cause; a later one may follow from it), the rest counted.
inline int g_fault_count = 0;

inline int fault_filter(EXCEPTION_POINTERS* ep) {
    ++g_fault_count;
    if (g_fault.have) return EXCEPTION_EXECUTE_HANDLER;
    g_fault.have = true;
    g_fault.code = ep->ExceptionRecord->ExceptionCode;
    g_fault.addr = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(ep->ExceptionRecord->ExceptionAddress));
    g_fault.av_kind = g_fault.av_addr = 0;
    if (ep->ExceptionRecord->NumberParameters >= 2) {
        g_fault.av_kind = static_cast<std::uint32_t>(ep->ExceptionRecord->ExceptionInformation[0]);
        g_fault.av_addr = static_cast<std::uint32_t>(ep->ExceptionRecord->ExceptionInformation[1]);
    }
    g_fault.ctx = *ep->ContextRecord;
    return EXCEPTION_EXECUTE_HANDLER;
}

// The record as log lines: code, address, the access (0 read, 1 write, 8 execute) and its
// address, registers, the module holding EIP, 48 bytes at EIP, 24 dwords at ESP.
inline std::vector<std::string> fault_lines(const ReadFn& read) {
    std::vector<std::string> out;
    char b[512];
    if (!g_fault.have) { out.emplace_back("fault: no record"); return out; }
    const CONTEXT& c = g_fault.ctx;
    std::snprintf(b, sizeof(b), "fault code 0x%08lx at 0x%08x access %u address 0x%08x (first of %d)", g_fault.code, g_fault.addr,
                  g_fault.av_kind, g_fault.av_addr, g_fault_count);
    out.emplace_back(b);
    std::snprintf(b, sizeof(b), "fault regs eip %08lx esp %08lx ebp %08lx eax %08lx ebx %08lx ecx %08lx edx %08lx esi %08lx edi %08lx efl %08lx",
                  c.Eip, c.Esp, c.Ebp, c.Eax, c.Ebx, c.Ecx, c.Edx, c.Esi, c.Edi, c.EFlags);
    out.emplace_back(b);
    HMODULE m = nullptr; char name[MAX_PATH] = "<no module>";
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCSTR>(static_cast<std::uintptr_t>(c.Eip)), &m) && m)
        GetModuleFileNameA(m, name, MAX_PATH);
    std::snprintf(b, sizeof(b), "fault module %s base 0x%08x", name, unsigned(reinterpret_cast<std::uintptr_t>(m)));
    out.emplace_back(b);
    unsigned char code[48] = {};
    std::string line = "fault bytes at eip ";
    if (read(c.Eip, code, sizeof(code))) {
        for (unsigned char x : code) { char h[3]; std::snprintf(h, sizeof(h), "%02x", x); line += h; }
    } else line += "UNREADABLE";
    out.push_back(line);
    std::uint32_t st[24] = {};
    if (read(c.Esp, st, sizeof(st))) {
        line = "fault stack";
        for (std::uint32_t v : st) { char h[12]; std::snprintf(h, sizeof(h), " %08x", v); line += h; }
        out.push_back(line);
    }
    return out;
}

}  // namespace navmeasure
