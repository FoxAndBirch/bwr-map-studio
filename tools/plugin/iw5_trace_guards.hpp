// Exact read-only IW5 evidence: iw5_engine_query_contract_20261004.json.
// The clock operand is separately verified at GSC gettime 0x517E00.
// Unknown detours are refused; these are disk bytes, not guessed ABI signatures.
#pragma once
#include <cstdint>
#include <cstddef>
#include <string_view>
namespace botnav::iw5 {
inline constexpr std::string_view kEngineSha = "db3e87dcee15a172d393a32cd79159fd07bfef8b318a1e9bf3cf5fc98734bde2";
inline constexpr std::size_t kEngineFileSize = 5164968;
inline constexpr std::uint32_t kImageSize = 109338624;
// Disk SHA/contract has e_lfanew=0x118. The allocated 2026-10-04 loaded
// header fixture places the SAME PE84 bytes at 0x160. Never use the disk
// offset as a loaded-layout allowance, or follow an arbitrary e_lfanew.
inline constexpr std::uint32_t kDiskPeOffset = 0x118, kLoadedPeOffset = 0x160;
inline constexpr std::uint32_t kPeOffset = kDiskPeOffset; // existing disk-only trace_identity parser
inline constexpr std::string_view kLoadedPeHeader84 =
    "504500004c01050011d5e95a0000000000000000e00023010b01090000e43d0000c810000000000049943300001000"
    "0000003e000000400000100000000200000500000000000000050000000000000000608406";
static_assert(kLoadedPeHeader84.size() == 84*2);
inline constexpr std::uint32_t kBase = 0x00400000, kTrace = 0x0050CF40, kClock = 0x01C6D980;
inline constexpr std::uint32_t kGeometryMask = 0x00810011;
inline constexpr std::string_view kAdapterVersion = "iw5-trace44-db3e87dc-v1";
struct ByteGuard { const char* name; std::uint32_t va; std::string_view hex; };
inline constexpr ByteGuard kGuards[] = {
    {"swept_hull_wrapper", 0x0050CF40,
        "8b44241483ec0c508d4c240451e8be0807008b54242c8b4c24246a006a006a00528b5424308d442418508b442430518b"
        "4c2430525051e82509070083c438c3"},
    {"ignore_entity", 0x0057D810,
        "8b4424088b4c24048901ba010000003dff070000742e69c0740200000305088210020fb780500100006685c074160fb7"
        "c02bc289410488510888510b88510ac6410900c3c74104ffffffff88510888510b88510ac6410900c3"},
    {"lower_trace", 0x0057D8A0,
        "83ec7c8b8c2494000000538b9c2488000000558bac2488000000568bb42498000000578bbc24980000008d4424105051"
        "56575355c744242860555000e86f37fcffd9eed8550083c418dfe0f6c4440f8b99010000d94610d8460cd84614dc1db8"
        "c38900dfe0f6c4440f8aab00000083bc24b000000000ddd874238b9424a400000052575355e87670fcffd9eed85d0083"
        "c410dfe0f6c4440f8b52010000d9038b8424a4000000d95c24448d4c2414d9430451d95c244c89442464d94308d95c24"
        "50d907d95c2454d94704d95c2458d94708d95c245ce8c650fcff8b9424a40000008b8424ac0000008b8c24b000000089"
        "5424608d542418555289442470c744247401000000894c2478e8127afcff83c40c5f5e5d5b83c47cc3d9460c8b8424a4"
        "000000d95c242c89842488000000d946108b8424a0000000d95c24308b08d946148b5004d95c24348d44243850d95424"
        "18898c2484000000d954241c89942488000000d95c2420d9442430d9542424d9442434d9542428d9442438d954242cd9"
        "e8dcc3d9cbd95c2430d9c9d8c2d95c2434dec1d95c2438d906d803d95c246cd94304d84604d95c2470d94308d84608d9"
        "5c2474d907d806d95c2478d94704d84604d95c247cd94708d84608d99c2480000000e8c94ffcff8d4c24185551e8fe73"
        "fcff83c40c5f5e5d5b83c47cc3ddd85f5e5d5b83c47cc3"},
    {"trace_init", 0x00541050,
        "568b7424086a2c6a0056e8c1171f00d9e88b442420d91e8b4c241c8b5424186a00508b442430518b4c24305256e83eff"
        "ffffd906d95c242883c420d9442408dc1570c38900dfe0f6c4417b04ddd8d9e8d95c2408d9442408d91e5ec3"},
    {"bounds_translation", 0x00540AC0,
        "8b542404578b7c240c89be880000008b7c241089bebc000000d9400cd95e6456d94010d95e68d94014d95e6cd902d800"
        "d95e30d94204d84004d95e34d94208d84008d95e38d901d800d95e3cd94104d84004d95e40d94108d84008d95e44"},
    {"trace_identity", 0x0053ED10,
        "8b4c24048b411c83f802741a83f803741583f804741083f80175050fb74120c3b8ff070000c3b8fe070000c3"},
    {"movement_dispatch", 0x0041CEF0,
        "8b4c241c8b5424180fb6442404518b4c2418528b542418518b4c2418528b5424188d04408b04c5e88d8a005152ffd083"
        "c418c3"},
    {"standing_bounds", 0x007E7388,
        "000000000000000000000c42000070410000704100000c42"},
    {"server_dispatch", 0x008A8E00,
        "40cf5000"},
    {"level_clock_handler", 0x00517E00,
        "a180d9c60150"},
};
} // namespace botnav::iw5
