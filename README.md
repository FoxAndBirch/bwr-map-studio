# BWR Map Studio

**Turn any custom or ported Call of Duty: Modern Warfare 3 (Plutonium IW5) map into a bot-ready map for [Bot Warfare Reborn](https://github.com/FoxAndBirch/bot-warfare-reborn) v1.0+ in 1.5 to 3 minutes.**

BWR Map Studio ships with both a visual **Desktop Studio GUI** (`BWR-MapStudio.exe`) and a scriptable **Mapper CLI** (`bwr-bake.exe`). Point it at any installed map under `usermaps/<mapname>/` and it automatically captures map geometry in an isolated local sandbox, bakes all 6 bot navigation and tactical layers (3D polygon mesh, jumps/mantles/ladders, foliage sight blockers, tactical zones, low cover and window vantages, and indoor roof-shadow sky cover), and drops the finished files straight into `usermaps/<mapname>/botnav/`.

---

## Safety & Zero-Touch Design

- **Never touches your Plutonium install or account:** Map capture runs inside a temporary isolated sandbox folder. Your real Plutonium `plugins/` folder, config files, and account tokens are never modified or read.
- **Self-contained Windows app:** Zero Python, SDK, or local web-server setup required. Ships as `BWR-MapStudio-<ver>-Setup.exe`, `BWR-MapStudio-<ver>-Portable.zip`, and `SHA256SUMS.txt` verification.
- **Automatic cleanup:** Heavy raw capture files are purged automatically when baking finishes, keeping only a compact (< 5 MB) repack cache under `%LOCALAPPDATA%\BWRMapStudio\work\<mapname>\` for sub-second offline edits.

---

## Desktop Studio GUI (`BWR-MapStudio.exe`)

Launch `BWR-MapStudio.exe` for a fast, visual map-baking workflow:

- **One-Click Map Discovery, Built-In Detection & Batch Baking:** Automatically lists every installed `usermaps/mp_*` map with friendly MW2/CoD4 display names, **Built-in**, **Baked**, **Modified**, and **Unbaked** badges, spawn connectivity %, and warning counts. Shipped BWR maps are detected automatically for read-only inspection, and **Bake All Unbaked** queues every unbaked custom map sequentially with live 8-stage progress streaming, elapsed timer, visible error banners (`last_error.log`), and safe **Cancel** support.
- **Offline WebGL2 3D & 2D Floor-Sliced Map Inspector:** Explore maps in a full offline **WebGL2 3D navmesh viewer** with extracted **Props & Viewblockers** 3D meshes and 0% idle GPU usage, or switch to the **2D Floor-Sliced Inspector** with smooth pan, cursor-centered zoom, and a **Z-Height Floor-Slice Slider** (*All Floors* toggle, quick floor buttons, and adjustable slice thickness). Toggle Navmesh Areas, Portals, Traversal Links, Tactical Zones, Vantages, Foliage OBBs, Props, Spawns, and Flood Seeds independently.
- **Exact Hazard Filtering & Stance-Aware Baking:** Automatically filters lethal drop-offs and out-of-bounds areas using exact IW5 trigger hull and slab evaluation, seeds reachable mantle tops, validates glass-sill drops, and bakes per-cell standing/crouch headroom with strict 18-unit step-up clearance.
- **Readiness Report with Click-to-Zoom:** Inspect spawn connectivity, area/portal/link/zone/foliage counts, and click any warning (such as an ungrounded spawn) to smoothly pan, zoom, and slice straight onto that coordinate with a highlight ping.
- **Click-a-Link Instant Repack (~0.25 s):** Hover any jump, mantle, or ladder link to inspect its ID and height delta; click to disable or re-enable it and run a ~0.25-second offline repack with zero server launches.
- **Custom Foliage & Blind-Spot Keywords (~2.2 s):** Add custom bush, hedge, or leaf material substrings and click **Repack Foliage** to rebuild sightline blockers offline and see the updated OBB count live.
- **Shift+Click Extra Flood Seeds:** Hold `Shift` and click any disconnected room or platform on the map (or enter X, Y, Z coordinates) to add extra flood seed points, flagged clearly with a **Requires Floor Re-Bake** badge and 1-click **Re-Bake Map**.
- **Save, Export & Clean:** Click **Save to Map Folder** to copy all 6 validated files straight into `usermaps/<mapname>/botnav/`, **Export .zip** to build a player-ready shareable ZIP (all 6 validated files + `INSTALL.txt`), or **Clear Cache** to reclaim temporary disk space.

---

## Requirements

- Windows 10 or 11 (64-bit)
- Call of Duty: Modern Warfare 3 (PC) with Plutonium IW5 installed
- **Bot Warfare Reborn v1.0+** to play baked maps with bots
- **MW3 / Plutonium fully closed** before starting a map capture/bake
- At least **5 GB of free disk space** during capture (auto-freed once baking finishes)

---

## Mapper CLI (`bwr-bake.exe`)

Prefer the command line or batch automation? Every workflow is also available in `bwr-bake.exe`:

```powershell
bwr-bake.exe list                      # List installed usermaps/mp_* and bake status
bwr-bake.exe bake mp_my_map            # Capture, bake all 6 files, print readiness, auto-clean
bwr-bake.exe repack mp_my_map          # Fast offline override repack (~0.25 s links / ~2.2 s foliage)
bwr-bake.exe check mp_my_map           # Validate all 6 shipping files and hash bindings
bwr-bake.exe clean                     # Clear temporary work caches
```

Global flags go **before** the subcommand (`--plutonium-dir <path>`, `--game-dir <path>`, `--json`); subcommand flags go **after** (`bake <map> --out <path> --overrides <path> --workers <N>`, `repack <map> --overrides <path> --out <path>`, `check <map> --dir <path>`):

```powershell
bwr-bake.exe --plutonium-dir "C:\Games\Plutonium" --game-dir "C:\Games\MW3" bake mp_nuketown-v2
bwr-bake.exe bake mp_my_map --out "C:\Exports\mp_my_map\botnav"
bwr-bake.exe check mp_my_map --dir "C:\Exports\mp_my_map\botnav"
```

---

## Tweaking Maps with `botnav_overrides.json`

Both the GUI and CLI read and write `botnav_overrides.json`:

```json
{
  "disabled_links": [42, 87],
  "extra_foliage_keywords": ["custom_bush", "hedge_leaf"],
  "extra_seed_points": [
    [128.0, -512.0, 64.0]
  ]
}
```

- **`disabled_links`** *(~0.25 s offline repack)*: Link IDs to turn off without changing any area or portal numbering.
- **`extra_foliage_keywords`** *(~2.2 s offline repack)*: Material name substrings for custom bushes, hedges, or opaque foliage so bots respect sightline cover.
- **`extra_seed_points`** *(requires full floor re-bake)*: Extra `[x, y, z]` world coordinates inside disconnected playable areas.

---

## Sharing Your Baked Map

Every baked map produces **6 compact files** inside `usermaps/<mapname>/botnav/`:

1. `<mapname>.bna` : 3D polygon navigation mesh and traversal links
2. `<mapname>.bnm1` : Jump, mantle, and ladder motion hints
3. `<mapname>.bvo1` : Foliage and sight-blocking volumes
4. `<mapname>.btz` : Tactical zones, chokepoints, and visibility graph
5. `<mapname>.btc1` : Low cover, off-angles, and window vantages
6. `<mapname>.bsk1` : Indoor roof-shadow sky cover

Use **Export .zip** in `BWR-MapStudio.exe` (or bundle the `botnav/` folder inside your map archive). Any player running **Bot Warfare Reborn v1.0+** automatically picks up the map in both the **Private Match -> BOT WARFARE -> Custom Map** selector and the end-of-match **Next Match** menu.

---

## Troubleshooting

- **"Close MW3 / Plutonium before baking":** BWR Map Studio refuses to start a capture while IW5 is running so it never conflicts with your game. Close MW3 completely and try again.
- **Disk space error:** Capture requires at least **5 GB of free disk space**. Free up space or click **Clear Cache** (or run `bwr-bake.exe clean`).
- **Windows SmartScreen or 3rd-party antivirus alert:** Because this is an unsigned open-source indie release, Windows SmartScreen or strict third-party antivirus suites may flag the installer or bundled native helpers. Verify your download against `SHA256SUMS.txt` first; if an antivirus blocks or quarantines a file, add a folder exclusion for your BWR Map Studio folder.
- **Custom map not listed:** Make sure your map lives in `storage/iw5/usermaps/mp_<name>/mp_<name>.ff` (map names must start with `mp_`) or click **Folders** in the GUI to point at your Plutonium and MW3 directories.

---

## Companion Projects

- **[Bot Warfare Reborn](https://github.com/FoxAndBirch/bot-warfare-reborn):** Native C++ AI bots for MW3 (Plutonium IW5) that load your baked `usermaps/<mapname>/botnav/` files automatically.
- **[CoD Weapon Lab](https://github.com/FoxAndBirch/cod-weapon-lab):** Visual MW3 weapon ballistics workbench and mod builder with automatic BWR bot calibration.

---

## License

Original BWR Map Studio code is licensed under the **MIT License** (see [`LICENSE`](LICENSE)).

*Built with AI-assisted development and testing using Google Gemini.*
