# BWR Map Studio

**Turn any custom or ported Call of Duty: Modern Warfare 3 (Plutonium IW5) map into a bot-ready map for [Bot Warfare Reborn](https://github.com/FoxAndBirch/bot-warfare-reborn) v1.0+ in 1.5 to 3 minutes.**

![BWR Map Studio 3D inspector showing Afghan navmesh, tactical zones, off-mesh links, and readiness report](assets/studio-showcase.jpg)

BWR Map Studio includes both a visual **Desktop Studio GUI** (`BWR-MapStudio.exe`) and a scriptable **Mapper CLI** (`bwr-bake.exe`). Point it at any installed map under `usermaps/<mapname>/` and it captures the map in a temporary isolated folder (without touching your Plutonium config or plugins), bakes all 6 bot navigation and tactical layers, cleans up its temp files automatically, and drops the finished files straight into `usermaps/<mapname>/botnav/`.

---

## Quick Start (Windows)

1. **Close MW3 / Plutonium completely** before baking.
2. **Download & run `BWR-MapStudio-<ver>-Setup.exe`** from [GitHub Releases](https://github.com/FoxAndBirch/bwr-map-studio/releases/latest) (or extract `BWR-MapStudio-<ver>-Portable.zip` and run `BWR-MapStudio.exe`).
   - *Windows SmartScreen note:* Because this is an unsigned open-source indie release, Windows Defender SmartScreen may show *"Windows protected your PC"* on first launch. Click **More info -> Run anyway** (optional: you can verify the download against `SHA256SUMS.txt` on the Releases page).
3. **Open `BWR-MapStudio.exe`**, pick any installed custom map (or click **Bake All Unbaked**), and click **Save to Map Folder** when it finishes.

---

## Desktop Studio GUI (`BWR-MapStudio.exe`)

- **Automatic Map Discovery & Batch Baking:** Lists every installed `usermaps/mp_*` map with friendly MW2/CoD4 names and status badges (**Built-in**, **Baked**, **Modified**, **Unbaked**). Inspect shipped BWR maps read-only or click **Bake All Unbaked** to queue every unbaked map with live progress and cancel support.
- **3D & 2D Floor-Sliced Map Inspector:** Explore maps in an offline **3D navmesh viewer** (with extracted map props and viewblockers) or switch to the **2D Floor-Sliced Inspector** with smooth pan, zoom, and a height slider to inspect multi-story buildings floor by floor. Toggle navmesh areas, links, zones, vantages, foliage blockers, props, spawns, and seeds independently.
- **Readiness Report with Click-to-Zoom:** Check spawn connectivity and layer counts at a glance, and click any warning (such as an ungrounded spawn) to pan, zoom, and slice straight to that spot on the map.
- **Instant Offline Link & Foliage Tweaks:** Click any jump, mantle, or ladder link to disable or re-enable it (`~0.25 s` offline repack), or add custom bush/hedge keywords to rebuild sightline blockers (`~2.2 s`) without relaunching the game.
- **Extra Flood Seeds:** `Shift+Click` any disconnected room or platform (or enter coordinates) to add extra flood seeds, then re-bake in one click.
- **Save, Share & Clean:** Click **Save to Map Folder** to write all 6 validated files straight into `usermaps/<mapname>/botnav/`, **Export .zip** to build a shareable ZIP with install instructions, or **Clear Cache** to reclaim temporary disk space.

---

## Requirements

- Windows 10 or 11 (64-bit)
- Call of Duty: Modern Warfare 3 (PC) with Plutonium IW5 installed
- **Bot Warfare Reborn v1.0+** to play baked maps with bots
- **MW3 / Plutonium fully closed** before starting a map capture/bake
- At least **5 GB of free disk space** during capture (auto-freed once baking finishes; keeps a `< 5 MB` cache under `%LOCALAPPDATA%\BWRMapStudio\work\<mapname>\` for fast offline tweaks)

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
- **Windows SmartScreen or 3rd-party antivirus alert:** Because this is an unsigned open-source indie release, Windows SmartScreen or strict third-party antivirus suites may flag the installer or bundled native helpers. If an antivirus blocks or quarantines a file, add a folder exclusion for your BWR Map Studio folder (optional: verify your download against `SHA256SUMS.txt` first).
- **Custom map not listed:** Make sure your map lives in `storage/iw5/usermaps/mp_<name>/mp_<name>.ff` (map names must start with `mp_`) or click **Folders** in the GUI to point at your Plutonium and MW3 directories.

---

## Companion Projects

- **[Bot Warfare Reborn](https://github.com/FoxAndBirch/bot-warfare-reborn):** Native C++ AI bots for MW3 (Plutonium IW5) that load your baked `usermaps/<mapname>/botnav/` files automatically.
- **[CoD Weapon Lab](https://github.com/FoxAndBirch/cod-weapon-lab):** Visual MW3 weapon ballistics workbench and mod builder with automatic BWR bot calibration.

---

## License

Original BWR Map Studio code is licensed under the **MIT License** (see [`LICENSE`](LICENSE)).

*Built with AI-assisted development and testing using Google Gemini.*
