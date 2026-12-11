# Changelog: BWR Map Studio

All notable user-facing changes to **BWR Map Studio** for Call of Duty: Modern Warfare 3 (Plutonium IW5) and **Bot Warfare Reborn v1.0+**.

---

## v1.0.0: Public Release (Desktop Studio GUI + Mapper CLI)

### Visual Desktop Studio GUI (`BWR-MapStudio.exe`)
- **Self-Contained Desktop App:** Launches directly in a native Windows studio window with zero Python setup and zero background web server.
- **One-Click Map Discovery, Built-In Map Detection & Friendly Names:** Automatically displays clean, human-readable map names (such as *Afghan*, *Carnival*, *Crash*, *Invasion*, *Karachi*, *Storm*, *Sub Base*, *Wet Work*, *District*, *Ambush*, *Downpour*, *Chinatown*, and *Winter Crash*) alongside internal `mp_*` folders, detects shipped pre-baked BWR maps as **Built-in** (with full read-only inspection), and lets you batch-queue every unbaked map with **Bake All Unbaked**.
- **Offline WebGL2 3D & 2D Z-Sliced Map Inspector:** Inspect custom and Built-in maps in an offline **WebGL2 3D navviewer** with extracted static **Props & Viewblockers** meshes and 0% idle GPU usage, or use the **2D Z-Height Floor-Slice Slider** (*All Floors* toggle, automatic floor preset buttons, adjustable slice thickness) with independent toggles for Navmesh Areas, Portals, Traversal Links, Tactical Zones, Vantages, Foliage OBBs, Props, Spawns, and Flood Seeds.
- **Live 8-Stage Progress Streaming & Error Diagnostics:** Streams bake stages (`1/8` through `8/8`) and logs live with safe **Cancel** support, and surfaces bake failures in an expandable Error Banner backed by persistent `last_error.log` files.
- **Readiness Report & Click-to-Zoom Warnings:** Displays spawn connectivity %, area/portal/link/zone/foliage counts, cache size, and bake timing. Clicking any warning smoothly pans, zooms, and slices straight to that location with an animated highlight ping.
- **Visual Offline Override Editing:**
  - **Click any link on the map** (with hover ID, move-kind, and height-delta tooltip) to disable or re-enable it and run an instant ~0.25-second offline repack.
  - **Custom Foliage & Blind-Spot Keywords:** Add or remove bush/foliage material substrings and run a ~2.2-second offline repack with live OBB count updates.
  - **Shift+Click Flood Seed Placement:** Add extra `[x, y, z]` flood seed points directly on the map (or by coordinates) with a clear **Requires Floor Re-Bake** badge and 1-click **Re-Bake Map** button.
- **Background Baking, Save & Export:** Live bake progress, elapsed timer, log tail, and safe **Cancel** support; **Save to Map Folder** (validated atomic copy into `usermaps/<mapname>/botnav/`); **Export .zip** (player-ready archive with all 6 validated files + `INSTALL.txt`); **Clear Cache**; and persistent Plutonium/MW3 folder pickers.

### Standalone Mapper CLI (`bwr-bake.exe`) & Core Pipeline
- **All 6 Bot Navigation Layers Baked Automatically:** Generates 3D polygon navigation, jump/mantle/ladder links, foliage sight blockers, tactical zones, low cover and window vantages, and indoor roof-shadow sky cover in roughly 1.5 to 3 minutes for any installed `usermaps/mp_*` map (including hyphenated names such as `mp_nuketown-v2`) with Day-1 auto-loading in **Bot Warfare Reborn v1.0+**.
- **3-Stage Hazard & Drop-Off Filter + Exact Trigger Hull Evaluation:** Automatically filters lethal drop-offs, out-of-bounds edges, and trigger-hurt areas using exact brush hull and slab evaluation so baked navigation never routes bots off cliffs or into kill triggers.
- **Crouch/Prone Stance Clearance & Ceiling-Clamped Step-Up Geometry:** Bakes accurate standing, crouch, and prone headroom along with ceiling-clamped `<= 18`-unit step-up geometry and clean mantle-top handling so bots navigate tight walkways, vents, and stairs smoothly without snagging.
- **Isolated Zero-Touch Capture:** Runs geometry capture in a temporary local LAN sandbox without modifying your real Plutonium `plugins/` folder or reading account files, refuses capture while MW3/Plutonium is running, enforces a 5 GB free-disk guard, and auto-purges raw capture files on completion.
- **Full 5-Command CLI (`bwr-bake.exe`):** `list`, `bake`, `repack`, `check`, and `clean` for mappers, server hosts, and batch workflows.
- **Packaging & Verification:** Ships as `BWR-MapStudio-<ver>-Setup.exe`, `BWR-MapStudio-<ver>-Portable.zip`, and `SHA256SUMS.txt`.
