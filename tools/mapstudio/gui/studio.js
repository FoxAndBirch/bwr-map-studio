/* BWR Map Studio v2.3 - Offline WebGL2 3D Navviewer, Crisp 2D Canvas & pywebview Controller */

(function () {
  "use strict";

  const ZONE_PAL16 = [
    [59, 130, 246], [34, 197, 94], [245, 158, 11], [236, 72, 153],
    [6, 182, 212], [168, 85, 247], [234, 179, 8], [249, 115, 22],
    [20, 184, 166], [239, 68, 68], [132, 204, 22], [99, 102, 241],
    [232, 121, 249], [56, 189, 248], [251, 113, 133], [52, 211, 153],
  ];

  const LINK_COLORS = {
    drop: [0.345, 0.651, 1.0],
    pane: [0.282, 0.788, 0.847],
    mantle: [0.286, 0.714, 0.357],
    ladder: [0.902, 0.706, 0.298],
    jump: [0.753, 0.518, 0.988],
    disabled: [0.878, 0.333, 0.333],
  };

  const LINK_HEX = {
    drop: "#58a6ff",
    pane: "#48c9d8",
    mantle: "#49b65b",
    ladder: "#e6b44c",
    jump: "#c084fc",
    disabled: "#e05555",
  };

  const state = {
    settings: null,
    activeGame: "iw5",
    gameProfile: null,
    maps: [],
    activeMap: null,
    preview: null,
    readiness: null,
    overrides: {
      disabled_links: [],
      extra_foliage_keywords: [],
      extra_seed_points: [],
    },
    meta: null,
    mesh3d: null,
    propsMesh3d: null,
    meshRequestToken: 0,
    // View mode: "3d" or "2d"
    viewMode: "3d",
    webglOk: false,
    drawerOpen: true,
    // 2D camera (world -> screen)
    cam: { cx: 0, cy: 0, scale: 0.15 },
    dragging: false,
    dragMoved: false,
    dragStart: { x: 0, y: 0, cx: 0, cy: 0 },
    // 3D Orbit + Fly camera
    cam3: {
      tx: 0,
      ty: 0,
      tz: 0,
      dist: 1600,
      yaw: -0.65,
      pitch: 0.78,
      fly: false,
      speed: 550,
      keys: new Set(),
      dragMode: null,
      dragX: 0,
      dragY: 0,
      downX: 0,
      downY: 0,
      moved: false,
      mvp: null,
      invMvp: null,
    },
    hoverLink: null,
    hoverVantage: null,
    cursorWorld: null,
    hover3d: { raf: 0, lastTs: 0, sx: 0, sy: 0, pending: false },
    coordFlashTimer: 0,
    lastCoordText: "X: --  Y: --  Z: --",
    // Z-cut (3D) / Z-slice (2D) filter
    allFloors: true,
    sliceZ: 0,
    sliceBand: 96,
    colorMode: "height",
    // Overlay toggles
    layers: {
      areas: true,
      areaFill: true,
      edges: true,
      portals: true,
      crouch: true,
      water: false,
      tanks: true,
      mesh: true,
      viewblockers: true,
      links: true,
      vantages: true,
      zones: false,
      sky: false,
      foliage: false,
      spawns: true,
      seeds: true,
    },
    linkKinds: {
      drop: true,
      pane: true,
      mantle: true,
      ladder: true,
      jump: true,
      disabled: true,
    },
    // Click-to-zoom ping animation
    ping: null,
    // Background bake polling
    bakePollId: null,
    busyRepack: false,
    lastFrameTs: 0,
    rafId: null,
    dirty3d: true,
    renderFrames3d: 0,
  };

  const els = {};

  // WebGL2 state container
  const glState = {
    gl: null,
    progs: null,
    mesh: { vao: null, vbo: null, ibo: null, count: 0, pos: null, idx: null },
    propsMesh: { vao: null, vbo: null, ibo: null, count: 0, pos: null, idx: null },
    grid: { vao: null, vbo: null, count: 0 },
    areaFill: { vao: null, vbo: null, count: 0 },
    areaEdge: { vao: null, vbo: null, count: 0 },
    crouchFill: { vao: null, vbo: null, count: 0 },
    crouchEdge: { vao: null, vbo: null, count: 0 },
    waterFill: { vao: null, vbo: null, count: 0 },
    tankLines: { vao: null, vbo: null, count: 0 },
    tankPts: { vao: null, vbo: null, count: 0 },
    portals: { vao: null, vbo: null, count: 0 },
    links: { vao: null, vbo: null, count: 0 },
    vantageLines: { vao: null, vbo: null, count: 0 },
    vantagePts: { vao: null, vbo: null, count: 0 },
    blockerFill: { vao: null, vbo: null, count: 0 },
    blockerEdge: { vao: null, vbo: null, count: 0 },
    foliageFill: { vao: null, vbo: null, count: 0 },
    foliageEdge: { vao: null, vbo: null, count: 0 },
    spawnLines: { vao: null, vbo: null, count: 0 },
    spawnPts: { vao: null, vbo: null, count: 0 },
    linkPicks: [],
    vantagePicks: [],
    areaTris: [],
  };

  function $(id) {
    return document.getElementById(id);
  }

  function api() {
    if (window.pywebview && window.pywebview.api) {
      return window.pywebview.api;
    }
    return null;
  }

  function isReadOnly() {
    return Boolean((state.meta && state.meta.read_only) || (state.preview && state.preview.read_only));
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : v > hi ? hi : v;
  }

  function escapeHtml(str) {
    return String(str == null ? "" : str)
      .split("&").join("&amp;")
      .split("<").join("&lt;")
      .split(">").join("&gt;")
      .split(String.fromCharCode(34)).join("&quot;");
  }

  function decodeBase64Typed(b64Str, TypedArr) {
    if (!b64Str) {
      return new TypedArr(0);
    }
    const bin = atob(b64Str);
    const bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) {
      bytes[i] = bin.charCodeAt(i);
    }
    return new TypedArr(bytes.buffer);
  }

  function showToast(msg, kind) {
    const div = document.createElement("div");
    div.className = "toast " + (kind === "ok" ? "toast-ok" : kind === "warn" ? "toast-warn" : kind === "err" ? "toast-err" : "");
    div.textContent = msg;
    els.toastStack.appendChild(div);
    setTimeout(function () {
      div.remove();
    }, 4200);
  }

  // -----------------------------------------------------------------------
  // Link Classification & Color Helpers
  // -----------------------------------------------------------------------
  function classifyLink(lk) {
    const kn = String(lk.kind_name || lk.move_kind || "").toLowerCase();
    const k = Number(lk.kind || 0);
    if (kn.indexOf("pane") !== -1 || kn.indexOf("glass") !== -1 || k === 2) {
      return "pane";
    }
    if (kn.indexOf("mantle") !== -1 || k === 3) {
      return "mantle";
    }
    if (kn.indexOf("ladder") !== -1 || kn.indexOf("catch") !== -1 || k === 4 || k === 5) {
      return "ladder";
    }
    if (kn.indexOf("jump") !== -1 || k === 6 || k === 7 || k === 8) {
      return "jump";
    }
    return "drop";
  }

  function linkLabel(lk) {
    if (lk.kind_name) {
      return lk.kind_name;
    }
    if (lk.move_kind) {
      return lk.move_kind;
    }
    const cat = classifyLink(lk);
    if (cat === "pane") { return "Glass"; }
    if (cat === "mantle") { return "Mantle"; }
    if (cat === "ladder") { return "Ladder"; }
    if (cat === "jump") { return "Jump"; }
    return "Drop";
  }

  function linkStart(lk) {
    return lk.start || lk.src || [0, 0, 0];
  }

  function linkEnd(lk) {
    return lk.end || lk.dst || [0, 0, 0];
  }

  function isLinkDisabled(lk, disabledSet) {
    return disabledSet.has(lk.id) || Boolean(lk.disabled);
  }

  function isLinkVisibleByFilter(lk, isDis) {
    if (isDis && !state.linkKinds.disabled) {
      return false;
    }
    const cat = classifyLink(lk);
    return Boolean(state.linkKinds[cat]);
  }

  function elevationRgb(z, zmin, zmax) {
    const span = Math.max(1.0, zmax - zmin);
    const t = clamp((z - zmin) / span, 0, 1);
    let r, g, b;
    if (t < 0.5) {
      const k = t * 2.0;
      r = 32 + (58 - 32) * k;
      g = 96 + (152 - 96) * k;
      b = 128 + (92 - 128) * k;
    } else {
      const k = (t - 0.5) * 2.0;
      r = 58 + (214 - 58) * k;
      g = 152 + (165 - 152) * k;
      b = 92 + (64 - 92) * k;
    }
    return [r / 255, g / 255, b / 255];
  }

  function skyAreaRgb(area) {
    const sv = area.sky_vis;
    if (sv == null || sv < 0) {
      return [0.28, 0.34, 0.38];
    }
    if (area.roof || sv < 0.08) {
      return [0.145, 0.282, 0.725]; // Roofed deep blue
    }
    if (sv < 0.52) {
      return [0.055, 0.675, 0.729]; // Wall-shaded cyan
    }
    return [0.933, 0.408, 0.133]; // Sky-exposed warm orange
  }

  function stanceName(stance) {
    const s = Number(stance || 0);
    if (s >= 3) { return "Prone"; }
    if (s >= 2) { return "Crouch"; }
    return "Stand";
  }

  function supportsWaterTiers() {
    return Boolean(state.gameProfile && state.gameProfile.supports_water_tiers);
  }

  function supportsTankCorridors() {
    return Boolean(state.gameProfile && state.gameProfile.supports_tank_corridors);
  }

  function waterTierRgb(tier) {
    const wt = Number(tier || 0);
    if (wt >= 3) { return [0.31, 0.27, 0.90]; }
    if (wt === 2) { return [0.15, 0.39, 0.92]; }
    if (wt === 1) { return [0.22, 0.74, 0.97]; }
    return [0.24, 0.32, 0.34];
  }

  function areaRgb(area, zmin, zmax) {
    let mode = state.colorMode;
    if (state.layers.sky) {
      mode = "sky";
    } else if (state.layers.zones && mode === "height") {
      mode = "zone";
    }
    if (mode === "sky") {
      return skyAreaRgb(area);
    }
    if (mode === "water") {
      const wt = Number(area.water_tier || 0);
      return wt > 0 ? waterTierRgb(wt) : [0.24, 0.32, 0.34];
    }
    if (mode === "stance") {
      const st = Number(area.stance || 0);
      if (st >= 3) { return [0.90, 0.25, 0.25]; }
      if (st >= 2) { return [0.96, 0.62, 0.05]; }
      return [0.16, 0.72, 0.62];
    }
    if (mode === "zone") {
      const zid = area.zone_id;
      if (zid != null && zid >= 0) {
        const c = ZONE_PAL16[zid % ZONE_PAL16.length];
        return [c[0] / 255, c[1] / 255, c[2] / 255];
      }
      return [0.25, 0.31, 0.34];
    }
    if (mode === "uniform") {
      return [0.18, 0.68, 0.62];
    }
    return elevationRgb(Number(area.z || 0), zmin, zmax);
  }

  function rgbCss(rgb, alpha) {
    return "rgba(" + Math.round(rgb[0] * 255) + "," + Math.round(rgb[1] * 255) + "," + Math.round(rgb[2] * 255) + "," + alpha + ")";
  }

  function vantageRgb(v) {
    const fl = Number(v.flags || 0);
    if (fl & 0x10) { return [0.22, 0.78, 1.0]; }   // glass
    if (fl & 0x40) { return [0.96, 0.44, 0.72]; }  // narrow ledge
    if ((fl & 0x08) && Number(v.drop_height || 0) >= 128) { return [1.0, 0.42, 0.16]; }
    if (fl & 0x02) { return [0.14, 0.92, 0.86]; }  // sill cover
    if (fl & 0x01) { return [0.98, 0.80, 0.14]; }  // high ground
    if (fl & 0x08) { return [0.98, 0.58, 0.22]; }  // has drop
    return [0.24, 0.94, 0.56];
  }

  function effectiveCutZ() {
    if (!state.preview || !state.preview.bounds) {
      return 1e9;
    }
    if (state.allFloors) {
      return Number(state.preview.bounds.zmax || 0) + 10000;
    }
    return state.sliceZ;
  }

  function isZOnFloor(z) {
    if (state.allFloors) {
      return true;
    }
    return Math.abs(z - state.sliceZ) <= state.sliceBand;
  }

  // -----------------------------------------------------------------------
  // Smear-Free Backing Store Sync (2D, WebGL2 3D, and HUD Overlay)
  // -----------------------------------------------------------------------
  function syncCanvasBackingStore(canvas) {
    const rect = els.canvasStage.getBoundingClientRect();
    const cw = Math.max(1, Math.round(rect.width));
    const ch = Math.max(1, Math.round(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const bw = Math.max(1, Math.round(cw * dpr));
    const bh = Math.max(1, Math.round(ch * dpr));
    if (canvas.width !== bw || canvas.height !== bh) {
      canvas.width = bw;
      canvas.height = bh;
    }
    return { cw: cw, ch: ch, bw: bw, bh: bh, dpr: dpr };
  }

  function resizeViewports() {
    if (state.viewMode === "2d") {
      syncCanvasBackingStore(els.canvas);
      render2D();
    } else {
      syncCanvasBackingStore(els.canvas3D);
      syncCanvasBackingStore(els.canvasHud);
      requestRender3D();
    }
  }

  // -----------------------------------------------------------------------
  // 2D Coordinate Transforms & Smear-Free High-DPI Renderer
  // -----------------------------------------------------------------------
  function worldToScreen(wx, wy, cw, ch) {
    const w = cw || els.canvasStage.clientWidth || 800;
    const h = ch || els.canvasStage.clientHeight || 600;
    return {
      x: w * 0.5 + (wx - state.cam.cx) * state.cam.scale,
      y: h * 0.5 - (wy - state.cam.cy) * state.cam.scale,
    };
  }

  function screenToWorld(sx, sy, cw, ch) {
    const w = cw || els.canvasStage.clientWidth || 800;
    const h = ch || els.canvasStage.clientHeight || 600;
    return {
      x: state.cam.cx + (sx - w * 0.5) / state.cam.scale,
      y: state.cam.cy - (sy - h * 0.5) / state.cam.scale,
    };
  }

  function render2D() {
    const dim = syncCanvasBackingStore(els.canvas);
    const ctx = els.canvas.getContext("2d");
    if (!ctx) {
      return;
    }
    const cw = dim.cw;
    const ch = dim.ch;

    // Clear & fill the FULL physical backing store first (eliminates bottom-edge DPR smear)
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, dim.bw, dim.bh);
    ctx.fillStyle = "#11151c";
    ctx.fillRect(0, 0, dim.bw, dim.bh);
    ctx.setTransform(dim.bw / cw, 0, 0, dim.bh / ch, 0, 0);

    drawGrid2D(ctx, cw, ch);

    if (!state.preview) {
      return;
    }

    const p = state.preview;
    const b = p.bounds || { zmin: -100, zmax: 100 };
    const zmin = Number(b.zmin || 0);
    const zmax = Number(b.zmax || 1);
    const disabledSet = new Set(state.overrides.disabled_links || []);

    // 1. Navmesh Areas (dim off-floor first, active floor on top)
    if (state.layers.areas && p.areas && p.areas.length) {
      if (!state.allFloors) {
        for (let i = 0; i < p.areas.length; i++) {
          const a = p.areas[i];
          if (isZOnFloor(a.z)) { continue; }
          drawAreaPoly2D(
            ctx,
            a.poly || a.poly_3d,
            state.layers.areaFill ? "rgba(65, 82, 74, 0.14)" : null,
            state.layers.edges ? "rgba(80, 100, 90, 0.16)" : null,
            cw,
            ch
          );
        }
      }
      for (let i = 0; i < p.areas.length; i++) {
        const a = p.areas[i];
        if (!isZOnFloor(a.z)) { continue; }
        const rgb = areaRgb(a, zmin, zmax);
        drawAreaPoly2D(
          ctx,
          a.poly || a.poly_3d,
          state.layers.areaFill ? rgbCss(rgb, 0.44) : null,
          state.layers.edges ? rgbCss(rgb, 0.80) : null,
          cw,
          ch
        );
      }
      if (state.layers.crouch) {
        ctx.save();
        ctx.lineWidth = 1.6;
        for (let i = 0; i < p.areas.length; i++) {
          const a = p.areas[i];
          if (Number(a.stance || 0) < 2 || !isZOnFloor(a.z)) { continue; }
          drawAreaPoly2D(
            ctx,
            a.poly || a.poly_3d,
            "rgba(245, 158, 11, 0.56)",
            "rgba(255, 204, 38, 0.98)",
            cw,
            ch
          );
        }
        ctx.restore();
      }
      if (state.layers.water && supportsWaterTiers()) {
        ctx.save();
        ctx.lineWidth = 1.4;
        for (let i = 0; i < p.areas.length; i++) {
          const a = p.areas[i];
          const wt = Number(a.water_tier || 0);
          if (wt <= 0 || !isZOnFloor(a.z)) { continue; }
          const wrgb = waterTierRgb(wt);
          drawAreaPoly2D(
            ctx,
            a.poly || a.poly_3d,
            rgbCss(wrgb, 0.54),
            rgbCss(wrgb, 0.94),
            cw,
            ch
          );
        }
        ctx.restore();
      }
    }

    // 1b. Tank Corridors (.bvt1, T4 only)
    if (state.layers.tanks && supportsTankCorridors() && p.tanks && p.tanks.nodes && p.tanks.edges) {
      const tNodes = p.tanks.nodes;
      const tEdges = p.tanks.edges;
      ctx.save();
      ctx.strokeStyle = "rgba(245, 158, 11, 0.90)";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      for (let i = 0; i < tEdges.length; i++) {
        const u = tNodes[tEdges[i][0]];
        const v = tNodes[tEdges[i][1]];
        if (!u || !v) { continue; }
        if (!state.allFloors && !isZOnFloor(u.pos[2]) && !isZOnFloor(v.pos[2])) { continue; }
        const pa = worldToScreen(u.pos[0], u.pos[1], cw, ch);
        const pb = worldToScreen(v.pos[0], v.pos[1], cw, ch);
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
      }
      ctx.stroke();
      ctx.fillStyle = "#fbbf24";
      for (let i = 0; i < tNodes.length; i++) {
        const nd = tNodes[i];
        if (!isZOnFloor(nd.pos[2])) { continue; }
        const pt = worldToScreen(nd.pos[0], nd.pos[1], cw, ch);
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, 2.6, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }

    // 2. One-Way Drop Portals
    if (state.layers.areas && state.layers.portals && p.portals && p.portals.length) {
      let pairSet = null;
      ctx.strokeStyle = "#ff8c26";
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      for (let i = 0; i < p.portals.length; i++) {
        const pr = p.portals[i];
        let isOneWay;
        if (typeof pr.one_way === "boolean") {
          isOneWay = pr.one_way;
        } else {
          if (pairSet === null) { pairSet = buildPortalPairSet(p.portals); }
          isOneWay = !pairSet.has(pr.b + ":" + pr.a);
        }
        if (!isOneWay) { continue; }
        if (!isZOnFloor(pr.p0[2]) && !isZOnFloor(pr.p1[2])) { continue; }
        const a = worldToScreen(pr.p0[0], pr.p0[1], cw, ch);
        const bb = worldToScreen(pr.p1[0], pr.p1[1], cw, ch);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(bb.x, bb.y);
      }
      ctx.stroke();
    }

    // 3. Props/Viewblockers (kind 0/1) & Semi-Opaque Foliage (kind 2) 2D OBB Footprints
    if ((state.layers.viewblockers || state.layers.foliage) && p.foliage && p.foliage.length) {
      for (let i = 0; i < p.foliage.length; i++) {
        const obb = p.foliage[i];
        const isBlocker = obb.kind === 0 || obb.kind === 1;
        if (isBlocker && !state.layers.viewblockers && !state.layers.foliage) { continue; }
        if (!isBlocker && !state.layers.foliage) { continue; }
        if (isBlocker && !state.layers.viewblockers) { continue; }
        if (!isZOnFloor(obb.center[2])) { continue; }
        const corners = computeObbCorners(obb);
        const base = [corners[0], corners[1], corners[3], corners[2]];
        ctx.beginPath();
        for (let j = 0; j < 4; j++) {
          const pt = worldToScreen(base[j][0], base[j][1], cw, ch);
          if (j === 0) { ctx.moveTo(pt.x, pt.y); } else { ctx.lineTo(pt.x, pt.y); }
        }
        ctx.closePath();
        if (obb.kind === 0) {
          ctx.fillStyle = "rgba(235, 112, 62, 0.25)";
          ctx.strokeStyle = "rgba(255, 134, 84, 0.88)";
        } else if (obb.kind === 1) {
          ctx.fillStyle = "rgba(200, 154, 100, 0.26)";
          ctx.strokeStyle = "rgba(218, 174, 118, 0.90)";
        } else {
          ctx.fillStyle = "rgba(34, 197, 94, 0.22)";
          ctx.strokeStyle = "rgba(74, 222, 128, 0.85)";
        }
        ctx.lineWidth = 1.1;
        ctx.fill();
        ctx.stroke();
      }
    }

    // 4. Tactical Zones
    if (state.layers.zones && p.zones && p.zones.length) {
      ctx.font = "10px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      for (let i = 0; i < p.zones.length; i++) {
        const z = p.zones[i];
        const onFloor = isZOnFloor(z.center[2]);
        const pt = worldToScreen(z.center[0], z.center[1], cw, ch);
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, onFloor ? 8 : 4, 0, Math.PI * 2);
        const zc = ZONE_PAL16[z.id % ZONE_PAL16.length];
        ctx.fillStyle = "rgba(" + zc[0] + "," + zc[1] + "," + zc[2] + "," + (onFloor ? "0.28" : "0.08") + ")";
        ctx.strokeStyle = "rgba(" + zc[0] + "," + zc[1] + "," + zc[2] + "," + (onFloor ? "0.92" : "0.25") + ")";
        ctx.lineWidth = 1.2;
        ctx.fill();
        ctx.stroke();
        if (onFloor && state.cam.scale > 0.14) {
          ctx.fillStyle = "#e6f9ff";
          ctx.fillText("Z" + z.id, pt.x, pt.y);
        }
      }
    }

    // 5. Vantages (.btc1)
    if (state.layers.vantages && p.vantages && p.vantages.length) {
      for (let i = 0; i < p.vantages.length; i++) {
        const v = p.vantages[i];
        const onFloor = isZOnFloor(v.pos[2]);
        const a = worldToScreen(v.pos[0], v.pos[1], cw, ch);
        const aimPt = v.aim || [v.pos[0] + (v.dir ? v.dir[0] * 60 : 0), v.pos[1] + (v.dir ? v.dir[1] * 60 : 0), v.pos[2]];
        const bb = worldToScreen(aimPt[0], aimPt[1], cw, ch);
        const col = rgbCss(vantageRgb(v), onFloor ? 0.95 : 0.22);
        ctx.strokeStyle = onFloor ? "#facc15" : "rgba(250, 204, 21, 0.22)";
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(bb.x, bb.y);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(a.x, a.y, onFloor ? 4.2 : 2.2, 0, Math.PI * 2);
        ctx.fillStyle = col;
        ctx.fill();
      }
    }

    // 6. Traversal Links (clickable)
    if (state.layers.links && p.links && p.links.length) {
      for (let i = 0; i < p.links.length; i++) {
        const lk = p.links[i];
        const isDis = isLinkDisabled(lk, disabledSet);
        if (!isLinkVisibleByFilter(lk, isDis)) { continue; }
        const s = linkStart(lk);
        const e = linkEnd(lk);
        const onFloor = state.allFloors || isZOnFloor(s[2]) || isZOnFloor(e[2]);
        const isHov = state.hoverLink && state.hoverLink.id === lk.id;
        drawLink2D(ctx, lk, isDis, onFloor, isHov, cw, ch);
      }
    }

    // 7. Spawns + Warnings
    if (state.layers.spawns && p.spawns && p.spawns.length) {
      for (let i = 0; i < p.spawns.length; i++) {
        const sp = p.spawns[i];
        const onFloor = isZOnFloor(sp.pos[2]);
        const pt = worldToScreen(sp.pos[0], sp.pos[1], cw, ch);
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, sp.snapped ? (onFloor ? 3.2 : 2.0) : 5.0, 0, Math.PI * 2);
        ctx.fillStyle = sp.snapped ? (onFloor ? "#7ee787" : "rgba(126, 231, 135, 0.22)") : "#ff7b72";
        ctx.fill();
        if (!sp.snapped) {
          ctx.strokeStyle = "#ffffff";
          ctx.lineWidth = 1.2;
          ctx.stroke();
        }
      }
    }

    if (state.layers.spawns && state.readiness && state.readiness.warnings && state.readiness.warnings.length) {
      for (let i = 0; i < state.readiness.warnings.length; i++) {
        const w = state.readiness.warnings[i];
        if (!w.pos || w.pos.length < 2) { continue; }
        const pt = worldToScreen(w.pos[0], w.pos[1], cw, ch);
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, 7.5, 0, Math.PI * 2);
        ctx.strokeStyle = "#e6b44c";
        ctx.lineWidth = 2.0;
        ctx.stroke();
      }
    }

    // 8. Extra Flood Seed Points
    if (state.layers.seeds && state.overrides.extra_seed_points && state.overrides.extra_seed_points.length) {
      for (let i = 0; i < state.overrides.extra_seed_points.length; i++) {
        const s = state.overrides.extra_seed_points[i];
        const pt = worldToScreen(s[0], s[1], cw, ch);
        ctx.save();
        ctx.translate(pt.x, pt.y);
        ctx.rotate(Math.PI / 4);
        ctx.fillStyle = "#48c9d8";
        ctx.strokeStyle = "#08120a";
        ctx.lineWidth = 1.5;
        ctx.fillRect(-5, -5, 10, 10);
        ctx.strokeRect(-5, -5, 10, 10);
        ctx.restore();
      }
    }

    // 9. Click-to-zoom ping animation
    if (state.ping) {
      const elapsed = performance.now() - state.ping.t0;
      if (elapsed < 1600) {
        const k = (elapsed % 800) / 800;
        const pt = worldToScreen(state.ping.x, state.ping.y, cw, ch);
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, 8 + k * 34, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(230, 180, 76, " + (1 - k).toFixed(2) + ")";
        ctx.lineWidth = 2.4;
        ctx.stroke();
        requestAnimationFrame(render2D);
      } else {
        state.ping = null;
      }
    }
  }

  function drawGrid2D(ctx, cw, ch) {
    const stepWorld = state.cam.scale > 0.3 ? 128 : state.cam.scale > 0.12 ? 256 : 512;
    const tl = screenToWorld(0, 0, cw, ch);
    const br = screenToWorld(cw, ch, cw, ch);
    const x0 = Math.floor(Math.min(tl.x, br.x) / stepWorld) * stepWorld;
    const x1 = Math.ceil(Math.max(tl.x, br.x) / stepWorld) * stepWorld;
    const y0 = Math.floor(Math.min(tl.y, br.y) / stepWorld) * stepWorld;
    const y1 = Math.ceil(Math.max(tl.y, br.y) / stepWorld) * stepWorld;

    ctx.strokeStyle = "rgba(86, 110, 148, 0.22)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = x0; x <= x1; x += stepWorld) {
      const p = worldToScreen(x, 0, cw, ch);
      ctx.moveTo(p.x, 0);
      ctx.lineTo(p.x, ch);
    }
    for (let y = y0; y <= y1; y += stepWorld) {
      const p = worldToScreen(0, y, cw, ch);
      ctx.moveTo(0, p.y);
      ctx.lineTo(cw, p.y);
    }
    ctx.stroke();
  }

  function drawAreaPoly2D(ctx, poly, fill, stroke, cw, ch) {
    if (!poly || poly.length < 3) {
      return;
    }
    ctx.beginPath();
    const p0 = worldToScreen(poly[0][0], poly[0][1], cw, ch);
    ctx.moveTo(p0.x, p0.y);
    for (let j = 1; j < poly.length; j++) {
      const pj = worldToScreen(poly[j][0], poly[j][1], cw, ch);
      ctx.lineTo(pj.x, pj.y);
    }
    ctx.closePath();
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 0.7;
      ctx.stroke();
    }
  }

  function drawLink2D(ctx, lk, isDis, onFloor, isHov, cw, ch) {
    const s = linkStart(lk);
    const e = linkEnd(lk);
    const a = worldToScreen(s[0], s[1], cw, ch);
    const b = worldToScreen(e[0], e[1], cw, ch);
    const cat = classifyLink(lk);
    ctx.save();
    ctx.globalAlpha = onFloor || isHov ? 1.0 : 0.2;
    ctx.strokeStyle = isHov ? "#ffffff" : (isDis ? LINK_HEX.disabled : LINK_HEX[cat]);
    ctx.lineWidth = isHov ? 3.5 : isDis ? 2.2 : 1.9;
    if (isDis) {
      ctx.setLineDash([5, 4]);
    }
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
    ctx.setLineDash([]);

    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    if (len > 4) {
      const ux = dx / len;
      const uy = dy / len;
      const sz = isHov ? 7 : 5;
      ctx.fillStyle = ctx.strokeStyle;
      ctx.beginPath();
      ctx.moveTo(b.x, b.y);
      ctx.lineTo(b.x - ux * sz - uy * sz * 0.55, b.y - uy * sz + ux * sz * 0.55);
      ctx.lineTo(b.x - ux * sz + uy * sz * 0.55, b.y - uy * sz - ux * sz * 0.55);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  // -----------------------------------------------------------------------
  // WebGL2 3D Math Helpers
  // -----------------------------------------------------------------------
  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad * 0.5);
    const nf = 1.0 / (near - far);
    return new Float32Array([
      f / aspect, 0, 0, 0,
      0, f, 0, 0,
      0, 0, (far + near) * nf, -1,
      0, 0, 2 * far * near * nf, 0,
    ]);
  }

  function mat4LookAt(eye, target, up) {
    let zx = eye[0] - target[0];
    let zy = eye[1] - target[1];
    let zz = eye[2] - target[2];
    const zl = Math.hypot(zx, zy, zz) || 1;
    zx /= zl; zy /= zl; zz /= zl;

    let xx = up[1] * zz - up[2] * zy;
    let xy = up[2] * zx - up[0] * zz;
    let xz = up[0] * zy - up[1] * zx;
    const xl = Math.hypot(xx, xy, xz) || 1;
    xx /= xl; xy /= xl; xz /= xl;

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    return new Float32Array([
      xx, yx, zx, 0,
      xy, yy, zy, 0,
      xz, yz, zz, 0,
      -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
      -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
      -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
      1,
    ]);
  }

  function mat4Mul(a, b) {
    const o = new Float32Array(16);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        o[j * 4 + i] =
          a[0 * 4 + i] * b[j * 4 + 0] +
          a[1 * 4 + i] * b[j * 4 + 1] +
          a[2 * 4 + i] * b[j * 4 + 2] +
          a[3 * 4 + i] * b[j * 4 + 3];
      }
    }
    return o;
  }

  function mat4Invert(m) {
    const inv = new Float32Array(16);
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if (Math.abs(det) < 1e-12) {
      return null;
    }
    det = 1.0 / det;
    for (let i = 0; i < 16; i++) {
      inv[i] *= det;
    }
    return inv;
  }

  function cam3Dir() {
    const c = state.cam3;
    return [
      Math.cos(c.pitch) * Math.cos(c.yaw),
      Math.cos(c.pitch) * Math.sin(c.yaw),
      Math.sin(c.pitch),
    ];
  }

  function cam3Eye() {
    const c = state.cam3;
    const u = cam3Dir();
    return [c.tx + c.dist * u[0], c.ty + c.dist * u[1], c.tz + c.dist * u[2]];
  }

  function cam3SetEye(eye, dist) {
    const c = state.cam3;
    const u = cam3Dir();
    c.dist = dist;
    c.tx = eye[0] - u[0] * dist;
    c.ty = eye[1] - u[1] * dist;
    c.tz = eye[2] - u[2] * dist;
  }

  function setFlyMode(on) {
    const c = state.cam3;
    if (Boolean(on) === c.fly) {
      return;
    }
    const e = cam3Eye();
    c.fly = Boolean(on);
    cam3SetEye(e, c.fly ? 80 : 420);
    updateModeUI();
    requestRender3D();
  }

  function project3D(pt, cw, ch) {
    const m = state.cam3.mvp;
    if (!m) {
      return null;
    }
    const x = pt[0], y = pt[1], z = pt[2];
    const cx = m[0] * x + m[4] * y + m[8] * z + m[12];
    const cy = m[1] * x + m[5] * y + m[9] * z + m[13];
    const cz = m[2] * x + m[6] * y + m[10] * z + m[14];
    const cwVal = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (cwVal <= 1e-4) {
      return null;
    }
    const ndx = cx / cwVal;
    const ndy = cy / cwVal;
    const ndz = cz / cwVal;
    if (ndz < -1.02 || ndz > 1.02) {
      return null;
    }
    return [
      (ndx * 0.5 + 0.5) * cw,
      (0.5 - ndy * 0.5) * ch,
      cwVal,
    ];
  }

  function unprojectRay(sx, sy, cw, ch) {
    const inv = state.cam3.invMvp;
    if (!inv) {
      return null;
    }
    const nx = (sx / Math.max(1, cw)) * 2 - 1;
    const ny = 1 - (sy / Math.max(1, ch)) * 2;
    function unp(nz) {
      const rx = inv[0] * nx + inv[4] * ny + inv[8] * nz + inv[12];
      const ry = inv[1] * nx + inv[5] * ny + inv[9] * nz + inv[13];
      const rz = inv[2] * nx + inv[6] * ny + inv[10] * nz + inv[14];
      const rw = inv[3] * nx + inv[7] * ny + inv[11] * nz + inv[15];
      if (Math.abs(rw) < 1e-8) { return null; }
      return [rx / rw, ry / rw, rz / rw];
    }
    const p0 = unp(-1);
    const p1 = unp(1);
    if (!p0 || !p1) {
      return null;
    }
    const dx = p1[0] - p0[0], dy = p1[1] - p0[1], dz = p1[2] - p0[2];
    const dl = Math.hypot(dx, dy, dz) || 1;
    return { o: p0, d: [dx / dl, dy / dl, dz / dl] };
  }

  function rayTriangleHit(o, d, v0, v1, v2) {
    const e1x = v1[0] - v0[0], e1y = v1[1] - v0[1], e1z = v1[2] - v0[2];
    const e2x = v2[0] - v0[0], e2y = v2[1] - v0[1], e2z = v2[2] - v0[2];
    const px = d[1] * e2z - d[2] * e2y;
    const py = d[2] * e2x - d[0] * e2z;
    const pz = d[0] * e2y - d[1] * e2x;
    const det = e1x * px + e1y * py + e1z * pz;
    if (Math.abs(det) < 1e-7) { return -1; }
    const invDet = 1.0 / det;
    const tx = o[0] - v0[0], ty = o[1] - v0[1], tz = o[2] - v0[2];
    const u = (tx * px + ty * py + tz * pz) * invDet;
    if (u < 0 || u > 1) { return -1; }
    const qx = ty * e1z - tz * e1y;
    const qy = tz * e1x - tx * e1z;
    const qz = tx * e1y - ty * e1x;
    const v = (d[0] * qx + d[1] * qy + d[2] * qz) * invDet;
    if (v < 0 || u + v > 1) { return -1; }
    const t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
    return t > 1e-3 ? t : -1;
  }

  function raycastWorldPoint(sx, sy) {
    const rect = els.canvasStage.getBoundingClientRect();
    const ray = unprojectRay(sx, sy, rect.width, rect.height);
    if (!ray) {
      return null;
    }
    const cut = effectiveCutZ();
    let bestT = Infinity;
    let bestPt = null;
    const tris = glState.areaTris;
    for (let i = 0; i < tris.length; i++) {
      const tr = tris[i];
      if (tr[3] > cut) { continue; }
      const t = rayTriangleHit(ray.o, ray.d, tr[0], tr[1], tr[2]);
      if (t > 0 && t < bestT) {
        bestT = t;
        bestPt = [
          ray.o[0] + ray.d[0] * t,
          ray.o[1] + ray.d[1] * t,
          ray.o[2] + ray.d[2] * t,
        ];
      }
    }
    if (state.layers.mesh && glState.mesh.pos && glState.mesh.idx && glState.mesh.count >= 3) {
      const mp = glState.mesh.pos;
      const mi = glState.mesh.idx;
      const nIdx = glState.mesh.count;
      const v0 = [0, 0, 0], v1 = [0, 0, 0], v2 = [0, 0, 0];
      for (let i = 0; i < nIdx; i += 3) {
        const i0 = mi[i] * 3, i1 = mi[i + 1] * 3, i2 = mi[i + 2] * 3;
        const z0 = mp[i0 + 2], z1 = mp[i1 + 2], z2 = mp[i2 + 2];
        if (z0 > cut && z1 > cut && z2 > cut) { continue; }
        v0[0] = mp[i0]; v0[1] = mp[i0 + 1]; v0[2] = z0;
        v1[0] = mp[i1]; v1[1] = mp[i1 + 1]; v1[2] = z1;
        v2[0] = mp[i2]; v2[1] = mp[i2 + 1]; v2[2] = z2;
        const t = rayTriangleHit(ray.o, ray.d, v0, v1, v2);
        if (t > 0 && t < bestT) {
          const hitZ = ray.o[2] + ray.d[2] * t;
          if (hitZ <= cut) {
            bestT = t;
            bestPt = [
              ray.o[0] + ray.d[0] * t,
              ray.o[1] + ray.d[1] * t,
              hitZ,
            ];
          }
        }
      }
    }
    if (bestPt) {
      return bestPt;
    }
    // Fallback to horizontal plane at current sliceZ or map mid-Z
    const b = (state.preview && state.preview.bounds) || { zmin: 0, zmax: 0 };
    const planeZ = state.allFloors ? (Number(b.zmin || 0) + Number(b.zmax || 0)) * 0.5 : state.sliceZ;
    if (Math.abs(ray.d[2]) > 1e-4) {
      const t = (planeZ - ray.o[2]) / ray.d[2];
      if (t > 0 && t < 50000) {
        return [
          ray.o[0] + ray.d[0] * t,
          ray.o[1] + ray.d[1] * t,
          planeZ,
        ];
      }
    }
    return null;
  }

  function raycastHover3D(sx, sy) {
    const rect = els.canvasStage.getBoundingClientRect();
    const ray = unprojectRay(sx, sy, rect.width, rect.height);
    if (!ray) {
      return null;
    }
    const cut = effectiveCutZ();
    let bestT = Infinity;
    let bestPt = null;
    let bestAreaIdx = -1;
    const tris = glState.areaTris;
    for (let i = 0; i < tris.length; i++) {
      const tr = tris[i];
      if (tr[3] > cut) { continue; }
      const t = rayTriangleHit(ray.o, ray.d, tr[0], tr[1], tr[2]);
      if (t > 0 && t < bestT) {
        bestT = t;
        bestAreaIdx = tr[4];
        bestPt = [
          ray.o[0] + ray.d[0] * t,
          ray.o[1] + ray.d[1] * t,
          ray.o[2] + ray.d[2] * t,
        ];
      }
    }
    if (bestPt) {
      return { pt: bestPt, areaIdx: bestAreaIdx };
    }
    const b = (state.preview && state.preview.bounds) || { zmin: 0, zmax: 0 };
    const planeZ = state.allFloors ? (Number(b.zmin || 0) + Number(b.zmax || 0)) * 0.5 : cut;
    if (Math.abs(ray.d[2]) > 1e-4) {
      const t = (planeZ - ray.o[2]) / ray.d[2];
      if (t > 0 && t < 50000) {
        return {
          pt: [
            ray.o[0] + ray.d[0] * t,
            ray.o[1] + ray.d[1] * t,
            planeZ,
          ],
          areaIdx: -1,
        };
      }
    }
    return null;
  }

  function formatCoordLabel(pt, areaIdx) {
    let txt = "X: " + Math.round(pt[0]) + "  Y: " + Math.round(pt[1]) + "  Z: " + Math.round(pt[2]);
    if (areaIdx != null && areaIdx >= 0 && state.preview && state.preview.areas && areaIdx < state.preview.areas.length) {
      const a = state.preview.areas[areaIdx];
      const aid = a.id != null ? a.id : areaIdx;
      const zTag = (a.zone_id != null && a.zone_id >= 0) ? (" Z" + a.zone_id) : "";
      const wTag = (supportsWaterTiers() && Number(a.water_tier || 0) > 0) ? (" W" + Number(a.water_tier)) : "";
      txt += "  [A" + aid + zTag + " " + stanceName(a.stance) + wTag + "]";
    }
    return txt;
  }

  function setCoordReadout(txt) {
    state.lastCoordText = txt;
    if (!state.coordFlashTimer) {
      els.coordReadout.textContent = txt;
    }
  }

  function copyTextFallback(txt) {
    const ta = document.createElement("textarea");
    ta.value = txt;
    ta.setAttribute("readonly", "");
    ta.style.position = "fixed";
    ta.style.left = "-9999px";
    ta.style.top = "-9999px";
    document.body.appendChild(ta);
    ta.select();
    try {
      document.execCommand("copy");
    } catch (_err) {
      // Ignore if host blocks execCommand
    }
    document.body.removeChild(ta);
  }

  function copyCursorCoords(ptOverride) {
    let pt = ptOverride;
    if (!pt) {
      if (state.cursorWorld) {
        pt = [state.cursorWorld.x, state.cursorWorld.y, state.cursorWorld.z];
      } else if (state.viewMode === "3d") {
        pt = [state.cam3.tx, state.cam3.ty, state.cam3.tz];
      } else {
        const b = (state.preview && state.preview.bounds) || { zmin: 0, zmax: 0 };
        const z = state.allFloors ? (Number(b.zmin || 0) + Number(b.zmax || 0)) * 0.5 : state.sliceZ;
        pt = [state.cam.cx, state.cam.cy, z];
      }
    }
    const txt = Math.round(pt[0]) + " " + Math.round(pt[1]) + " " + Math.round(pt[2]);
    if (navigator.clipboard && typeof navigator.clipboard.writeText === "function") {
      navigator.clipboard.writeText(txt).catch(function () {
        copyTextFallback(txt);
      });
    } else {
      copyTextFallback(txt);
    }
    const flashMsg = "Copied: " + txt;
    els.coordReadout.textContent = flashMsg;
    const sb = document.querySelector(".status-spacer");
    if (sb) { sb.textContent = flashMsg; }
    if (state.coordFlashTimer) {
      clearTimeout(state.coordFlashTimer);
    }
    state.coordFlashTimer = setTimeout(function () {
      state.coordFlashTimer = 0;
      els.coordReadout.textContent = state.lastCoordText;
      if (sb) { sb.textContent = "Ready"; }
    }, 1200);
  }

  // -----------------------------------------------------------------------
  // WebGL2 Initialization & Shaders
  // -----------------------------------------------------------------------
  function compileShader(gl, type, src) {
    const sh = gl.createShader(type);
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
      const log = gl.getShaderInfoLog(sh);
      gl.deleteShader(sh);
      throw new Error("Shader compile failed: " + log);
    }
    return sh;
  }

  function createProgram(gl, vsSrc, fsSrc) {
    const p = gl.createProgram();
    gl.attachShader(p, compileShader(gl, gl.VERTEX_SHADER, vsSrc));
    gl.attachShader(p, compileShader(gl, gl.FRAGMENT_SHADER, fsSrc));
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
      const log = gl.getProgramInfoLog(p);
      gl.deleteProgram(p);
      throw new Error("Program link failed: " + log);
    }
    return p;
  }

  function initWebGL2() {
    const gl = els.canvas3D.getContext("webgl2", { antialias: true, alpha: false, preserveDrawingBuffer: false });
    if (!gl) {
      state.webglOk = false;
      state.viewMode = "2d";
      return false;
    }
    try {
      const meshProg = createProgram(
        gl,
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform mat4 uMVP;\n" +
        "layout(location=0) in vec3 aPos;\n" +
        "out vec3 vWorld;\n" +
        "void main() { vWorld = aPos; gl_Position = uMVP * vec4(aPos, 1.0); }\n",
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform float uCutZ;\n" +
        "uniform vec4 uColor;\n" +
        "in vec3 vWorld;\n" +
        "out vec4 oCol;\n" +
        "void main() {\n" +
        "  if (vWorld.z > uCutZ) discard;\n" +
        "  vec3 n = normalize(cross(dFdx(vWorld), dFdy(vWorld)));\n" +
        "  float key = abs(dot(n, normalize(vec3(0.38, 0.56, 0.74))));\n" +
        "  float rim = abs(dot(n, normalize(vec3(-0.62, -0.34, 0.70))));\n" +
        "  float lit = 0.28 + 0.56 * key + 0.16 * rim;\n" +
        "  oCol = vec4(uColor.rgb * lit, uColor.a);\n" +
        "}\n"
      );

      const colorProg = createProgram(
        gl,
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform mat4 uMVP;\n" +
        "uniform float uLift;\n" +
        "layout(location=0) in vec3 aPos;\n" +
        "layout(location=1) in vec4 aCol;\n" +
        "out vec4 vCol;\n" +
        "out float vWorldZ;\n" +
        "void main() { vWorldZ = aPos.z; vCol = aCol; gl_Position = uMVP * vec4(aPos.x, aPos.y, aPos.z + uLift, 1.0); }\n",
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform float uCutZ;\n" +
        "uniform float uCutMargin;\n" +
        "in vec4 vCol;\n" +
        "in float vWorldZ;\n" +
        "out vec4 oCol;\n" +
        "void main() { if (vWorldZ > uCutZ + uCutMargin) discard; oCol = vCol; }\n"
      );

      const pointProg = createProgram(
        gl,
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform mat4 uMVP;\n" +
        "layout(location=0) in vec3 aPos;\n" +
        "layout(location=1) in vec4 aCol;\n" +
        "layout(location=2) in vec2 aSizeShape;\n" +
        "out vec4 vCol;\n" +
        "out float vShape;\n" +
        "out float vWorldZ;\n" +
        "void main() {\n" +
        "  vWorldZ = aPos.z; vCol = aCol; vShape = aSizeShape.y;\n" +
        "  gl_Position = uMVP * vec4(aPos, 1.0);\n" +
        "  gl_PointSize = aSizeShape.x;\n" +
        "}\n",
        "#version 300 es\n" +
        "precision highp float;\n" +
        "uniform float uCutZ;\n" +
        "uniform float uCutMargin;\n" +
        "in vec4 vCol;\n" +
        "in float vShape;\n" +
        "in float vWorldZ;\n" +
        "out vec4 oCol;\n" +
        "void main() {\n" +
        "  if (vWorldZ > uCutZ + uCutMargin) discard;\n" +
        "  vec2 uv = gl_PointCoord - vec2(0.5);\n" +
        "  if (vShape < 0.5) {\n" +
        "    float r = length(uv); if (r > 0.50) discard;\n" +
        "    if (r > 0.40) oCol = vec4(0.04, 0.06, 0.08, vCol.a);\n" +
        "    else if (r > 0.30) oCol = vec4(0.95, 0.98, 1.0, vCol.a);\n" +
        "    else oCol = vCol;\n" +
        "  } else if (vShape < 1.5) {\n" +
        "    float d = abs(uv.x) + abs(uv.y); if (d > 0.50) discard;\n" +
        "    if (d > 0.40) oCol = vec4(0.04, 0.06, 0.08, vCol.a);\n" +
        "    else if (d > 0.30) oCol = vec4(0.96, 0.98, 1.0, vCol.a);\n" +
        "    else oCol = vCol;\n" +
        "  } else {\n" +
        "    float r = length(uv); if (r > 0.50 || r < 0.22) discard;\n" +
        "    oCol = vCol;\n" +
        "  }\n" +
        "}\n"
      );

      glState.gl = gl;
      glState.progs = {
        mesh: {
          p: meshProg,
          uMVP: gl.getUniformLocation(meshProg, "uMVP"),
          uCutZ: gl.getUniformLocation(meshProg, "uCutZ"),
          uColor: gl.getUniformLocation(meshProg, "uColor"),
        },
        color: {
          p: colorProg,
          uMVP: gl.getUniformLocation(colorProg, "uMVP"),
          uLift: gl.getUniformLocation(colorProg, "uLift"),
          uCutZ: gl.getUniformLocation(colorProg, "uCutZ"),
          uCutMargin: gl.getUniformLocation(colorProg, "uCutMargin"),
        },
        point: {
          p: pointProg,
          uMVP: gl.getUniformLocation(pointProg, "uMVP"),
          uCutZ: gl.getUniformLocation(pointProg, "uCutZ"),
          uCutMargin: gl.getUniformLocation(pointProg, "uCutMargin"),
        },
      };
      state.webglOk = true;
      return true;
    } catch (err) {
      state.webglOk = false;
      state.viewMode = "2d";
      return false;
    }
  }

  function uploadPosColBuffer(slot, floats) {
    const gl = glState.gl;
    if (!gl) { return; }
    if (!slot.vao) {
      slot.vao = gl.createVertexArray();
      slot.vbo = gl.createBuffer();
      gl.bindVertexArray(slot.vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
      gl.bindVertexArray(null);
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(floats), gl.STATIC_DRAW);
    slot.count = Math.floor(floats.length / 7);
  }

  function uploadPointBuffer(slot, floats) {
    const gl = glState.gl;
    if (!gl) { return; }
    if (!slot.vao) {
      slot.vao = gl.createVertexArray();
      slot.vbo = gl.createBuffer();
      gl.bindVertexArray(slot.vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 36, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 36, 12);
      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 36, 28);
      gl.bindVertexArray(null);
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(floats), gl.STATIC_DRAW);
    slot.count = Math.floor(floats.length / 9);
  }

  function uploadIndexedMeshSlot(slot, meshObj) {
    const gl = glState.gl;
    if (!gl) { return; }
    if (!meshObj || !meshObj.positions_b64 || !meshObj.indices_b64) {
      slot.count = 0;
      slot.pos = null;
      slot.idx = null;
      return;
    }
    const pos = decodeBase64Typed(meshObj.positions_b64, Float32Array);
    const idx = decodeBase64Typed(meshObj.indices_b64, Uint32Array);
    if (!slot.vao) {
      slot.vao = gl.createVertexArray();
      slot.vbo = gl.createBuffer();
      slot.ibo = gl.createBuffer();
      gl.bindVertexArray(slot.vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, slot.ibo);
      gl.bindVertexArray(null);
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, slot.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, slot.ibo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idx, gl.STATIC_DRAW);
    slot.count = idx.length;
    slot.pos = pos;
    slot.idx = idx;
  }

  function uploadGrayboxMesh(meshObj) {
    uploadIndexedMeshSlot(glState.mesh, meshObj);
  }

  function uploadPropsMesh(meshObj) {
    uploadIndexedMeshSlot(glState.propsMesh, meshObj);
  }

  function extractPropsMesh(res, mesh3d) {
    if (res) {
      if (res.viewblockers_mesh) { return res.viewblockers_mesh; }
      if (res.props_mesh) { return res.props_mesh; }
      if (res.smodels_mesh) { return res.smodels_mesh; }
    }
    if (mesh3d) {
      if (mesh3d.viewblockers_mesh) { return mesh3d.viewblockers_mesh; }
      if (mesh3d.props_mesh) { return mesh3d.props_mesh; }
      if (mesh3d.props) { return mesh3d.props; }
      if (mesh3d.viewblockers) { return mesh3d.viewblockers; }
    }
    return null;
  }

  // Geometry push helpers
  function pushVert(arr, p, r, g, b, a) {
    arr.push(p[0], p[1], p[2], r, g, b, a);
  }

  function pushSeg(arr, a, b, c, alpha) {
    const al = alpha == null ? 1.0 : alpha;
    arr.push(a[0], a[1], a[2], c[0], c[1], c[2], al, b[0], b[1], b[2], c[0], c[1], c[2], al);
  }

  function pushArrow3D(arr, a, b, c, headLen) {
    pushSeg(arr, a, b, c, 1.0);
    const dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    const dl = Math.hypot(dx, dy, dz) || 1;
    const hl = Math.min(headLen || 14, dl * 0.35);
    const ux = dx / dl, uy = dy / dl, uz = dz / dl;
    let rx = -uy, ry = ux, rl = Math.hypot(rx, ry);
    if (rl < 0.05) { rx = 1; ry = 0; rl = 1; }
    rx /= rl; ry /= rl;
    const w = hl * 0.48;
    pushSeg(arr, b, [b[0] - ux * hl + rx * w, b[1] - uy * hl + ry * w, b[2] - uz * hl], c, 1.0);
    pushSeg(arr, b, [b[0] - ux * hl - rx * w, b[1] - uy * hl - ry * w, b[2] - uz * hl], c, 1.0);
  }

  function pushCircle3D(arr, p, radius, segs, c, alpha) {
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      pushSeg(
        arr,
        [p[0] + Math.cos(a0) * radius, p[1] + Math.sin(a0) * radius, p[2]],
        [p[0] + Math.cos(a1) * radius, p[1] + Math.sin(a1) * radius, p[2]],
        c,
        alpha
      );
    }
  }

  function pushDiamond3D(arr, p, r, c) {
    const pts = [
      [p[0] + r, p[1], p[2]],
      [p[0], p[1] + r, p[2]],
      [p[0] - r, p[1], p[2]],
      [p[0], p[1] - r, p[2]],
    ];
    for (let i = 0; i < 4; i++) {
      pushSeg(arr, pts[i], pts[(i + 1) % 4], c, 1.0);
    }
    pushSeg(arr, [p[0], p[1], p[2] - r], [p[0], p[1], p[2] + r], c, 1.0);
  }

  function buildPortalPairSet(portals) {
    const s = new Set();
    for (let i = 0; i < portals.length; i++) {
      s.add(portals[i].a + ":" + portals[i].b);
    }
    return s;
  }

  function computeObbCorners(obb) {
    const c = obb.center || [0, 0, 0];
    const h = obb.half || [16, 16, 16];
    let a0, a1, a2;
    if (obb.axis && obb.axis.length === 3) {
      a0 = obb.axis[0];
      a1 = obb.axis[1];
      a2 = obb.axis[2];
    } else {
      const yaw = Number(obb.yaw || 0);
      a0 = [Math.cos(yaw), Math.sin(yaw), 0];
      a1 = [-Math.sin(yaw), Math.cos(yaw), 0];
      a2 = [0, 0, 1];
    }
    const corners = [];
    for (let m = 0; m < 8; m++) {
      const sx = (m & 1) ? h[0] : -h[0];
      const sy = (m & 2) ? h[1] : -h[1];
      const sz = (m & 4) ? h[2] : -h[2];
      corners.push([
        c[0] + a0[0] * sx + a1[0] * sy + a2[0] * sz,
        c[1] + a0[1] * sx + a1[1] * sy + a2[1] * sz,
        c[2] + a0[2] * sx + a1[2] * sy + a2[2] * sz,
      ]);
    }
    return corners;
  }

  // -----------------------------------------------------------------------
  // Rebuild WebGL2 Scene Buffers from Preview + Overrides
  // -----------------------------------------------------------------------
  function rebuild3DScene() {
    if (!state.webglOk) {
      return;
    }
    const p = state.preview;
    glState.linkPicks = [];
    glState.vantagePicks = [];
    glState.areaTris = [];

    if (!p) {
      uploadPosColBuffer(glState.grid, []);
      uploadPosColBuffer(glState.areaFill, []);
      uploadPosColBuffer(glState.areaEdge, []);
      uploadPosColBuffer(glState.crouchFill, []);
      uploadPosColBuffer(glState.crouchEdge, []);
      uploadPosColBuffer(glState.waterFill, []);
      uploadPosColBuffer(glState.tankLines, []);
      uploadPointBuffer(glState.tankPts, []);
      uploadPosColBuffer(glState.portals, []);
      uploadPosColBuffer(glState.links, []);
      uploadPosColBuffer(glState.vantageLines, []);
      uploadPointBuffer(glState.vantagePts, []);
      uploadPosColBuffer(glState.blockerFill, []);
      uploadPosColBuffer(glState.blockerEdge, []);
      uploadPosColBuffer(glState.foliageFill, []);
      uploadPosColBuffer(glState.foliageEdge, []);
      uploadPosColBuffer(glState.spawnLines, []);
      uploadPointBuffer(glState.spawnPts, []);
      return;
    }

    const b = p.bounds || { xmin: -1000, xmax: 1000, ymin: -1000, ymax: 1000, zmin: 0, zmax: 200 };
    const zmin = Number(b.zmin || 0);
    const zmax = Number(b.zmax || 1);

    // 0. Subtle tactical ground grid at zmin - 4
    const gridArr = [];
    const gx0 = Math.floor((b.xmin - 256) / 256) * 256;
    const gx1 = Math.ceil((b.xmax + 256) / 256) * 256;
    const gy0 = Math.floor((b.ymin - 256) / 256) * 256;
    const gy1 = Math.ceil((b.ymax + 256) / 256) * 256;
    const gz = zmin - 4;
    const gCol = [0.22, 0.30, 0.26];
    for (let x = gx0; x <= gx1; x += 256) {
      pushSeg(gridArr, [x, gy0, gz], [x, gy1, gz], gCol, 0.35);
    }
    for (let y = gy0; y <= gy1; y += 256) {
      pushSeg(gridArr, [gx0, y, gz], [gx1, y, gz], gCol, 0.35);
    }
    uploadPosColBuffer(glState.grid, gridArr);

    // 1. Navmesh Areas (poly_3d on fitted BNA planes + area edges + crouch/water highlight + raycast tris)
    const fillArr = [];
    const edgeArr = [];
    const crouchFillArr = [];
    const crouchEdgeArr = [];
    const waterFillArr = [];
    const areas = p.areas || [];
    for (let i = 0; i < areas.length; i++) {
      const a = areas[i];
      const ring = (a.poly_3d && a.poly_3d.length >= 3)
        ? a.poly_3d
        : (a.poly || []).map(function (xy) { return [xy[0], xy[1], Number(a.z || 0)]; });
      if (ring.length < 3) { continue; }
      const rgb = areaRgb(a, zmin, zmax);
      const isCrouch = Number(a.stance || 0) >= 2;
      const wTier = Number(a.water_tier || 0);
      const wRgb = wTier > 0 ? waterTierRgb(wTier) : null;
      const fillAlpha = state.layers.sky ? 0.62 : 0.48;
      const v0 = ring[0];
      for (let j = 1; j < ring.length - 1; j++) {
        const v1 = ring[j];
        const v2 = ring[j + 1];
        pushVert(fillArr, v0, rgb[0], rgb[1], rgb[2], fillAlpha);
        pushVert(fillArr, v1, rgb[0], rgb[1], rgb[2], fillAlpha);
        pushVert(fillArr, v2, rgb[0], rgb[1], rgb[2], fillAlpha);
        const triZ = Math.max(v0[2], v1[2], v2[2]);
        glState.areaTris.push([v0, v1, v2, triZ, i]);
        if (isCrouch) {
          pushVert(crouchFillArr, v0, 0.98, 0.64, 0.06, 0.68);
          pushVert(crouchFillArr, v1, 0.98, 0.64, 0.06, 0.68);
          pushVert(crouchFillArr, v2, 0.98, 0.64, 0.06, 0.68);
        }
        if (wRgb) {
          pushVert(waterFillArr, v0, wRgb[0], wRgb[1], wRgb[2], 0.64);
          pushVert(waterFillArr, v1, wRgb[0], wRgb[1], wRgb[2], 0.64);
          pushVert(waterFillArr, v2, wRgb[0], wRgb[1], wRgb[2], 0.64);
        }
      }
      const edgeCol = [rgb[0] * 0.68, rgb[1] * 0.68, rgb[2] * 0.68];
      for (let j = 0; j < ring.length; j++) {
        const pa = ring[j];
        const pb = ring[(j + 1) % ring.length];
        pushSeg(edgeArr, pa, pb, edgeCol, 0.85);
        if (isCrouch) {
          pushSeg(crouchEdgeArr, pa, pb, [1.0, 0.84, 0.22], 0.98);
        }
      }
    }
    uploadPosColBuffer(glState.areaFill, fillArr);
    uploadPosColBuffer(glState.areaEdge, edgeArr);
    uploadPosColBuffer(glState.crouchFill, crouchFillArr);
    uploadPosColBuffer(glState.crouchEdge, crouchEdgeArr);
    uploadPosColBuffer(glState.waterFill, waterFillArr);

    // 1b. Tank Corridors (.bvt1, T4 only)
    const tankLineArr = [];
    const tankPtArr = [];
    if (p.tanks && p.tanks.nodes && p.tanks.edges) {
      const tNodes = p.tanks.nodes;
      const tEdges = p.tanks.edges;
      const tCol = [0.96, 0.62, 0.05];
      for (let i = 0; i < tEdges.length; i++) {
        const u = tNodes[tEdges[i][0]];
        const v = tNodes[tEdges[i][1]];
        if (!u || !v) { continue; }
        pushSeg(
          tankLineArr,
          [u.pos[0], u.pos[1], u.pos[2] + 6.0],
          [v.pos[0], v.pos[1], v.pos[2] + 6.0],
          tCol,
          0.95
        );
      }
      for (let i = 0; i < tNodes.length; i++) {
        const nd = tNodes[i];
        tankPtArr.push(nd.pos[0], nd.pos[1], nd.pos[2] + 7.0, 0.98, 0.75, 0.14, 0.95, 7.0, 0.0);
      }
    }
    uploadPosColBuffer(glState.tankLines, tankLineArr);
    uploadPointBuffer(glState.tankPts, tankPtArr);

    // 2. One-Way Drop Portals
    const portalArr = [];
    const portals = p.portals || [];
    if (portals.length) {
      let pairSet = null;
      const owCol = [1.0, 0.549, 0.149];
      for (let i = 0; i < portals.length; i++) {
        const pr = portals[i];
        let isOneWay;
        if (typeof pr.one_way === "boolean") {
          isOneWay = pr.one_way;
        } else {
          if (pairSet === null) { pairSet = buildPortalPairSet(portals); }
          isOneWay = !pairSet.has(pr.b + ":" + pr.a);
        }
        if (!isOneWay) { continue; }
        pushSeg(portalArr, [pr.p0[0], pr.p0[1], pr.p0[2] + 3.5], [pr.p1[0], pr.p1[1], pr.p1[2] + 3.5], owCol, 1.0);
        pushSeg(portalArr, [pr.p0[0], pr.p0[1], pr.p0[2] + 7.0], [pr.p1[0], pr.p1[1], pr.p1[2] + 7.0], [1.0, 0.78, 0.32], 1.0);
      }
    }
    uploadPosColBuffer(glState.portals, portalArr);

    // 3. Off-Mesh Links by kind + 3D pick segments
    rebuild3DLinks();

    // 4. Vantages (.btc1 v2 markers + aim arrows)
    const vnLineArr = [];
    const vnPtArr = [];
    const vantages = p.vantages || [];
    for (let i = 0; i < vantages.length; i++) {
      const v = vantages[i];
      const sp = v.pos || [0, 0, 0];
      const aim = v.aim || [sp[0] + (v.dir ? v.dir[0] * 60 : 0), sp[1] + (v.dir ? v.dir[1] * 60 : 0), sp[2] + 52];
      const isHov = state.hoverVantage && state.hoverVantage.id === v.id;
      const c = isHov ? [1.0, 1.0, 0.45] : vantageRgb(v);
      const foot = [sp[0], sp[1], sp[2] + 4];
      const muzzle = [sp[0], sp[1], sp[2] + 52];
      const head = [sp[0], sp[1], sp[2] + 62];
      pushCircle3D(vnLineArr, foot, isHov ? 20 : 12, 10, c, 0.9);
      pushSeg(vnLineArr, foot, head, c, 1.0);
      pushArrow3D(vnLineArr, muzzle, aim, isHov ? [1.0, 1.0, 0.7] : [1.0, 0.78, 0.24], 12);
      vnPtArr.push(head[0], head[1], head[2], c[0], c[1], c[2], 0.96, isHov ? 18.0 : 12.0, 0.0);
      vnPtArr.push(aim[0], aim[1], aim[2], 1.0, 0.80, 0.24, 0.90, isHov ? 12.0 : 8.0, 1.0);
      glState.vantagePicks.push({ vantage: v, head: head, aim: aim });
    }
    uploadPosColBuffer(glState.vantageLines, vnLineArr);
    uploadPointBuffer(glState.vantagePts, vnPtArr);

    // 5. Viewblocker OBBs (.bvo1 kind 0/1 opaque) vs Semi-Opaque Foliage (.bvo1 kind 2)
    const blkFillArr = [];
    const blkEdgeArr = [];
    const folFillArr = [];
    const folEdgeArr = [];
    const obbEdges = [[0, 1], [1, 3], [3, 2], [2, 0], [4, 5], [5, 7], [7, 6], [6, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
    const obbFaces = [
      [0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4],
      [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5],
    ];
    const foliage = p.foliage || [];
    for (let i = 0; i < foliage.length; i++) {
      const obb = foliage[i];
      const corners = computeObbCorners(obb);
      const isOpaqueBlocker = obb.kind === 0 || obb.kind === 1;
      const col = obb.kind === 0
        ? [0.92, 0.44, 0.24]
        : obb.kind === 1
          ? [0.78, 0.60, 0.36]
          : [0.24, 0.88, 0.40];
      const targetEdge = isOpaqueBlocker ? blkEdgeArr : folEdgeArr;
      const targetFill = isOpaqueBlocker ? blkFillArr : folFillArr;
      const fillAlpha = isOpaqueBlocker ? 0.28 : 0.18;
      for (let e = 0; e < obbEdges.length; e++) {
        pushSeg(targetEdge, corners[obbEdges[e][0]], corners[obbEdges[e][1]], col, 0.90);
      }
      for (let f = 0; f < obbFaces.length; f++) {
        const fc = obbFaces[f];
        pushVert(targetFill, corners[fc[0]], col[0], col[1], col[2], fillAlpha);
        pushVert(targetFill, corners[fc[1]], col[0], col[1], col[2], fillAlpha);
        pushVert(targetFill, corners[fc[2]], col[0], col[1], col[2], fillAlpha);
        pushVert(targetFill, corners[fc[0]], col[0], col[1], col[2], fillAlpha);
        pushVert(targetFill, corners[fc[2]], col[0], col[1], col[2], fillAlpha);
        pushVert(targetFill, corners[fc[3]], col[0], col[1], col[2], fillAlpha);
      }
    }
    uploadPosColBuffer(glState.blockerFill, blkFillArr);
    uploadPosColBuffer(glState.blockerEdge, blkEdgeArr);
    uploadPosColBuffer(glState.foliageFill, folFillArr);
    uploadPosColBuffer(glState.foliageEdge, folEdgeArr);

    // 6. Spawns, Warnings & Extra Flood Seeds
    rebuild3DSpawnsAndSeeds();
  }

  function rebuild3DLinks() {
    if (!state.webglOk) { return; }
    const p = state.preview;
    const arr = [];
    glState.linkPicks = [];
    if (!p || !p.links) {
      uploadPosColBuffer(glState.links, []);
      return;
    }
    const disabledSet = new Set(state.overrides.disabled_links || []);
    const links = p.links;
    for (let i = 0; i < links.length; i++) {
      const lk = links[i];
      const isDis = isLinkDisabled(lk, disabledSet);
      if (!isLinkVisibleByFilter(lk, isDis)) { continue; }
      const isHov = state.hoverLink && state.hoverLink.id === lk.id;
      const cat = classifyLink(lk);
      const col = isHov ? [1.0, 1.0, 1.0] : (isDis ? LINK_COLORS.disabled : LINK_COLORS[cat]);
      const s = linkStart(lk);
      const e = linkEnd(lk);
      const ppts = [];

      if (cat === "drop") {
        let prev = [s[0], s[1], s[2] + 4];
        ppts.push(prev);
        for (let j = 1; j <= 5; j++) {
          const u = j / 5;
          const pt = [s[0] + (e[0] - s[0]) * u, s[1] + (e[1] - s[1]) * u, s[2] + (e[2] - s[2]) * u * u + 4];
          if (!isDis || j % 2 === 1) {
            pushSeg(arr, prev, pt, col, isDis ? 0.72 : 1.0);
          }
          prev = pt;
          ppts.push(pt);
        }
        pushSeg(arr, [e[0], e[1], e[2] + 2], [e[0], e[1], e[2] + 10], col, 1.0);
      } else if (cat === "pane") {
        const p0 = [s[0], s[1], s[2] + 4];
        const p1 = [s[0], s[1], s[2] + 30];
        const p2 = [e[0], e[1], e[2] + 30];
        const p3 = [e[0], e[1], e[2] + 4];
        pushSeg(arr, p0, p1, col, isDis ? 0.7 : 1.0);
        pushSeg(arr, p1, p2, col, isDis ? 0.7 : 1.0);
        pushSeg(arr, p2, p3, col, isDis ? 0.7 : 1.0);
        ppts.push(p0, p1, p2, p3);
      } else if (cat === "mantle") {
        const p0 = [s[0], s[1], s[2] + 4];
        const mid = [(s[0] + e[0]) * 0.5, (s[1] + e[1]) * 0.5, Math.max(s[2], e[2]) + 12];
        const p2 = [e[0], e[1], e[2] + 4];
        pushSeg(arr, p0, mid, col, isDis ? 0.7 : 1.0);
        pushArrow3D(arr, mid, p2, col, 9);
        ppts.push(p0, mid, p2);
      } else if (cat === "ladder") {
        const isUp = e[2] >= s[2];
        const colX = isUp ? s[0] : e[0];
        const colY = isUp ? s[1] : e[1];
        const p0 = [s[0], s[1], s[2] + 4];
        const p1 = [colX, colY, s[2] + 4];
        const p2 = [colX, colY, e[2] + 4];
        const p3 = [e[0], e[1], e[2] + 4];
        pushSeg(arr, p0, p1, col, isDis ? 0.7 : 1.0);
        pushSeg(arr, p1, p2, col, isDis ? 0.7 : 1.0);
        pushSeg(arr, p2, p3, col, isDis ? 0.7 : 1.0);
        const mz = (s[2] + e[2]) * 0.5 + 4;
        const dir = isUp ? 1 : -1;
        pushSeg(arr, [colX - 5, colY, mz - 6 * dir], [colX, colY, mz + 6 * dir], col, 1.0);
        pushSeg(arr, [colX + 5, colY, mz - 6 * dir], [colX, colY, mz + 6 * dir], col, 1.0);
        ppts.push(p0, p1, [colX, colY, mz], p2, p3);
      } else {
        // Wide / Narrow Jump parabolic arc
        let prev = [s[0], s[1], s[2] + 4];
        ppts.push(prev);
        for (let j = 1; j <= 6; j++) {
          const u = j / 6;
          const pt = [
            s[0] + (e[0] - s[0]) * u,
            s[1] + (e[1] - s[1]) * u,
            s[2] + (e[2] - s[2]) * u + 4 * 42 * u * (1 - u) + 4,
          ];
          if (!isDis || j % 2 === 1) {
            pushSeg(arr, prev, pt, col, isDis ? 0.72 : 1.0);
          }
          prev = pt;
          ppts.push(pt);
        }
        if (String(lk.kind_name || "").toLowerCase().indexOf("narrow") !== -1) {
          pushDiamond3D(arr, [e[0], e[1], e[2] + 6], 7, isHov ? [1, 1, 1] : [1.0, 0.85, 0.25]);
        } else {
          pushArrow3D(arr, ppts[ppts.length - 2], ppts[ppts.length - 1], col, 10);
        }
      }
      if (isHov) {
        pushDiamond3D(arr, [s[0], s[1], s[2] + 6], 6, [1, 1, 1]);
        pushDiamond3D(arr, [e[0], e[1], e[2] + 6], 6, [1, 1, 1]);
      }
      glState.linkPicks.push({ link: lk, pts: ppts });
    }
    uploadPosColBuffer(glState.links, arr);
  }

  function rebuild3DSpawnsAndSeeds() {
    if (!state.webglOk) { return; }
    const p = state.preview;
    const lineArr = [];
    const ptArr = [];
    if (p && state.layers.spawns && p.spawns) {
      for (let i = 0; i < p.spawns.length; i++) {
        const sp = p.spawns[i];
        const pos = sp.pos;
        const c = sp.snapped ? [0.494, 0.906, 0.529] : [1.0, 0.482, 0.447];
        const topZ = sp.snapped ? pos[2] + 24 : pos[2] + 44;
        pushSeg(lineArr, [pos[0], pos[1], pos[2] + 2], [pos[0], pos[1], topZ], c, 0.9);
        ptArr.push(pos[0], pos[1], topZ, c[0], c[1], c[2], 0.96, sp.snapped ? 8.0 : 13.0, 0.0);
      }
    }
    if (state.layers.spawns && state.readiness && state.readiness.warnings) {
      for (let i = 0; i < state.readiness.warnings.length; i++) {
        const w = state.readiness.warnings[i];
        if (!w.pos || w.pos.length < 3) { continue; }
        pushCircle3D(lineArr, [w.pos[0], w.pos[1], w.pos[2] + 8], 24, 14, [0.902, 0.706, 0.298], 0.95);
        pushSeg(lineArr, [w.pos[0], w.pos[1], w.pos[2] + 4], [w.pos[0], w.pos[1], w.pos[2] + 64], [0.902, 0.706, 0.298], 0.95);
      }
    }
    if (state.layers.seeds && state.overrides.extra_seed_points) {
      for (let i = 0; i < state.overrides.extra_seed_points.length; i++) {
        const s = state.overrides.extra_seed_points[i];
        const c = [0.282, 0.788, 0.847];
        pushDiamond3D(lineArr, [s[0], s[1], s[2] + 18], 14, c);
        pushSeg(lineArr, [s[0], s[1], s[2] + 2], [s[0], s[1], s[2] + 38], c, 1.0);
        ptArr.push(s[0], s[1], s[2] + 18, c[0], c[1], c[2], 1.0, 14.0, 1.0);
      }
    }
    uploadPosColBuffer(glState.spawnLines, lineArr);
    uploadPointBuffer(glState.spawnPts, ptArr);
  }

  // -----------------------------------------------------------------------
  // WebGL2 3D Frame Render + 2D HUD Labels Overlay
  // -----------------------------------------------------------------------
  function render3DFrame() {
    if (!state.webglOk || state.viewMode !== "3d") {
      return;
    }
    const gl = glState.gl;
    const dim = syncCanvasBackingStore(els.canvas3D);
    const hudDim = syncCanvasBackingStore(els.canvasHud);

    gl.viewport(0, 0, dim.bw, dim.bh);
    gl.clearColor(0.067, 0.082, 0.110, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);

    const c = state.cam3;
    const eye = cam3Eye();
    const aspect = dim.bw / Math.max(1, dim.bh);
    const near = Math.max(2.0, c.dist / 500.0);
    const far = Math.max(25000.0, c.dist * 24.0 + 30000.0);
    const mvp = mat4Mul(mat4Perspective(0.88, aspect, near, far), mat4LookAt(eye, [c.tx, c.ty, c.tz], [0, 0, 1]));
    c.mvp = mvp;
    c.invMvp = mat4Invert(mvp);

    const cutZ = effectiveCutZ();
    const progs = glState.progs;

    // 1. 3D Graybox BSP Mesh (opaque)
    if (state.layers.mesh && glState.mesh.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.mesh.p);
      gl.uniformMatrix4fv(progs.mesh.uMVP, false, mvp);
      gl.uniform1f(progs.mesh.uCutZ, cutZ);
      gl.uniform4f(progs.mesh.uColor, 0.48, 0.50, 0.54, 1.0);
      gl.bindVertexArray(glState.mesh.vao);
      gl.drawElements(gl.TRIANGLES, glState.mesh.count, gl.UNSIGNED_INT, 0);
    }

    // 1b. 3D Props & Static Models Mesh (cars, trees, crates, fences in warm tan-brown)
    if (state.layers.viewblockers && glState.propsMesh.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.mesh.p);
      gl.uniformMatrix4fv(progs.mesh.uMVP, false, mvp);
      gl.uniform1f(progs.mesh.uCutZ, cutZ);
      gl.uniform4f(progs.mesh.uColor, 0.78, 0.60, 0.39, 1.0);
      gl.bindVertexArray(glState.propsMesh.vao);
      gl.drawElements(gl.TRIANGLES, glState.propsMesh.count, gl.UNSIGNED_INT, 0);
    }

    // 2. Tactical ground grid (fallback / spatial reference)
    if (glState.grid.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 10000.0);
      gl.bindVertexArray(glState.grid.vao);
      gl.drawArrays(gl.LINES, 0, glState.grid.count);
    }

    // 3. Navmesh Areas Fill (translucent lifted +1.8u above floor)
    if (state.layers.areas && state.layers.areaFill && glState.areaFill.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 1.8);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 4.0);
      gl.bindVertexArray(glState.areaFill.vao);
      gl.drawArrays(gl.TRIANGLES, 0, glState.areaFill.count);
    }

    // 4. Navmesh Area Edges
    if (state.layers.areas && state.layers.edges && glState.areaEdge.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 2.4);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 6.0);
      gl.bindVertexArray(glState.areaEdge.vao);
      gl.drawArrays(gl.LINES, 0, glState.areaEdge.count);
    }

    // 4b. Crouch-Only Area Highlight (stance >= 2, high-contrast amber overlay)
    if (state.layers.areas && state.layers.crouch && glState.crouchFill.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 2.7);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 6.0);
      gl.bindVertexArray(glState.crouchFill.vao);
      gl.drawArrays(gl.TRIANGLES, 0, glState.crouchFill.count);
      gl.uniform1f(progs.color.uLift, 3.1);
      gl.bindVertexArray(glState.crouchEdge.vao);
      gl.drawArrays(gl.LINES, 0, glState.crouchEdge.count);
    }

    // 4c. Water Depth Tier Overlay (.bna v4 bits 3-4, T4 only)
    if (state.layers.areas && state.layers.water && supportsWaterTiers() && glState.waterFill.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 2.2);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 5.0);
      gl.bindVertexArray(glState.waterFill.vao);
      gl.drawArrays(gl.TRIANGLES, 0, glState.waterFill.count);
    }

    // 4d. Tank Corridors (.bvt1, T4 only)
    if (state.layers.tanks && supportsTankCorridors() && (glState.tankLines.count > 0 || glState.tankPts.count > 0)) {
      if (glState.tankLines.count > 0) {
        gl.disable(gl.BLEND);
        gl.depthMask(true);
        gl.useProgram(progs.color.p);
        gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
        gl.uniform1f(progs.color.uLift, 0.0);
        gl.uniform1f(progs.color.uCutZ, cutZ);
        gl.uniform1f(progs.color.uCutMargin, 32.0);
        gl.bindVertexArray(glState.tankLines.vao);
        gl.drawArrays(gl.LINES, 0, glState.tankLines.count);
      }
      if (glState.tankPts.count > 0) {
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        gl.useProgram(progs.point.p);
        gl.uniformMatrix4fv(progs.point.uMVP, false, mvp);
        gl.uniform1f(progs.point.uCutZ, cutZ);
        gl.uniform1f(progs.point.uCutMargin, 32.0);
        gl.bindVertexArray(glState.tankPts.vao);
        gl.drawArrays(gl.POINTS, 0, glState.tankPts.count);
      }
    }

    // 5. One-Way Drop Portals
    if (state.layers.areas && state.layers.portals && glState.portals.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 12.0);
      gl.bindVertexArray(glState.portals.vao);
      gl.drawArrays(gl.LINES, 0, glState.portals.count);
    }

    // 6. Opaque Viewblocker OBBs (.bvo1 kind 0/1) & Semi-Opaque Foliage OBBs (.bvo1 kind 2)
    if (state.layers.viewblockers && glState.blockerFill.count > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 96.0);
      gl.bindVertexArray(glState.blockerFill.vao);
      gl.drawArrays(gl.TRIANGLES, 0, glState.blockerFill.count);
      gl.bindVertexArray(glState.blockerEdge.vao);
      gl.drawArrays(gl.LINES, 0, glState.blockerEdge.count);
    }

    if (state.layers.foliage && (glState.foliageFill.count > 0 || (!state.layers.viewblockers && glState.blockerFill.count > 0))) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 80.0);
      if (glState.foliageFill.count > 0) {
        gl.bindVertexArray(glState.foliageFill.vao);
        gl.drawArrays(gl.TRIANGLES, 0, glState.foliageFill.count);
        gl.bindVertexArray(glState.foliageEdge.vao);
        gl.drawArrays(gl.LINES, 0, glState.foliageEdge.count);
      }
      if (!state.layers.viewblockers && glState.blockerFill.count > 0) {
        gl.bindVertexArray(glState.blockerFill.vao);
        gl.drawArrays(gl.TRIANGLES, 0, glState.blockerFill.count);
        gl.bindVertexArray(glState.blockerEdge.vao);
        gl.drawArrays(gl.LINES, 0, glState.blockerEdge.count);
      }
    }

    // 7. Off-Mesh Links
    if (state.layers.links && glState.links.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 64.0);
      gl.bindVertexArray(glState.links.vao);
      gl.drawArrays(gl.LINES, 0, glState.links.count);
    }

    // 8. Vantages (.btc1 v2)
    if (state.layers.vantages && glState.vantageLines.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 96.0);
      gl.bindVertexArray(glState.vantageLines.vao);
      gl.drawArrays(gl.LINES, 0, glState.vantageLines.count);

      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.useProgram(progs.point.p);
      gl.uniformMatrix4fv(progs.point.uMVP, false, mvp);
      gl.uniform1f(progs.point.uCutZ, cutZ);
      gl.uniform1f(progs.point.uCutMargin, 96.0);
      gl.bindVertexArray(glState.vantagePts.vao);
      gl.drawArrays(gl.POINTS, 0, glState.vantagePts.count);
    }

    // 9. Spawns, Warnings & Seeds
    if ((state.layers.spawns || state.layers.seeds) && glState.spawnLines.count > 0) {
      gl.disable(gl.BLEND);
      gl.depthMask(true);
      gl.useProgram(progs.color.p);
      gl.uniformMatrix4fv(progs.color.uMVP, false, mvp);
      gl.uniform1f(progs.color.uLift, 0.0);
      gl.uniform1f(progs.color.uCutZ, cutZ);
      gl.uniform1f(progs.color.uCutMargin, 80.0);
      gl.bindVertexArray(glState.spawnLines.vao);
      gl.drawArrays(gl.LINES, 0, glState.spawnLines.count);

      if (glState.spawnPts.count > 0) {
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        gl.useProgram(progs.point.p);
        gl.uniformMatrix4fv(progs.point.uMVP, false, mvp);
        gl.uniform1f(progs.point.uCutZ, cutZ);
        gl.uniform1f(progs.point.uCutMargin, 80.0);
        gl.bindVertexArray(glState.spawnPts.vao);
        gl.drawArrays(gl.POINTS, 0, glState.spawnPts.count);
      }
    }

    gl.bindVertexArray(null);
    gl.depthMask(true);
    gl.disable(gl.BLEND);

    // 10. Crisp 2D HUD overlay (Zone labels + Ping ring)
    render3DHud(hudDim, cutZ);
  }

  function render3DHud(dim, cutZ) {
    const ctx = els.canvasHud.getContext("2d");
    if (!ctx) { return; }
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, dim.bw, dim.bh);
    ctx.setTransform(dim.bw / dim.cw, 0, 0, dim.bh / dim.ch, 0, 0);

    const p = state.preview;
    if (!p) { return; }

    // Zone labels projected cleanly onto HUD canvas
    if (state.layers.zones && p.zones && p.zones.length) {
      ctx.font = "bold 10px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      const placed = [];
      for (let i = 0; i < p.zones.length; i++) {
        const z = p.zones[i];
        if (z.center[2] > cutZ + 40) { continue; }
        const sc = project3D([z.center[0], z.center[1], z.center[2] + 18], dim.cw, dim.ch);
        if (!sc || sc[0] < 18 || sc[0] > dim.cw - 18 || sc[1] < 18 || sc[1] > dim.ch - 18) { continue; }
        let overlap = false;
        for (let k = 0; k < placed.length; k++) {
          if (Math.abs(placed[k][0] - sc[0]) < 28 && Math.abs(placed[k][1] - sc[1]) < 16) {
            overlap = true;
            break;
          }
        }
        if (overlap) { continue; }
        placed.push([sc[0], sc[1]]);
        const zc = ZONE_PAL16[z.id % ZONE_PAL16.length];
        const lbl = "Z" + z.id;
        const tw = ctx.measureText(lbl).width + 8;
        ctx.fillStyle = "rgba(17, 21, 28, 0.86)";
        ctx.strokeStyle = "rgba(" + zc[0] + "," + zc[1] + "," + zc[2] + ",0.90)";
        ctx.lineWidth = 1.2;
        ctx.fillRect(sc[0] - tw * 0.5, sc[1] - 8, tw, 16);
        ctx.strokeRect(sc[0] - tw * 0.5, sc[1] - 8, tw, 16);
        ctx.fillStyle = "#e6f9ff";
        ctx.fillText(lbl, sc[0], sc[1]);
      }
    }

    // Pulsing ping ring on 3D target point
    if (state.ping) {
      const elapsed = performance.now() - state.ping.t0;
      if (elapsed < 1800) {
        const sc = project3D([state.ping.x, state.ping.y, state.ping.z || 0], dim.cw, dim.ch);
        if (sc) {
          const k = (elapsed % 900) / 900;
          ctx.beginPath();
          ctx.arc(sc[0], sc[1], 10 + k * 36, 0, Math.PI * 2);
          ctx.strokeStyle = "rgba(230, 180, 76, " + (1 - k).toFixed(2) + ")";
          ctx.lineWidth = 2.6;
          ctx.stroke();
        }
      } else {
        state.ping = null;
      }
    }
  }

  // On-demand 3D scheduler: 0.0% GPU/CPU when idle or when document.hidden is true
  function cancelRender3D() {
    if (state.rafId != null) {
      cancelAnimationFrame(state.rafId);
      state.rafId = null;
    }
    state.lastFrameTs = 0;
  }

  function requestRender3D() {
    state.dirty3d = true;
    if (state.viewMode !== "3d" || !state.webglOk || document.hidden) {
      return;
    }
    if (state.rafId != null) {
      return;
    }
    state.rafId = requestAnimationFrame(tick3D);
  }

  function tick3D(ts) {
    state.rafId = null;
    if (document.hidden || state.viewMode !== "3d" || !state.webglOk) {
      state.lastFrameTs = 0;
      return;
    }
    const c = state.cam3;
    const moving = c.keys.size > 0;
    const dt = state.lastFrameTs ? Math.min((ts - state.lastFrameTs) / 1000, 0.08) : 0;
    if (moving && dt > 0) {
      const u = cam3Dir();
      const f = [-u[0], -u[1], -u[2]];
      const hl = Math.hypot(f[0], f[1]) || 1;
      const r = [f[1] / hl, -f[0] / hl, 0];
      const fw = (c.keys.has("KeyW") ? 1 : 0) - (c.keys.has("KeyS") ? 1 : 0);
      const st = (c.keys.has("KeyD") ? 1 : 0) - (c.keys.has("KeyA") ? 1 : 0);
      const up = (c.keys.has("Space") || c.keys.has("KeyE") ? 1 : 0) - (c.keys.has("KeyC") || c.keys.has("KeyQ") ? 1 : 0);
      const boost = (c.keys.has("ShiftLeft") || c.keys.has("ShiftRight")) ? 3.0 : 1.0;
      const v = c.speed * boost * (c.fly ? 1.0 : Math.max(1.0, c.dist / 600.0)) * dt;
      c.tx += (f[0] * fw + r[0] * st) * v;
      c.ty += (f[1] * fw + r[1] * st) * v;
      c.tz += (f[2] * fw + up) * v;
      state.dirty3d = true;
    }
    if (state.dirty3d || moving || state.ping) {
      state.dirty3d = false;
      render3DFrame();
      state.renderFrames3d++;
    }
    if (state.dirty3d || c.keys.size > 0 || state.ping) {
      state.lastFrameTs = ts;
      state.rafId = requestAnimationFrame(tick3D);
    } else {
      state.lastFrameTs = 0;
    }
  }

  function renderActiveViewport() {
    if (state.viewMode === "2d") {
      render2D();
    } else {
      requestRender3D();
    }
  }

  function fitView() {
    if (!state.preview || !state.preview.bounds) {
      return;
    }
    const b = state.preview.bounds;
    const rect = els.canvasStage.getBoundingClientRect();
    const w = Math.max(200, rect.width || 800);
    const h = Math.max(200, rect.height || 600);
    const spanX = Math.max(100, b.xmax - b.xmin);
    const spanY = Math.max(100, b.ymax - b.ymin);

    // 2D camera fit
    state.cam.cx = (b.xmin + b.xmax) * 0.5;
    state.cam.cy = (b.ymin + b.ymax) * 0.5;
    state.cam.scale = Math.min((w * 0.88) / spanX, (h * 0.86) / spanY);

    // 3D Orbit camera fit
    state.cam3.fly = false;
    state.cam3.tx = (b.xmin + b.xmax) * 0.5;
    state.cam3.ty = (b.ymin + b.ymax) * 0.5;
    state.cam3.tz = (Number(b.zmin || 0) + Number(b.zmax || 0)) * 0.5;
    state.cam3.dist = Math.max(spanX, spanY) * 0.85;
    state.cam3.yaw = -0.65;
    state.cam3.pitch = 0.78;
    updateModeUI();
    renderActiveViewport();
  }

  // -----------------------------------------------------------------------
  // Hit Testing (Links & Vantages in 2D and 3D)
  // -----------------------------------------------------------------------
  function distToSegment(px, py, x1, y1, x2, y2) {
    const vx = x2 - x1;
    const vy = y2 - y1;
    const len2 = vx * vx + vy * vy;
    if (len2 < 1e-6) {
      return Math.hypot(px - x1, py - y1);
    }
    const t = clamp(((px - x1) * vx + (py - y1) * vy) / len2, 0, 1);
    return Math.hypot(px - (x1 + t * vx), py - (y1 + t * vy));
  }

  function findLinkAt2D(sx, sy) {
    if (!state.preview || !state.layers.links || !state.preview.links) {
      return null;
    }
    const disabledSet = new Set(state.overrides.disabled_links || []);
    let best = null;
    let bestD = 9.0;
    const links = state.preview.links;
    for (let i = 0; i < links.length; i++) {
      const lk = links[i];
      const isDis = isLinkDisabled(lk, disabledSet);
      if (!isLinkVisibleByFilter(lk, isDis)) { continue; }
      const s = linkStart(lk);
      const e = linkEnd(lk);
      if (!state.allFloors && !isZOnFloor(s[2]) && !isZOnFloor(e[2])) { continue; }
      const a = worldToScreen(s[0], s[1]);
      const b = worldToScreen(e[0], e[1]);
      const d = distToSegment(sx, sy, a.x, a.y, b.x, b.y);
      if (d < bestD) {
        bestD = d;
        best = lk;
      }
    }
    return best;
  }

  function findLinkAt3D(sx, sy) {
    if (!state.preview || !state.layers.links || !glState.linkPicks.length) {
      return null;
    }
    const rect = els.canvasStage.getBoundingClientRect();
    const cut = effectiveCutZ() + 64.0;
    let best = null;
    let bestD = 11.0;
    for (let i = 0; i < glState.linkPicks.length; i++) {
      const pk = glState.linkPicks[i];
      const pts = pk.pts;
      let prev = null;
      for (let j = 0; j < pts.length; j++) {
        if (pts[j][2] > cut) {
          prev = null;
          continue;
        }
        const sc = project3D(pts[j], rect.width, rect.height);
        if (!sc) {
          prev = null;
          continue;
        }
        const dPt = Math.hypot(sc[0] - sx, sc[1] - sy);
        if (dPt < bestD) {
          bestD = dPt;
          best = pk.link;
        }
        if (prev) {
          const dSeg = distToSegment(sx, sy, prev[0], prev[1], sc[0], sc[1]);
          if (dSeg < bestD) {
            bestD = dSeg;
            best = pk.link;
          }
        }
        prev = sc;
      }
    }
    return best;
  }

  function findVantageAt3D(sx, sy) {
    if (!state.preview || !state.layers.vantages || !glState.vantagePicks.length) {
      return null;
    }
    const rect = els.canvasStage.getBoundingClientRect();
    const cut = effectiveCutZ() + 96.0;
    let best = null;
    let bestD = 14.0;
    for (let i = 0; i < glState.vantagePicks.length; i++) {
      const pk = glState.vantagePicks[i];
      if (pk.head[2] > cut) { continue; }
      const sc = project3D(pk.head, rect.width, rect.height);
      if (!sc) { continue; }
      const d = Math.hypot(sc[0] - sx, sc[1] - sy);
      if (d < bestD) {
        bestD = d;
        best = pk.vantage;
      }
    }
    return best;
  }

  function updateTooltip(sx, sy, lk, vn) {
    if (!lk && !vn) {
      els.canvasTooltip.classList.add("hidden");
      els.canvasStage.classList.remove("hover-link");
      return;
    }
    if (lk) {
      const disabledSet = new Set(state.overrides.disabled_links || []);
      const isDis = isLinkDisabled(lk, disabledSet);
      const s = linkStart(lk);
      const e = linkEnd(lk);
      const dz = Math.round(e[2] - s[2]);
      const dzText = (dz >= 0 ? "+" : "") + dz + " u";
      const roNote = isReadOnly() ? " (read-only)" : " (click to toggle)";
      els.canvasTooltip.innerHTML =
        "<strong>Link #" + lk.id + " (" + escapeHtml(linkLabel(lk)) + ")</strong><br>" +
        "Z: " + Math.round(s[2]) + " -&gt; " + Math.round(e[2]) + " (" + dzText + ")<br>" +
        "State: <strong style='color:" + (isDis ? "#ff8080" : "#5fd172") + "'>" +
        (isDis ? "DISABLED" : "ENABLED") + "</strong>" + roNote;
      els.canvasStage.classList.add("hover-link");
    } else if (vn) {
      els.canvasTooltip.innerHTML =
        "<strong>Vantage #" + vn.id + " (Zone Z" + (vn.zone_id != null ? vn.zone_id : "?") + ")</strong><br>" +
        "Score: " + (vn.score || 0) + "/255 | Targets: " + (vn.target_count || 0) + "<br>" +
        "Drop: " + Math.round(vn.drop_height || 0) + " u | Pos: [" +
        Math.round(vn.pos[0]) + ", " + Math.round(vn.pos[1]) + ", " + Math.round(vn.pos[2]) + "]";
      els.canvasStage.classList.remove("hover-link");
    }
    const cw = els.canvasStage.clientWidth || 800;
    const ch = els.canvasStage.clientHeight || 600;
    els.canvasTooltip.style.left = Math.min(cw - 240, sx + 14) + "px";
    els.canvasTooltip.style.top = Math.min(ch - 72, Math.max(8, sy - 10)) + "px";
    els.canvasTooltip.classList.remove("hidden");
  }

  // -----------------------------------------------------------------------
  // UI Rendering (Mode Switcher, Overlay Counts, Sidebar, Inspector)
  // -----------------------------------------------------------------------
  function updateModeUI() {
    const is3D = state.viewMode === "3d" && state.webglOk;
    els.btnView3D.classList.toggle("active", is3D);
    els.btnView2D.classList.toggle("active", !is3D);
    els.btnView3D.disabled = !state.webglOk;

    els.canvas3D.classList.toggle("hidden", !is3D);
    els.canvasHud.classList.toggle("hidden", !is3D);
    els.canvas.classList.toggle("hidden", is3D);

    els.btnFlyToggle.classList.toggle("hidden", !is3D);
    els.btnFlyToggle.textContent = state.cam3.fly ? "Fly (F)" : "Orbit (F)";
    els.btnFlyToggle.classList.toggle("active-toggle", state.cam3.fly);
    els.flySpeedPill.classList.toggle("hidden", !(is3D && state.cam3.fly));
    els.flySpeedPill.textContent = Math.round(state.cam3.speed) + " u/s";
    els.canvasStage.classList.toggle("fly-mode", is3D && state.cam3.fly);

    els.zBandGroup.classList.toggle("hidden", is3D);
    els.allFloorsLabel.textContent = is3D ? "No Cut" : "All Floors";
    els.zSliderLabel.textContent = is3D ? "Z-Cut" : "Z";

    if (is3D) {
      els.hintBar.textContent = state.cam3.fly
        ? "Fly: L-Drag Look | WASD Move | E/Q/C Up-Down | Wheel Speed | F: Orbit | Ctrl+C / Alt+Click: Copy"
        : "Orbit: L-Drag | Pan: R-Drag | Wheel: Zoom | Fly: F + WASD | Click Link: Toggle | Ctrl+C / Alt+Click: Copy";
    } else {
      els.hintBar.textContent = "Drag: Pan | Wheel: Zoom | Click Link: Toggle | Shift+Click: Add Seed | Ctrl+C / Alt+Click: Copy";
    }
    renderZControls();
  }

  function setViewMode(mode) {
    if (mode === "3d" && !state.webglOk) {
      showToast("WebGL2 unavailable on this GPU; staying in 2D mode.", "warn");
      return;
    }
    state.viewMode = mode;
    if (mode === "2d") {
      cancelRender3D();
    }
    state.hoverLink = null;
    state.hoverVantage = null;
    updateTooltip(0, 0, null, null);
    updateModeUI();
    resizeViewports();
  }

  function updateOverlayCounts() {
    const p = state.preview;
    const oc = (p && p.overlay_counts) || {};
    const areasList = (p && p.areas) ? p.areas : [];
    const areasN = areasList.length || (oc.areas || 0);
    let crouchN = 0;
    let waterN = 0;
    for (let i = 0; i < areasList.length; i++) {
      if (Number(areasList[i].stance || 0) >= 2) { crouchN++; }
      if (Number(areasList[i].water_tier || 0) > 0) { waterN++; }
    }
    const tankN = (p && p.tanks && p.tanks.nodes) ? p.tanks.nodes.length : (oc.tank_nodes || 0);
    const links = (p && p.links) ? p.links : [];
    const disabledSet = new Set(state.overrides.disabled_links || []);
    const counts = { drop: 0, pane: 0, mantle: 0, ladder: 0, jump: 0, disabled: 0 };
    for (let i = 0; i < links.length; i++) {
      const dis = isLinkDisabled(links[i], disabledSet);
      if (dis) { counts.disabled++; }
      counts[classifyLink(links[i])]++;
    }
    els.cntAreas.textContent = String(areasN);
    els.cntCrouch.textContent = String(crouchN);
    els.cntWater.textContent = String(waterN || oc.water_areas || 0);
    els.cntTanks.textContent = String(tankN);
    if (state.mesh3d && state.mesh3d.index_count) {
      const tris = Math.floor(state.mesh3d.index_count / 3);
      els.cntMesh.textContent = tris >= 1000 ? ((tris / 1000).toFixed(1) + "k tri") : (tris + " tri");
    } else {
      els.cntMesh.textContent = "off";
    }
    const folList = (p && p.foliage) ? p.foliage : [];
    let blockerCount = 0;
    let semiFolCount = 0;
    for (let i = 0; i < folList.length; i++) {
      if (folList[i].kind === 0 || folList[i].kind === 1) {
        blockerCount++;
      } else {
        semiFolCount++;
      }
    }
    if (state.propsMesh3d && (state.propsMesh3d.box_count || state.propsMesh3d.index_count)) {
      const nBoxes = state.propsMesh3d.box_count || Math.floor(state.propsMesh3d.index_count / 36);
      els.cntViewblockers.textContent = blockerCount > 0 ? (nBoxes + "+" + blockerCount) : (nBoxes + " props");
    } else {
      els.cntViewblockers.textContent = blockerCount > 0 ? (blockerCount + " obb") : "off";
    }
    els.cntLinks.textContent = String(links.length);
    els.cntLkDrop.textContent = String(counts.drop);
    els.cntLkPane.textContent = String(counts.pane);
    els.cntLkMantle.textContent = String(counts.mantle);
    els.cntLkLadder.textContent = String(counts.ladder);
    els.cntLkJump.textContent = String(counts.jump);
    els.cntLkDisabled.textContent = String(counts.disabled);
    els.cntVantages.textContent = String((p && p.vantages) ? p.vantages.length : (oc.vantages || 0));
    els.cntZones.textContent = String((p && p.zones) ? p.zones.length : (oc.zones || 0));
    els.cntSky.textContent = String(oc.sky_domes || (state.meta && state.meta.has_sky ? "ok" : 0));
    els.cntFoliage.textContent = String(semiFolCount || (oc.foliage || 0));
    els.cntSpawns.textContent = String((p && p.spawns) ? p.spawns.length : 0);
    els.cntSeeds.textContent = String((state.overrides.extra_seed_points || []).length);
  }

  function renderGameSelector(gamesList) {
    if (!els.selGame || !Array.isArray(gamesList)) {
      return;
    }
    const multi = gamesList.length > 1;
    els.selGame.innerHTML = "";
    gamesList.forEach(function (g) {
      const opt = document.createElement("option");
      opt.value = g.game_id;
      opt.textContent = g.display_name || g.short_name || g.game_id;
      els.selGame.appendChild(opt);
    });
    if (gamesList.some(function (g) { return g.game_id === state.activeGame; })) {
      els.selGame.value = state.activeGame;
    }
    if (els.wrapSelGame) {
      els.wrapSelGame.classList.toggle("hidden", !multi);
    }
    if (els.sepSelGame) {
      els.sepSelGame.classList.toggle("hidden", !multi);
    }
  }

  function applyGameProfile(prof) {
    if (prof && prof.game_id) {
      state.gameProfile = prof;
      state.activeGame = prof.game_id;
    }
    const showWater = supportsWaterTiers();
    const showTanks = supportsTankCorridors();
    if (els.selGame) {
      els.selGame.value = state.activeGame;
    }
    els.rowLayWater.classList.toggle("hidden", !showWater);
    let optWater = els.selColorMode ? els.selColorMode.querySelector('option[value="water"]') : null;
    if (showWater && !optWater && els.selColorMode) {
      optWater = document.createElement("option");
      optWater.value = "water";
      optWater.textContent = "Color: Water Depth";
      const uni = els.selColorMode.querySelector('option[value="uniform"]');
      if (uni) {
        els.selColorMode.insertBefore(optWater, uni);
      } else {
        els.selColorMode.appendChild(optWater);
      }
    } else if (!showWater && optWater) {
      optWater.remove();
    }
    els.legWater.classList.toggle("hidden", !showWater);
    els.rowLayTanks.classList.toggle("hidden", !showTanks);
    els.legTank.classList.toggle("hidden", !showTanks);
    if (!showWater && state.colorMode === "water") {
      state.colorMode = "height";
      els.selColorMode.value = "height";
    }
    const shortName = (state.gameProfile && state.gameProfile.short_name) || "MW3";
    if (els.lblGameDir) {
      els.lblGameDir.textContent = (state.gameProfile && state.gameProfile.game_dir_label)
        || (shortName + " Game Folder (zone/<lang>/)");
    }
    if (els.setGameDir) {
      els.setGameDir.placeholder = (state.gameProfile && state.gameProfile.game_dir_placeholder)
        || "Steam\\steamapps\\common\\Call of Duty Modern Warfare 3";
    }
    if (els.btnSettings) {
      els.btnSettings.title = "Configure Plutonium and " + shortName + " folders";
    }
  }

  function renderSettingsBadges() {
    const s = state.settings;
    if (!s) {
      return;
    }
    if (Array.isArray(s.games)) {
      renderGameSelector(s.games);
    }
    if (s.game_profile) {
      applyGameProfile(s.game_profile);
    } else if (s.active_game) {
      state.activeGame = s.active_game;
      applyGameProfile(state.gameProfile);
    }
    els.pillDisk.textContent = "Disk: " + s.free_disk_gb + " GB free";
    els.pillDisk.className = "pill " + (s.free_disk_gb >= 5.0 ? "pill-ok" : "pill-danger");

    els.pillCache.textContent = "Cache: " + s.cache_size_mb + " MB";
    els.pillCache.className = "pill pill-muted";

    const shortName = (state.gameProfile && state.gameProfile.short_name) || "MW3";
    if (s.game_running) {
      els.pillGameStatus.textContent = shortName + " Running (Close to Bake)";
      els.pillGameStatus.className = "pill pill-danger";
    } else {
      els.pillGameStatus.textContent = shortName + ": Closed (Ready)";
      els.pillGameStatus.className = "pill pill-ok";
    }
  }

  function showErrorBanner(title, msg, logPath, logText, expandLog) {
    els.errorBannerTitle.textContent = title || "Bake Failed";
    els.errorBannerMsg.textContent = msg || "See error log for details.";
    els.errorBannerPath.textContent = logPath ? ("Saved log: " + logPath) : "";
    els.errorBannerLog.textContent = logText || msg || "";
    const showDetails = Boolean(expandLog && (logText || logPath));
    els.errorBannerPath.classList.toggle("hidden", !(showDetails && logPath));
    els.errorBannerLog.classList.toggle("hidden", !showDetails);
    els.btnToggleErrorLog.textContent = showDetails ? "Hide Log" : "Show Log";
    els.btnToggleErrorLog.classList.toggle("hidden", !(logText || logPath));
    els.errorBanner.classList.remove("hidden");
  }

  function hideErrorBanner() {
    els.errorBanner.classList.add("hidden");
    els.errorBannerPath.classList.add("hidden");
    els.errorBannerLog.classList.add("hidden");
    els.btnToggleErrorLog.textContent = "Show Log";
  }

  function mapLabel(mapname) {
    if (!mapname) {
      return "";
    }
    if (state.activeMap === mapname && state.meta && state.meta.label) {
      return state.meta.label;
    }
    const found = state.maps.find(function (m) {
      return m.map === mapname;
    });
    if (found && found.label) {
      return found.label;
    }
    return mapname;
  }

  function renderMapList() {
    const q = (els.mapSearch.value || "").trim().toLowerCase();
    const list = els.mapList;
    list.innerHTML = "";

    const unbakedCount = state.maps.filter(function (m) {
      return m.status === "unbaked";
    }).length;
    els.btnBakeAllUnbaked.disabled = unbakedCount === 0;
    els.btnBakeAllUnbaked.textContent = unbakedCount > 0
      ? ("Bake All Unbaked (" + unbakedCount + ")")
      : "All Maps Baked";

    const filtered = state.maps.filter(function (m) {
      if (!q) {
        return true;
      }
      const hay = ((m.display_name || "") + " " + (m.label || "") + " " + (m.map || "")).toLowerCase();
      return hay.indexOf(q) !== -1;
    });
    if (!filtered.length) {
      list.innerHTML = q
        ? "<div class='empty-hint'>No maps match \"" + escapeHtml(q) + "\".</div>"
        : "<div class='empty-hint'>No custom maps found. Open Folders to set your Plutonium or work directory.</div>";
      return;
    }
    filtered.forEach(function (m) {
      const row = document.createElement("div");
      row.className = "map-row" + (state.activeMap === m.map ? " active" : "");
      let bCls = "badge-unbaked";
      let bTxt = "Unbaked";
      if (m.status === "baked") {
        bCls = "badge-baked";
        bTxt = "Baked";
      } else if (m.status === "builtin") {
        bCls = "badge-builtin";
        bTxt = "Built-in";
      } else if (m.status === "modified") {
        bCls = "badge-modified";
        bTxt = "Modified";
      }
      const conn = m.spawn_connectivity_pct != null
        ? (m.spawn_connectivity_pct.toFixed(0) + "% spawns")
        : (m.status === "builtin" ? "Shipped BWR" : (m.present_files + "/6 files"));
      const warnTxt = m.has_error
        ? "Last bake failed"
        : m.warnings_count > 0
          ? (m.warnings_count + " warn")
          : m.saved_to_map
            ? "Saved"
            : m.status === "builtin"
              ? "3D View Ready"
              : m.baked
                ? "In Cache"
                : "Not baked";
      const lbl = m.label || m.map;
      const nameHtml = m.display_name
        ? (escapeHtml(m.display_name) + " <span class='map-code'>(" + escapeHtml(m.map) + ")</span>")
        : escapeHtml(m.map);
      row.innerHTML =
        "<div class='map-row-top'>" +
          "<span class='map-name' title='" + escapeHtml(lbl) + "'>" + nameHtml + "</span>" +
          "<span class='badge " + bCls + "'>" + bTxt + "</span>" +
        "</div>" +
        "<div class='map-row-sub'>" +
          "<span>" + escapeHtml(conn) + "</span>" +
          "<span" + (m.has_error ? " style='color:#ff8080'" : "") + ">" + escapeHtml(warnTxt) + "</span>" +
        "</div>";
      row.addEventListener("click", function () {
        selectMap(m.map);
      });
      list.appendChild(row);
    });
  }

  function renderZControls() {
    els.zPresets.innerHTML = "";
    const is3D = state.viewMode === "3d" && state.webglOk;
    if (!state.preview || !state.preview.bounds) {
      els.zSlider.disabled = true;
      els.zValText.textContent = is3D ? "Off" : "All";
      return;
    }
    const b = state.preview.bounds;
    const zmin = Math.floor(b.zmin) - 16;
    const zmax = Math.ceil(b.zmax) + 96;
    els.zSlider.min = String(zmin);
    els.zSlider.max = String(zmax);
    els.zSlider.disabled = state.allFloors;
    if (state.sliceZ < zmin || state.sliceZ > zmax) {
      state.sliceZ = is3D ? zmax : Math.round((b.zmin + b.zmax) * 0.5);
    }
    els.zSlider.value = String(Math.round(state.sliceZ));
    els.zValText.textContent = state.allFloors ? (is3D ? "Off" : "All") : (Math.round(state.sliceZ) + " u");
    els.chkAllFloors.checked = state.allFloors;

    const slices = state.preview.z_slices || [];
    slices.forEach(function (zv, idx) {
      const btn = document.createElement("button");
      btn.className = "z-preset-btn" + (!state.allFloors && Math.abs(state.sliceZ - zv) < 16 ? " active" : "");
      btn.textContent = "F" + (idx + 1) + " (" + Math.round(zv) + ")";
      btn.title = (is3D ? "Cut above Z = " : "Slice floor at Z = ") + Math.round(zv);
      btn.addEventListener("click", function () {
        state.allFloors = false;
        state.sliceZ = Math.round(zv) + (is3D ? 56 : 0);
        renderZControls();
        renderActiveViewport();
      });
      els.zPresets.appendChild(btn);
    });
  }

  function renderSourcePill() {
    const hasMap = Boolean(state.activeMap && state.preview);
    if (!hasMap) {
      els.readonlyBadge.classList.add("hidden");
      return;
    }
    const meta = state.meta || {};
    const src = meta.nav_source || (state.preview && state.preview.source) || (isReadOnly() ? "builtin" : "work");
    const avail = Array.isArray(meta.available_sources) ? meta.available_sources : [];
    const hasWork = avail.indexOf("work") !== -1;
    const hasBuiltin = avail.indexOf("builtin") !== -1;
    const hasCustom = avail.indexOf("custom") !== -1;
    const isStale = Boolean(meta.is_stale_work);
    const olderThanLive = Boolean(meta.older_than_live);
    const workOlder = Boolean(meta.work_older_than_live);

    const subDir = (state.gameProfile && state.gameProfile.storage_subdir) || state.activeGame;
    const liveLabel = state.activeGame === "iw5"
      ? "In-Game Live (bwded/data)"
      : ("In-Game Live (" + subDir + "/botnav)");
    let label = liveLabel;
    let dotCls = "ro-dot ro-dot-live";
    let warnPill = false;
    let switchTarget = "";
    let switchText = "";
    let showDiscard = false;

    if (src === "builtin") {
      label = liveLabel;
      dotCls = "ro-dot ro-dot-live";
      if (hasWork) {
        switchTarget = "work";
        switchText = isStale ? "View Stale Cache" : "View Local Cache";
      }
      showDiscard = isStale;
    } else if (src === "custom") {
      if (olderThanLive) {
        label = "In-Game Override (Older than Live)";
        dotCls = "ro-dot ro-dot-warn";
        warnPill = true;
      } else {
        label = "In-Game Override (usermaps)";
        dotCls = "ro-dot ro-dot-custom";
      }
      if (hasBuiltin) {
        switchTarget = "builtin";
        switchText = "View Live";
      } else if (hasWork) {
        switchTarget = "work";
        switchText = "View Local Cache";
      }
    } else {
      dotCls = "ro-dot ro-dot-warn";
      warnPill = true;
      if (olderThanLive && meta.has_overrides) {
        label = "Local Override (Older than Live)";
      } else if (isStale || workOlder) {
        label = "Local Work Cache (Older than Live)";
      } else {
        label = "Local Work Cache (Uninstalled)";
      }
      if (hasCustom) {
        switchTarget = "custom";
        switchText = "View Override";
      } else if (hasBuiltin) {
        switchTarget = "builtin";
        switchText = "View Live";
      }
      showDiscard = isStale || (workOlder && !meta.has_overrides);
    }

    els.sourceDot.className = dotCls;
    els.sourceBadgeText.textContent = label;
    els.readonlyBadge.classList.toggle("source-warn", warnPill);
    els.readonlyBadge.classList.remove("hidden");

    if (switchTarget) {
      els.btnSwitchSource.dataset.targetSource = switchTarget;
      els.btnSwitchSource.textContent = switchText;
      els.btnSwitchSource.classList.remove("hidden");
    } else {
      els.btnSwitchSource.dataset.targetSource = "";
      els.btnSwitchSource.classList.add("hidden");
    }
    els.btnDiscardStaleCache.classList.toggle("hidden", !showDiscard);
  }

  function renderInspector() {
    const hasMap = Boolean(state.activeMap);
    const meta = state.meta || {};
    const rd = state.readiness;
    const ov = state.overrides;
    const ro = isReadOnly();

    const activeLabel = hasMap ? mapLabel(state.activeMap) : "";
    els.activeMapTitle.textContent = activeLabel || "No Map Selected";
    renderSourcePill();

    els.btnBakeMap.disabled = !hasMap;
    els.btnBakeMap.textContent = ro
      ? "Bake Custom Override"
      : (meta.has_preview ? "Re-Bake Map" : "Bake Map");
    els.btnSaveMap.disabled = ro || !(hasMap && (meta.has_all_shipping_work || meta.saved_to_map));
    const staleRepack = Boolean(meta.repack_cache_stale);
    els.btnExportZip.disabled = ro || !(hasMap && (meta.has_all_shipping_work || meta.saved_to_map));
    els.btnRepackLinks.disabled = ro || staleRepack || !(hasMap && meta.has_repack_cache);
    els.btnClearLinks.disabled = ro || staleRepack || !(hasMap && (ov.disabled_links || []).length > 0);
    els.btnAddFoliage.disabled = ro || staleRepack || !hasMap;
    els.btnRepackFoliage.disabled = ro || staleRepack || !(hasMap && meta.has_repack_cache);
    els.btnAddSeed.disabled = ro || !hasMap;
    els.btnRebakeSeeds.disabled = ro || !hasMap;

    els.linkOverrideDesc.textContent = ro
      ? "Built-in shipped map (read-only). Click Bake Custom Override to customize links."
      : staleRepack
        ? "Installed usermaps override is newer than local repack cache. Run Re-Bake Map before editing links."
        : "Click any link in 3D or 2D to disable or re-enable it (~0.3 s offline repack, zero server runs).";

    // Persisted bake error banner for active map
    if (hasMap && meta.last_error) {
      const errLines = String(meta.last_error).split("\n");
      let summaryLine = "Previous bake failed.";
      for (let i = 0; i < errLines.length; i++) {
        if (errLines[i].indexOf("Error:") === 0) {
          summaryLine = errLines[i].slice(6).trim() || summaryLine;
          break;
        }
      }
      showErrorBanner("Last Bake Failed (" + activeLabel + ")", summaryLine, meta.last_error_path || "", meta.last_error, false);
    } else if (!state.bakePollId) {
      hideErrorBanner();
    }

    // Unbaked overlay ONLY when preview is absent (Built-in maps with preview render live in 3D/2D!)
    if (hasMap && !state.preview) {
      if (meta.builtin_baked) {
        els.unbakedTitle.textContent = activeLabel + " (Built-in / Pre-Baked)";
        els.unbakedDesc.textContent = "This map ships pre-baked with Bot Warfare Reborn (" +
          (meta.builtin_bna_path || "plugins/bwded/data") +
          "). Click below to build a custom editable override.";
        els.btnBakeFromOverlay.textContent = "Bake Custom Override";
      } else {
        els.unbakedTitle.textContent = activeLabel + " (Not Baked Yet)";
        els.unbakedDesc.textContent = "This map has no baked bot navmesh yet. Click below to capture and bake all 6 Bot Warfare Reborn layers in ~1.5 to 3 minutes.";
        els.btnBakeFromOverlay.textContent = "Bake Map Now";
      }
      els.unbakedOverlay.classList.remove("hidden");
    } else {
      els.unbakedOverlay.classList.add("hidden");
    }

    // Readiness card
    if (!rd) {
      const oc = (state.preview && state.preview.overlay_counts) || {};
      const src = meta.nav_source || (state.preview && state.preview.source) || (ro ? "builtin" : "none");
      const obbVal = meta.obbs_count != null ? meta.obbs_count : (oc.foliage != null ? oc.foliage : "--");
      els.statAreas.textContent = oc.areas != null ? (String(oc.areas) + " (" + (oc.portals || 0) + "p)") : "--";
      els.statLinks.textContent = oc.links != null ? String(oc.links) : "--";
      els.statZonesObbs.textContent = (oc.zones != null ? String(oc.zones) : "--") + " / " + String(obbVal);
      if (ro || src === "builtin") {
        els.badgeReady.textContent = "BUILT-IN";
        els.badgeReady.className = "badge badge-builtin";
        els.statSpawns.textContent = "Shipped";
        els.statMetaStrip.textContent = "Shipped with Bot Warfare Reborn (Read-Only)";
        const subDir = (state.gameProfile && state.gameProfile.storage_subdir) || state.activeGame;
        const stockLoc = state.activeGame === "iw5"
          ? "plugins/bwded/data/"
          : ("storage/" + subDir + "/botnav/");
        els.warnList.innerHTML = "<div class='muted-note'>Pre-baked navmesh ships in " + stockLoc + ". Inspecting live in 3D/2D!</div>";
      } else if (src === "custom") {
        els.badgeReady.textContent = "INSTALLED";
        els.badgeReady.className = "badge badge-baked";
        els.statSpawns.textContent = "Unchecked";
        els.statMetaStrip.textContent = "Installed in usermaps/" + (state.activeMap || "") + "/botnav/";
        els.warnList.innerHTML = "<div class='muted-note'>Viewing installed usermaps navmesh (no local readiness.json). Re-bake to run spawn checks.</div>";
      } else if (state.preview) {
        els.badgeReady.textContent = "LOCAL CACHE";
        els.badgeReady.className = "badge badge-warn";
        els.statSpawns.textContent = "Unchecked";
        els.statMetaStrip.textContent = "Repack Cache: " + (meta.repack_cache_mb || 0) + " MB | No readiness.json";
        els.warnList.innerHTML = "<div class='muted-note'>Viewing local work cache without a readiness report.</div>";
      } else {
        els.badgeReady.textContent = "UNBAKED";
        els.badgeReady.className = "badge badge-muted";
        els.statSpawns.textContent = "--";
        els.statMetaStrip.textContent = "Cache: -- | Bake Time: --";
        els.warnList.innerHTML = "<div class='muted-note'>Bake this map to generate a readiness report.</div>";
      }
    } else {
      els.badgeReady.textContent = rd.ready ? "READY" : "NEEDS ATTENTION";
      els.badgeReady.className = "badge " + (rd.ready ? "badge-ready" : "badge-warn");
      const pct = rd.spawn_connectivity_pct != null ? rd.spawn_connectivity_pct.toFixed(1) : "0.0";
      els.statSpawns.textContent = (rd.spawn_connected || 0) + "/" + (rd.spawn_snapped || 0) + " (" + pct + "%)";
      const cnt = rd.counts || {};
      els.statAreas.textContent = String(cnt.areas || 0) + " (" + (cnt.portals || 0) + "p)";
      els.statLinks.textContent = (cnt.links_active != null ? cnt.links_active : 0) + "/" + (cnt.links_total || 0);
      const obbText = meta.obbs_count != null ? String(meta.obbs_count) : "--";
      els.statZonesObbs.textContent = (cnt.zones || 0) + " / " + obbText;
      const bakeS = (rd.timings_s && rd.timings_s.total_s) ? (rd.timings_s.total_s.toFixed(1) + " s") : "--";
      els.statMetaStrip.textContent = "Repack Cache: " + (meta.repack_cache_mb || 0) + " MB | Bake: " + bakeS;

      els.warnList.innerHTML = "";
      const warns = rd.warnings || [];
      if (!warns.length) {
        els.warnList.innerHTML = "<div class='muted-note'>Zero warnings. Map is ready for bots!</div>";
      } else {
        warns.forEach(function (w) {
          const btn = document.createElement("button");
          btn.className = "warn-item";
          const posStr = w.pos ? ("[" + Math.round(w.pos[0]) + ", " + Math.round(w.pos[1]) + ", " + Math.round(w.pos[2]) + "]") : "";
          btn.innerHTML = "<span class='warn-kind'>" + escapeHtml(w.kind || "warning") + "</span>" +
            escapeHtml(w.message || "") + (posStr ? (" <span style='color:#9ab0a2'>" + posStr + "</span>") : "");
          btn.addEventListener("click", function () {
            if (w.pos && w.pos.length >= 3) {
              zoomToPoint(w.pos[0], w.pos[1], w.pos[2]);
            }
          });
          els.warnList.appendChild(btn);
        });
      }
    }

    const ocFoliage = (state.preview && state.preview.foliage) ? state.preview.foliage.length : null;
    const obbDisp = meta.obbs_count != null ? meta.obbs_count : (ocFoliage != null ? ocFoliage : "--");
    els.badgeObbs.textContent = obbDisp + " OBBs";

    // Disabled Links chips
    els.disabledLinksList.innerHTML = "";
    const dlinks = ov.disabled_links || [];
    if (!dlinks.length) {
      els.disabledLinksList.innerHTML = "<span class='muted-note'>No disabled links.</span>";
    } else {
      dlinks.forEach(function (lid) {
        const chip = document.createElement("span");
        chip.className = "chip";
        chip.innerHTML = "#" + lid + (ro ? "" : " <button class='chip-del' title='Re-enable link'>x</button>");
        const delBtn = chip.querySelector(".chip-del");
        if (delBtn) {
          delBtn.addEventListener("click", function () { toggleDisabledLink(lid); });
        }
        els.disabledLinksList.appendChild(chip);
      });
    }

    // Foliage Keywords chips
    els.foliageList.innerHTML = "";
    const kws = ov.extra_foliage_keywords || [];
    if (!kws.length) {
      els.foliageList.innerHTML = "<span class='muted-note'>No custom foliage keywords.</span>";
    } else {
      kws.forEach(function (kw) {
        const chip = document.createElement("span");
        chip.className = "chip";
        chip.innerHTML = escapeHtml(kw) + (ro ? "" : " <button class='chip-del' title='Remove keyword'>x</button>");
        const delBtn = chip.querySelector(".chip-del");
        if (delBtn) {
          delBtn.addEventListener("click", function () { removeFoliageKeyword(kw); });
        }
        els.foliageList.appendChild(chip);
      });
    }

    // Extra Seed Points chips
    els.seedsList.innerHTML = "";
    const seeds = ov.extra_seed_points || [];
    if (!seeds.length) {
      els.seedsList.innerHTML = "<span class='muted-note'>No extra seed points.</span>";
    } else {
      seeds.forEach(function (pt, idx) {
        const chip = document.createElement("span");
        chip.className = "chip";
        chip.innerHTML = Math.round(pt[0]) + "," + Math.round(pt[1]) + "," + Math.round(pt[2]) +
          (ro ? "" : " <button class='chip-del' title='Remove seed'>x</button>");
        const delBtn = chip.querySelector(".chip-del");
        if (delBtn) {
          delBtn.addEventListener("click", function () { removeSeedPoint(idx); });
        }
        els.seedsList.appendChild(chip);
      });
    }

    if (!ro && (meta.requires_floor_rebake || seeds.length > 0)) {
      els.badgeRebake.classList.remove("hidden");
    } else {
      els.badgeRebake.classList.add("hidden");
    }

    updateOverlayCounts();
  }

  function zoomToPoint(x, y, z) {
    state.cam.cx = x;
    state.cam.cy = y;
    state.cam.scale = Math.max(state.cam.scale, 0.55);

    state.cam3.fly = false;
    state.cam3.tx = x;
    state.cam3.ty = y;
    state.cam3.tz = z;
    state.cam3.dist = Math.min(state.cam3.dist, 520);

    if (state.viewMode === "2d") {
      state.allFloors = false;
      state.sliceZ = Math.round(z);
    } else if (!state.allFloors && z > state.sliceZ) {
      state.sliceZ = Math.round(z) + 64;
    }
    state.ping = { x: x, y: y, z: z, t0: performance.now() };
    updateModeUI();
    renderActiveViewport();
  }

  // -----------------------------------------------------------------------
  // Backend Actions (pywebview js_api)
  // -----------------------------------------------------------------------
  async function refreshAll(keepSelected) {
    const a = api();
    if (!a) {
      return;
    }
    const [st, lm] = await Promise.all([a.get_settings(), a.list_maps()]);
    if (st && st.app_version && els.brandVer) {
      els.brandVer.textContent = "v" + String(st.app_version).replace(/^[vV]/, "");
      document.title = "BWR Map Studio " + els.brandVer.textContent;
    }
    if (st && st.ok) {
      state.settings = st;
      renderSettingsBadges();
    }
    if (lm && lm.ok) {
      state.maps = lm.maps || [];
      renderMapList();
    }
    if (!keepSelected && !state.activeMap && state.maps.length > 0) {
      const target = (state.settings && state.settings.initial_map) || state.maps[0].map;
      await selectMap(target);
    }
  }

  async function fetchGrayboxMeshAsync(mapname, token) {
    const a = api();
    if (!a || typeof a.get_map_3d_mesh !== "function") {
      return;
    }
    try {
      const res = await a.get_map_3d_mesh(mapname);
      if (token !== state.meshRequestToken || state.activeMap !== mapname) {
        return;
      }
      if (res && res.ok && (res.mesh_3d || extractPropsMesh(res, res.mesh_3d))) {
        state.mesh3d = res.mesh_3d || null;
        state.propsMesh3d = extractPropsMesh(res, res.mesh_3d);
        uploadGrayboxMesh(state.mesh3d);
        uploadPropsMesh(state.propsMesh3d);
        updateOverlayCounts();
        renderActiveViewport();
      } else {
        state.mesh3d = null;
        state.propsMesh3d = null;
        uploadGrayboxMesh(null);
        uploadPropsMesh(null);
        updateOverlayCounts();
      }
    } catch (err) {
      // Graceful fallback when mesh_3d unavailable
      if (token === state.meshRequestToken) {
        state.mesh3d = null;
        state.propsMesh3d = null;
        uploadGrayboxMesh(null);
        uploadPropsMesh(null);
        updateOverlayCounts();
      }
    }
  }

  async function selectMap(mapname) {
    const a = api();
    if (!a) {
      return;
    }
    const res = await a.load_map(mapname);
    if (!res || !res.ok) {
      showToast((res && res.error) || "Failed to load map.", "err");
      return;
    }
    state.activeMap = res.map;
    state.preview = res.preview;
    state.readiness = res.readiness;
    state.overrides = res.overrides || { disabled_links: [], extra_foliage_keywords: [], extra_seed_points: [] };
    state.meta = res.meta || {};
    state.mesh3d = (res.preview && res.preview.mesh_3d) || null;
    state.propsMesh3d = extractPropsMesh(res.preview, state.mesh3d);
    state.allFloors = true;
    state.hoverLink = null;
    state.hoverVantage = null;

    uploadGrayboxMesh(state.mesh3d);
    uploadPropsMesh(state.propsMesh3d);
    rebuild3DScene();
    renderMapList();
    renderZControls();
    renderInspector();
    fitView();

    // Stream optional 3D graybox mesh asynchronously so load_map stays <50 ms
    state.meshRequestToken++;
    const tok = state.meshRequestToken;
    if (!state.mesh3d && state.preview && state.webglOk) {
      fetchGrayboxMeshAsync(res.map, tok);
    }
  }

  async function toggleDisabledLink(linkId) {
    if (!state.activeMap || state.busyRepack) {
      return;
    }
    if (isReadOnly()) {
      showToast("Built-in shipped map is read-only. Click 'Bake Custom Override' to edit links.", "warn");
      return;
    }
    if (state.meta && state.meta.repack_cache_stale) {
      showToast("Local repack cache is older than the installed usermaps override. Run Re-Bake Map first before editing links.", "warn");
      return;
    }
    const cur = new Set(state.overrides.disabled_links || []);
    if (cur.has(linkId)) {
      cur.delete(linkId);
    } else {
      cur.add(linkId);
    }
    state.overrides.disabled_links = Array.from(cur).sort(function (a, b) { return a - b; });
    rebuild3DLinks();
    renderInspector();
    renderActiveViewport();

    if (els.chkAutoRepack.checked && state.meta && state.meta.has_repack_cache) {
      await runRepack("Updated link #" + linkId);
    } else {
      await api().save_overrides(state.activeMap, state.overrides, false);
    }
  }

  async function runRepack(prefix) {
    if (!state.activeMap || state.busyRepack || isReadOnly()) {
      return;
    }
    state.busyRepack = true;
    try {
      const res = await api().repack_map(state.activeMap, state.overrides);
      if (!res || !res.ok) {
        showToast((res && res.error) || "Offline repack failed.", "err");
        return;
      }
      state.preview = res.preview;
      state.readiness = res.readiness;
      state.overrides = res.overrides;
      state.meta = res.meta;
      rebuild3DScene();
      renderInspector();
      renderActiveViewport();
      const t = res.repack && res.repack.timings_s ? res.repack.timings_s.total_s.toFixed(2) + " s" : "done";
      showToast((prefix || "Repacked") + " in " + t + " (offline)", "ok");
      const lm = await api().list_maps();
      if (lm && lm.ok) {
        state.maps = lm.maps || [];
        renderMapList();
      }
    } finally {
      state.busyRepack = false;
    }
  }

  async function addFoliageKeyword() {
    if (!state.activeMap || isReadOnly()) {
      return;
    }
    const raw = (els.inputFoliage.value || "").trim();
    if (!raw) {
      return;
    }
    const parts = raw.split(",").map(function (s) { return s.trim(); }).filter(Boolean);
    const cur = state.overrides.extra_foliage_keywords || [];
    const seen = new Set(cur.map(function (s) { return s.toLowerCase(); }));
    parts.forEach(function (p) {
      if (!seen.has(p.toLowerCase())) {
        seen.add(p.toLowerCase());
        cur.push(p);
      }
    });
    state.overrides.extra_foliage_keywords = cur;
    els.inputFoliage.value = "";
    renderInspector();
    await api().save_overrides(state.activeMap, state.overrides, false);
  }

  async function removeFoliageKeyword(kw) {
    if (!state.activeMap || isReadOnly()) {
      return;
    }
    state.overrides.extra_foliage_keywords = (state.overrides.extra_foliage_keywords || []).filter(function (k) {
      return k !== kw;
    });
    renderInspector();
    await api().save_overrides(state.activeMap, state.overrides, false);
  }

  async function addSeedPoint(x, y, z) {
    if (!state.activeMap) {
      return;
    }
    if (isReadOnly()) {
      showToast("Built-in shipped map is read-only. Click 'Bake Custom Override' to add seeds.", "warn");
      return;
    }
    const seeds = state.overrides.extra_seed_points || [];
    seeds.push([Math.round(x * 10) / 10, Math.round(y * 10) / 10, Math.round(z * 10) / 10]);
    state.overrides.extra_seed_points = seeds;
    rebuild3DSpawnsAndSeeds();
    renderInspector();
    renderActiveViewport();
    await api().save_overrides(state.activeMap, state.overrides, false);
    showToast("Added seed [" + Math.round(x) + ", " + Math.round(y) + ", " + Math.round(z) + "] - Requires Floor Re-Bake", "warn");
  }

  async function removeSeedPoint(idx) {
    if (!state.activeMap || isReadOnly()) {
      return;
    }
    const seeds = state.overrides.extra_seed_points || [];
    seeds.splice(idx, 1);
    state.overrides.extra_seed_points = seeds;
    rebuild3DSpawnsAndSeeds();
    renderInspector();
    renderActiveViewport();
    await api().save_overrides(state.activeMap, state.overrides, false);
  }

  // -----------------------------------------------------------------------
  // Live Streaming Bake Worker Polling (Single Map + Batch All Unbaked)
  // -----------------------------------------------------------------------
  async function startBake() {
    if (!state.activeMap) {
      return;
    }
    hideErrorBanner();
    if (!isReadOnly()) {
      await api().save_overrides(state.activeMap, state.overrides, false);
    }
    const res = await api().start_bake(state.activeMap, 4);
    if (!res || !res.ok) {
      const errMsg = (res && res.error) || "Could not start bake.";
      showToast(errMsg, "err");
      showErrorBanner("Bake Refused (" + mapLabel(state.activeMap) + ")", errMsg, res && res.error_log_path, res && res.error_log_text, true);
      await refreshAll(true);
      return;
    }
    els.bakeTitle.textContent = "Baking " + mapLabel(state.activeMap) + "...";
    els.bakeStageBadge.textContent = "[1/8]";
    els.bakePctText.textContent = "5%";
    els.bakeProgressFill.style.width = "5%";
    els.bakeLog.textContent = "";
    els.bakeOverlay.classList.remove("hidden");
    pollBake();
    state.bakePollId = setInterval(pollBake, 250);
  }

  async function startBatchBake() {
    hideErrorBanner();
    const res = await api().start_batch_bake(null, 4);
    if (!res || !res.ok) {
      const errMsg = (res && res.error) || "Could not start batch bake.";
      showToast(errMsg, "warn");
      return;
    }
    const st = res.status || {};
    els.bakeTitle.textContent = "Batch Baking (" + (st.batch_index || 1) + "/" + (st.batch_total || 1) + "): " + mapLabel(st.map || "");
    els.bakeStageBadge.textContent = "[1/8]";
    els.bakePctText.textContent = "2%";
    els.bakeProgressFill.style.width = "2%";
    els.bakeLog.textContent = "";
    els.bakeOverlay.classList.remove("hidden");
    pollBake();
    state.bakePollId = setInterval(pollBake, 250);
  }

  async function pollBake() {
    const a = api();
    if (!a) {
      return;
    }
    const st = await a.get_bake_status();
    if (!st) {
      return;
    }
    if (st.batch) {
      els.bakeTitle.textContent = "Batch Baking (" + (st.batch_index || 1) + "/" + (st.batch_total || 1) + "): " + mapLabel(st.map || "");
    } else if (st.map) {
      els.bakeTitle.textContent = "Baking " + mapLabel(st.map) + "...";
    }
    els.bakeTimer.textContent = (st.elapsed_s || 0).toFixed(1) + " s";

    const stIdx = Number(st.stage_idx || 0);
    const stTotal = Number(st.stage_total || 8);
    if (stIdx > 0 && stTotal > 0) {
      els.bakeStageBadge.textContent = "[" + stIdx + "/" + stTotal + "]";
      els.bakeStageBadge.classList.remove("hidden");
    } else if (st.running) {
      els.bakeStageBadge.textContent = "[0/" + stTotal + "]";
      els.bakeStageBadge.classList.remove("hidden");
    } else {
      els.bakeStageBadge.classList.add("hidden");
    }

    const label = st.stage_label || st.stage || "Working...";
    els.bakeStage.textContent = label;

    const rawPct = st.pct != null ? Number(st.pct) : Number(st.progress_pct || 0);
    const pct = Math.round(clamp(rawPct, st.running ? 2 : 0, 100));
    els.bakePctText.textContent = pct + "%";
    els.bakeProgressFill.style.width = pct + "%";

    const lines = st.log_tail || [];
    els.bakeLog.textContent = lines.join("\n");
    els.bakeLog.scrollTop = els.bakeLog.scrollHeight;

    if (!st.running && st.done) {
      clearInterval(state.bakePollId);
      state.bakePollId = null;
      els.bakeOverlay.classList.add("hidden");
      if (st.cancelled) {
        showToast(st.batch ? ("Batch cancelled (" + (st.batch_completed || []).length + "/" + (st.batch_total || 0) + " baked).") : "Bake cancelled.", "warn");
        await refreshAll(true);
      } else if (st.ok) {
        if (st.batch) {
          showToast("Batch complete: baked " + (st.batch_completed || []).length + "/" + (st.batch_total || 0) + " maps in " + (st.elapsed_s || 0).toFixed(1) + " s!", "ok");
        } else {
          showToast("Baked " + st.map + " in " + (st.elapsed_s || 0).toFixed(1) + " s!", "ok");
        }
        await refreshAll(true);
        if (st.map) {
          await selectMap(st.map);
        }
      } else {
        const errMsg = st.error || "Bake failed.";
        showToast(errMsg, "err");
        await refreshAll(true);
        const failTitle = st.batch ? "Batch Bake Finished with Errors" : ("Bake Failed (" + (st.map || "map") + ")");
        showErrorBanner(failTitle, errMsg, st.error_log_path || "", st.error_log_text || lines.join("\n"), true);
      }
    }
  }

  // -----------------------------------------------------------------------
  // Event Wiring (3D Orbit/Fly, 2D Pan/Zoom, Overlays, ResizeObserver)
  // -----------------------------------------------------------------------
  function isTypingTarget(ev) {
    const t = ev.target;
    if (!t) {
      return false;
    }
    if (t.tagName === "TEXTAREA" || t.tagName === "SELECT") {
      return true;
    }
    if (t.tagName === "INPUT") {
      const tp = (t.type || "text").toLowerCase();
      return tp !== "checkbox" && tp !== "radio" && tp !== "range" && tp !== "button";
    }
    return false;
  }

  function bindEvents() {
    window.addEventListener("resize", resizeViewports);
    if (typeof ResizeObserver !== "undefined") {
      const ro = new ResizeObserver(function () {
        resizeViewports();
      });
      ro.observe(els.canvasStage);
    }

    // Classic Win95 frameless window controls + bottom-right resize grip
    if (els.btnWinMin) {
      els.btnWinMin.addEventListener("click", function () {
        const a = api();
        if (a && a.win_minimize) {
          a.win_minimize();
        }
      });
    }
    function toggleWinMax() {
      const a = api();
      if (!a || !a.win_toggle_maximize) {
        return;
      }
      Promise.resolve(a.win_toggle_maximize()).then(function (res) {
        if (res && els.btnWinMax) {
          els.btnWinMax.classList.toggle("is-maximized", Boolean(res.maximized));
        }
      }).catch(function () {});
    }
    if (els.btnWinMax) {
      els.btnWinMax.addEventListener("click", toggleWinMax);
    }
    if (els.winTitleDrag) {
      els.winTitleDrag.addEventListener("dblclick", toggleWinMax);
    }
    if (els.btnWinClose) {
      els.btnWinClose.addEventListener("click", function () {
        const a = api();
        if (a && a.win_close) {
          a.win_close();
        } else {
          window.close();
        }
      });
    }
    if (els.winResizeGrip) {
      let resizing = false;
      let startX = 0;
      let startY = 0;
      let startW = 0;
      let startH = 0;
      let resizeRaf = 0;
      let pendingW = 0;
      let pendingH = 0;
      els.winResizeGrip.addEventListener("mousedown", function (ev) {
        if (ev.button !== 0) {
          return;
        }
        ev.preventDefault();
        resizing = true;
        startX = ev.screenX;
        startY = ev.screenY;
        startW = window.outerWidth || window.innerWidth || 1360;
        startH = window.outerHeight || window.innerHeight || 860;
        if (els.btnWinMax) {
          els.btnWinMax.classList.remove("is-maximized");
        }
      });
      window.addEventListener("mousemove", function (ev) {
        if (!resizing) {
          return;
        }
        pendingW = Math.max(1040, Math.round(startW + (ev.screenX - startX)));
        pendingH = Math.max(680, Math.round(startH + (ev.screenY - startY)));
        if (!resizeRaf) {
          resizeRaf = requestAnimationFrame(function () {
            resizeRaf = 0;
            const a = api();
            if (a && a.win_resize) {
              a.win_resize(pendingW, pendingH);
            }
          });
        }
      });
      window.addEventListener("mouseup", function () {
        resizing = false;
      });
    }

    els.mapSearch.addEventListener("input", renderMapList);
    els.btnRefreshMaps.addEventListener("click", function () { refreshAll(true); });

    // Multi-Game Switcher (shown only when >1 game adapter is registered)
    els.selGame.addEventListener("change", async function (ev) {
      const targetGame = ev.target.value;
      const a = api();
      if (!a || !a.set_game) { return; }
      const res = await a.set_game(targetGame);
      if (!res || !res.ok) {
        els.selGame.value = state.activeGame;
        showToast((res && res.error) || "Failed to switch game.", "err");
        return;
      }
      state.activeMap = null;
      state.preview = null;
      state.readiness = null;
      state.overrides = { disabled_links: [], extra_foliage_keywords: [], extra_seed_points: [] };
      state.meta = null;
      state.mesh3d = null;
      state.propsMesh3d = null;
      state.hoverLink = null;
      state.hoverVantage = null;
      uploadGrayboxMesh(null);
      uploadPropsMesh(null);
      if (res.profile) {
        applyGameProfile(res.profile);
      }
      if (res.settings && res.settings.ok) {
        state.settings = res.settings;
        renderSettingsBadges();
      }
      state.maps = res.maps || [];
      rebuild3DScene();
      renderMapList();
      renderZControls();
      renderInspector();
      renderActiveViewport();
      if (state.maps.length > 0) {
        await selectMap(state.maps[0].map);
      }
      const gName = (res.profile && res.profile.display_name) || targetGame.toUpperCase();
      showToast("Switched to " + gName + " (" + state.maps.length + " maps).", "info");
    });

    // View mode & camera buttons
    els.btnView3D.addEventListener("click", function () { setViewMode("3d"); });
    els.btnView2D.addEventListener("click", function () { setViewMode("2d"); });
    els.btnFlyToggle.addEventListener("click", function () { setFlyMode(!state.cam3.fly); });
    els.btnToggleLayers.addEventListener("click", function () {
      state.drawerOpen = !state.drawerOpen;
      els.overlayDrawer.classList.toggle("hidden", !state.drawerOpen);
      els.btnToggleLayers.classList.toggle("active-toggle", state.drawerOpen);
    });
    els.selColorMode.addEventListener("change", function (ev) {
      state.colorMode = ev.target.value;
      state.layers.sky = state.colorMode === "sky";
      $("laySky").checked = state.layers.sky;
      rebuild3DScene();
      renderActiveViewport();
    });

    // Primary overlay toggles
    [
      ["layAreas", "areas"],
      ["layAreaFill", "areaFill"],
      ["layEdges", "edges"],
      ["layPortals", "portals"],
      ["layCrouch", "crouch"],
      ["layWater", "water"],
      ["layTanks", "tanks"],
      ["layMesh", "mesh"],
      ["layViewblockers", "viewblockers"],
      ["layLinks", "links"],
      ["layVantages", "vantages"],
      ["layZones", "zones"],
      ["laySky", "sky"],
      ["layFoliage", "foliage"],
      ["laySpawns", "spawns"],
      ["laySeeds", "seeds"],
    ].forEach(function (pair) {
      $(pair[0]).addEventListener("change", function (ev) {
        const checked = Boolean(ev.target.checked);
        state.layers[pair[1]] = checked;
        if (pair[1] === "sky") {
          state.colorMode = checked ? "sky" : (state.colorMode === "sky" ? "height" : state.colorMode);
          els.selColorMode.value = state.colorMode;
          rebuild3DScene();
        } else if (pair[1] === "zones") {
          rebuild3DScene();
        } else if (pair[1] === "spawns" || pair[1] === "seeds") {
          rebuild3DSpawnsAndSeeds();
        }
        renderActiveViewport();
      });
    });

    els.canvasStage.addEventListener("mouseleave", function () {
      updateTooltip(0, 0, null, null);
    });

    // Link sub-kind filters
    [
      ["lkDrop", "drop"],
      ["lkPane", "pane"],
      ["lkMantle", "mantle"],
      ["lkLadder", "ladder"],
      ["lkJump", "jump"],
      ["lkDisabled", "disabled"],
    ].forEach(function (pair) {
      $(pair[0]).addEventListener("change", function (ev) {
        state.linkKinds[pair[1]] = Boolean(ev.target.checked);
        rebuild3DLinks();
        renderActiveViewport();
      });
    });

    // Zoom & fit
    els.btnZoomIn.addEventListener("click", function () {
      if (state.viewMode === "3d") {
        state.cam3.dist = Math.max(40, state.cam3.dist * 0.78);
      } else {
        state.cam.scale = Math.min(4.0, state.cam.scale * 1.25);
      }
      renderActiveViewport();
    });
    els.btnZoomOut.addEventListener("click", function () {
      if (state.viewMode === "3d") {
        state.cam3.dist = Math.min(20000, state.cam3.dist / 0.78);
      } else {
        state.cam.scale = Math.max(0.03, state.cam.scale / 1.25);
      }
      renderActiveViewport();
    });
    els.btnResetView.addEventListener("click", fitView);

    // Z-cut / Z-slice controls
    els.chkAllFloors.addEventListener("change", function (ev) {
      state.allFloors = Boolean(ev.target.checked);
      renderZControls();
      renderActiveViewport();
    });
    els.zSlider.addEventListener("input", function (ev) {
      state.allFloors = false;
      state.sliceZ = Number(ev.target.value);
      els.zValText.textContent = Math.round(state.sliceZ) + " u";
      els.chkAllFloors.checked = false;
      renderActiveViewport();
    });
    els.zBandSlider.addEventListener("input", function (ev) {
      state.sliceBand = Number(ev.target.value);
      els.zBandText.textContent = String(state.sliceBand);
      renderActiveViewport();
    });

    // Keyboard controls for 3D Fly/Orbit (F, V, WASD, E/Q/Space/C/Shift) + non-colliding Ctrl+C copy
    const MOVE_KEYS = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "KeyC", "Space", "ShiftLeft", "ShiftRight"]);
    window.addEventListener("keydown", function (ev) {
      if ((ev.ctrlKey || ev.metaKey) && !ev.altKey && ev.code === "KeyC" && !isTypingTarget(ev)) {
        const sel = window.getSelection ? window.getSelection().toString() : "";
        if (!sel && state.preview) {
          ev.preventDefault();
          copyCursorCoords(null);
          return;
        }
      }
      if (isTypingTarget(ev) || ev.ctrlKey || ev.altKey || ev.metaKey) {
        return;
      }
      if (ev.code === "KeyV") {
        setViewMode(state.viewMode === "3d" ? "2d" : "3d");
        ev.preventDefault();
        return;
      }
      if (state.viewMode === "3d" && state.webglOk) {
        if (ev.code === "KeyF") {
          setFlyMode(!state.cam3.fly);
          ev.preventDefault();
          return;
        }
        if (MOVE_KEYS.has(ev.code)) {
          state.cam3.keys.add(ev.code);
          requestRender3D();
          ev.preventDefault();
        }
      }
    });
    window.addEventListener("keyup", function (ev) {
      state.cam3.keys.delete(ev.code);
    });
    window.addEventListener("blur", function () {
      state.cam3.keys.clear();
    });
    document.addEventListener("visibilitychange", function () {
      if (document.hidden) {
        state.cam3.keys.clear();
        cancelRender3D();
      } else if (state.viewMode === "3d" && state.webglOk) {
        requestRender3D();
      }
    });

    // 3D WebGL2 Mouse Controls (Orbit, Pan, Fly Look, Raycast Click Link, Shift+Click Seed, DblClick Focus)
    els.canvas3D.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });
    els.canvas3D.addEventListener("mousedown", function (ev) {
      if (state.viewMode !== "3d") { return; }
      const c = state.cam3;
      c.downX = ev.clientX;
      c.downY = ev.clientY;
      c.dragX = ev.clientX;
      c.dragY = ev.clientY;
      c.moved = false;
      if (c.fly) {
        c.dragMode = "fly";
      } else if (ev.button === 2 || ev.button === 1 || ev.ctrlKey) {
        c.dragMode = "pan";
      } else if (ev.button === 0) {
        c.dragMode = "orbit";
      }
      els.canvasStage.classList.add("dragging");
    });

    els.canvas3D.addEventListener("dblclick", function (ev) {
      if (state.viewMode !== "3d" || !state.preview) { return; }
      const rect = els.canvasStage.getBoundingClientRect();
      const pt = raycastWorldPoint(ev.clientX - rect.left, ev.clientY - rect.top);
      if (pt) {
        state.cam3.fly = false;
        state.cam3.tx = pt[0];
        state.cam3.ty = pt[1];
        state.cam3.tz = pt[2];
        state.cam3.dist = Math.min(state.cam3.dist, 750);
        state.ping = { x: pt[0], y: pt[1], z: pt[2], t0: performance.now() };
        updateModeUI();
        requestRender3D();
      }
    });

    els.canvas3D.addEventListener("wheel", function (ev) {
      if (state.viewMode !== "3d") { return; }
      ev.preventDefault();
      const c = state.cam3;
      if (c.fly) {
        c.speed = clamp(c.speed * Math.exp(-ev.deltaY * 0.001), 25, 5000);
        els.flySpeedPill.textContent = Math.round(c.speed) + " u/s";
      } else {
        c.dist = clamp(c.dist * Math.exp(ev.deltaY * 0.001), 35, 25000);
        requestRender3D();
      }
    }, { passive: false });

    // 2D Canvas Mouse Controls
    els.canvas.addEventListener("mousedown", function (ev) {
      if (state.viewMode !== "2d" || ev.button !== 0) { return; }
      state.dragging = true;
      state.dragMoved = false;
      state.dragStart = { x: ev.clientX, y: ev.clientY, cx: state.cam.cx, cy: state.cam.cy };
      els.canvasStage.classList.add("dragging");
    });

    els.canvas.addEventListener("wheel", function (ev) {
      if (state.viewMode !== "2d") { return; }
      ev.preventDefault();
      if (!state.preview) { return; }
      const rect = els.canvasStage.getBoundingClientRect();
      const sx = ev.clientX - rect.left;
      const sy = ev.clientY - rect.top;
      const before = screenToWorld(sx, sy, rect.width, rect.height);
      const factor = ev.deltaY < 0 ? 1.18 : 1 / 1.18;
      state.cam.scale = clamp(state.cam.scale * factor, 0.03, 4.5);
      const after = screenToWorld(sx, sy, rect.width, rect.height);
      state.cam.cx += before.x - after.x;
      state.cam.cy += before.y - after.y;
      render2D();
    }, { passive: false });

    els.coordReadout.addEventListener("click", function () {
      if (state.preview) {
        copyCursorCoords(null);
      }
    });

    els.btnSwitchSource.addEventListener("click", async function () {
      const target = els.btnSwitchSource.dataset.targetSource;
      if (!state.activeMap || !target) { return; }
      const a = api();
      if (!a || !a.set_map_source) { return; }
      const res = await a.set_map_source(state.activeMap, target);
      if (!res || !res.ok) {
        showToast((res && res.error) || "Failed to switch nav source.", "err");
        return;
      }
      state.activeMap = res.map;
      state.preview = res.preview;
      state.readiness = res.readiness;
      state.overrides = res.overrides || { disabled_links: [], extra_foliage_keywords: [], extra_seed_points: [] };
      state.meta = res.meta || {};
      state.hoverLink = null;
      state.hoverVantage = null;
      rebuild3DScene();
      renderZControls();
      renderInspector();
      renderActiveViewport();
      showToast("Switched view to " + (els.sourceBadgeText.textContent || target) + ".", "info");
    });

    els.btnDiscardStaleCache.addEventListener("click", function () {
      if (!state.activeMap) { return; }
      openCacheModal();
    });

    function run3DHoverAt(sx, sy) {
      if (state.viewMode !== "3d" || !state.preview) { return; }
      const hitLk = findLinkAt3D(sx, sy);
      const hitVn = hitLk ? null : findVantageAt3D(sx, sy);
      const lkChanged = (hitLk ? hitLk.id : -1) !== (state.hoverLink ? state.hoverLink.id : -1);
      const vnChanged = (hitVn ? hitVn.id : -1) !== (state.hoverVantage ? state.hoverVantage.id : -1);
      state.hoverLink = hitLk;
      state.hoverVantage = hitVn;
      if (lkChanged) { rebuild3DLinks(); }
      if (vnChanged) { rebuild3DScene(); }
      if (lkChanged || vnChanged) { requestRender3D(); }
      updateTooltip(sx, sy, hitLk, hitVn);
      if (hitLk) {
        const s = linkStart(hitLk);
        state.cursorWorld = { x: s[0], y: s[1], z: s[2], areaIdx: -1 };
        setCoordReadout(formatCoordLabel(s, -1));
      } else if (hitVn) {
        state.cursorWorld = { x: hitVn.pos[0], y: hitVn.pos[1], z: hitVn.pos[2], areaIdx: -1 };
        setCoordReadout(formatCoordLabel(hitVn.pos, -1));
      } else {
        const hit = raycastHover3D(sx, sy);
        if (hit && hit.pt) {
          state.cursorWorld = { x: hit.pt[0], y: hit.pt[1], z: hit.pt[2], areaIdx: hit.areaIdx };
          setCoordReadout(formatCoordLabel(hit.pt, hit.areaIdx));
        } else {
          const c = state.cam3;
          setCoordReadout("X: " + Math.round(c.tx) + "  Y: " + Math.round(c.ty) + "  Z: " + Math.round(c.tz));
        }
      }
    }

    function schedule3DHover(sx, sy) {
      const h = state.hover3d;
      h.sx = sx;
      h.sy = sy;
      h.pending = true;
      if (h.raf) { return; }
      h.raf = requestAnimationFrame(function (now) {
        h.raf = 0;
        if (!h.pending) { return; }
        if (now - h.lastTs < 28) {
          h.raf = requestAnimationFrame(function (now2) {
            h.raf = 0;
            if (!h.pending) { return; }
            h.pending = false;
            h.lastTs = now2;
            run3DHoverAt(h.sx, h.sy);
          });
          return;
        }
        h.pending = false;
        h.lastTs = now;
        run3DHoverAt(h.sx, h.sy);
      });
    }

    // Shared window mousemove & mouseup
    window.addEventListener("mousemove", function (ev) {
      const rect = els.canvasStage.getBoundingClientRect();
      const sx = ev.clientX - rect.left;
      const sy = ev.clientY - rect.top;

      if (state.viewMode === "3d") {
        const c = state.cam3;
        if (c.dragMode) {
          const dx = ev.clientX - c.dragX;
          const dy = ev.clientY - c.dragY;
          c.dragX = ev.clientX;
          c.dragY = ev.clientY;
          if (Math.hypot(ev.clientX - c.downX, ev.clientY - c.downY) > 4) {
            c.moved = true;
          }
          if (c.dragMode === "fly") {
            const e = cam3Eye();
            c.yaw -= dx * 0.0038;
            c.pitch = clamp(c.pitch + dy * 0.0038, -1.50, 1.50);
            cam3SetEye(e, c.dist);
          } else if (c.dragMode === "pan") {
            const s = c.dist * 0.0014;
            const rx = -Math.sin(c.yaw), ry = Math.cos(c.yaw);
            const fx = -Math.cos(c.yaw), fy = -Math.sin(c.yaw);
            c.tx -= rx * dx * s;
            c.ty -= ry * dx * s;
            c.tx += fx * dy * s;
            c.ty += fy * dy * s;
          } else {
            c.yaw -= dx * 0.0052;
            c.pitch = clamp(c.pitch + dy * 0.0052, -1.48, 1.52);
          }
          requestRender3D();
          return;
        }
        if (ev.target === els.canvas3D && sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height && state.preview) {
          schedule3DHover(sx, sy);
        }
        return;
      }

      // 2D mousemove
      if (state.dragging) {
        const dx = ev.clientX - state.dragStart.x;
        const dy = ev.clientY - state.dragStart.y;
        if (Math.hypot(dx, dy) > 4) {
          state.dragMoved = true;
        }
        state.cam.cx = state.dragStart.cx - dx / state.cam.scale;
        state.cam.cy = state.dragStart.cy + dy / state.cam.scale;
        render2D();
        return;
      }
      if (ev.target === els.canvas && sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height && state.preview) {
        const wpt = screenToWorld(sx, sy, rect.width, rect.height);
        const b = (state.preview && state.preview.bounds) || { zmin: 0, zmax: 0 };
        const zVal = state.allFloors ? (Number(b.zmin || 0) + Number(b.zmax || 0)) * 0.5 : state.sliceZ;
        state.cursorWorld = { x: wpt.x, y: wpt.y, z: zVal, areaIdx: -1 };
        const zDisp = state.allFloors ? "--" : String(Math.round(state.sliceZ));
        setCoordReadout("X: " + Math.round(wpt.x) + "  Y: " + Math.round(wpt.y) + "  Z: " + zDisp);
        const hit = findLinkAt2D(sx, sy);
        const changed = (hit ? hit.id : -1) !== (state.hoverLink ? state.hoverLink.id : -1);
        state.hoverLink = hit;
        updateTooltip(sx, sy, hit, null);
        if (changed) {
          render2D();
        }
      }
    });

    window.addEventListener("mouseup", function (ev) {
      if (state.viewMode === "3d" && state.cam3.dragMode) {
        const wasMoved = state.cam3.moved;
        const wasLeft = ev.button === 0;
        state.cam3.dragMode = null;
        els.canvasStage.classList.remove("dragging");
        if (!wasMoved && wasLeft && state.preview) {
          const rect = els.canvasStage.getBoundingClientRect();
          const sx = ev.clientX - rect.left;
          const sy = ev.clientY - rect.top;
          if (sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height) {
            if (ev.altKey) {
              const hit = raycastHover3D(sx, sy);
              if (hit && hit.pt) {
                copyCursorCoords(hit.pt);
              }
            } else if (ev.shiftKey) {
              const hitPt = raycastWorldPoint(sx, sy);
              if (hitPt) {
                addSeedPoint(hitPt[0], hitPt[1], hitPt[2]);
              }
            } else {
              const hitLk = findLinkAt3D(sx, sy);
              if (hitLk) {
                toggleDisabledLink(hitLk.id);
              }
            }
          }
        }
        return;
      }

      if (!state.dragging) {
        return;
      }
      state.dragging = false;
      els.canvasStage.classList.remove("dragging");
      if (!state.dragMoved && state.preview) {
        const rect = els.canvasStage.getBoundingClientRect();
        const sx = ev.clientX - rect.left;
        const sy = ev.clientY - rect.top;
        if (sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height) {
          if (ev.altKey) {
            const wpt = screenToWorld(sx, sy, rect.width, rect.height);
            const z = state.allFloors
              ? Math.round(((state.preview.bounds.zmin || 0) + (state.preview.bounds.zmax || 0)) * 0.5)
              : state.sliceZ;
            copyCursorCoords([wpt.x, wpt.y, z]);
          } else if (ev.shiftKey) {
            const wpt = screenToWorld(sx, sy, rect.width, rect.height);
            const z = state.allFloors
              ? Math.round(((state.preview.bounds.zmin || 0) + (state.preview.bounds.zmax || 0)) * 0.5)
              : state.sliceZ;
            addSeedPoint(wpt.x, wpt.y, z);
          } else {
            const hit = findLinkAt2D(sx, sy);
            if (hit) {
              toggleDisabledLink(hit.id);
            }
          }
        }
      }
    });

    // Override actions
    els.btnRepackLinks.addEventListener("click", function () { runRepack("Repacked links"); });
    els.btnClearLinks.addEventListener("click", async function () {
      if (isReadOnly()) { return; }
      state.overrides.disabled_links = [];
      rebuild3DLinks();
      renderInspector();
      renderActiveViewport();
      if (state.meta && state.meta.has_repack_cache) {
        await runRepack("Re-enabled all links");
      } else {
        await api().save_overrides(state.activeMap, state.overrides, false);
      }
    });
    els.btnAddFoliage.addEventListener("click", addFoliageKeyword);
    els.inputFoliage.addEventListener("keydown", function (ev) {
      if (ev.key === "Enter") {
        addFoliageKeyword();
      }
    });
    els.btnRepackFoliage.addEventListener("click", function () { runRepack("Repacked foliage"); });

    els.btnAddSeed.addEventListener("click", function () {
      const x = parseFloat(els.seedX.value);
      const y = parseFloat(els.seedY.value);
      const z = parseFloat(els.seedZ.value);
      if (isNaN(x) || isNaN(y) || isNaN(z)) {
        showToast("Enter valid X, Y, and Z numbers for the seed point.", "warn");
        return;
      }
      els.seedX.value = "";
      els.seedY.value = "";
      els.seedZ.value = "";
      addSeedPoint(x, y, z);
    });

    // Bake buttons & error banner controls
    els.btnBakeMap.addEventListener("click", startBake);
    els.btnBakeAllUnbaked.addEventListener("click", startBatchBake);
    els.btnBakeFromOverlay.addEventListener("click", startBake);
    els.btnRebakeSeeds.addEventListener("click", startBake);
    els.btnCancelBake.addEventListener("click", async function () {
      await api().cancel_bake();
    });
    els.btnToggleErrorLog.addEventListener("click", function () {
      const isHidden = els.errorBannerLog.classList.contains("hidden");
      els.errorBannerLog.classList.toggle("hidden", !isHidden);
      if (els.errorBannerPath.textContent) {
        els.errorBannerPath.classList.toggle("hidden", !isHidden);
      }
      els.btnToggleErrorLog.textContent = isHidden ? "Hide Log" : "Show Log";
    });
    els.btnDismissError.addEventListener("click", async function () {
      hideErrorBanner();
      if (state.activeMap && state.meta && state.meta.last_error) {
        await api().clear_map_error(state.activeMap);
        state.meta.last_error = "";
        state.meta.last_error_path = "";
        await refreshAll(true);
      }
    });

    // Save / Export / Clean
    els.btnSaveMap.addEventListener("click", async function () {
      if (!state.activeMap || isReadOnly()) { return; }
      const res = await api().save_to_map_folder(state.activeMap);
      if (res && res.ok) {
        showToast("Saved 6 validated files to " + res.out_dir, "ok");
        await refreshAll(true);
        await selectMap(state.activeMap);
      } else {
        showToast((res && res.error) || "Save failed.", "err");
      }
    });

    els.btnExportZip.addEventListener("click", async function () {
      if (!state.activeMap || isReadOnly()) { return; }
      const res = await api().export_zip(state.activeMap);
      if (!res || !res.ok) {
        showToast((res && res.error) || "Export failed.", "err");
      } else if (!res.cancelled) {
        showToast("Exported ZIP (" + Math.round(res.size_bytes / 1024) + " KB) to " + res.zip_path, "ok");
      }
    });

    function closeCacheModal() {
      els.cacheModal.classList.add("hidden");
    }

    async function openCacheModal() {
      const a = api();
      if (a && a.get_settings) {
        try {
          const st = await a.get_settings();
          if (st && st.ok) {
            state.settings = st;
            renderSettingsBadges();
          }
        } catch (_err) {
          // Keep cached settings if refresh fails
        }
      }
      const s = state.settings || {};
      const mapCount = Number(s.cache_map_count || 0);
      const cacheMb = s.cache_size_mb != null ? s.cache_size_mb : 0;
      const baking = Boolean(state.baking || state.bakePollId);
      const hasMap = Boolean(state.activeMap);
      const meta = state.meta || {};
      const hasMapCache = Boolean(hasMap && meta.has_work_cache);
      const mapMb = meta.work_cache_mb != null ? meta.work_cache_mb : 0;

      els.cacheWorkRootPath.textContent = s.work_root || "(unknown work folder)";
      els.cacheAllStats.textContent = mapCount + (mapCount === 1 ? " local map folder" : " local map folders")
        + " (" + cacheMb + " MB total)";
      els.cacheAllWarn.textContent =
        "Warning: Clearing all cache permanently deletes the entire work folder below and wipes ALL "
        + (mapCount > 0 ? (mapCount + " maps' ") : "maps' ")
        + "local work folders (local bakes, repack caches, preview meshes, and any unsaved link, foliage, or seed edits).";

      if (!hasMap) {
        els.cacheActiveInfo.textContent = "No map selected. Pick a map to clear a single map's work folder.";
        els.cacheActiveWarn.classList.add("hidden");
        els.btnClearMapCache.textContent = "Clear This Map Only";
        els.btnClearMapCache.disabled = true;
      } else if (!hasMapCache) {
        els.cacheActiveInfo.textContent = mapLabel(state.activeMap) + " has no local work cache to clear.";
        els.cacheActiveWarn.classList.add("hidden");
        els.btnClearMapCache.textContent = "Clear " + state.activeMap + " Only";
        els.btnClearMapCache.disabled = true;
      } else {
        els.cacheActiveInfo.textContent =
          mapLabel(state.activeMap) + " (" + mapMb
          + " MB): permanently deletes this map's local work folder (local bake, repack cache, preview mesh, and local overrides). Sibling maps stay untouched.";
        const ov = state.overrides || {};
        const nLinks = (ov.disabled_links || []).length;
        const nFol = (ov.extra_foliage_keywords || []).length;
        const nSeeds = (ov.extra_seed_points || []).length;
        const ovParts = [];
        if (nLinks > 0) { ovParts.push(nLinks + (nLinks === 1 ? " disabled link" : " disabled links")); }
        if (nFol > 0) { ovParts.push(nFol + (nFol === 1 ? " foliage keyword" : " foliage keywords")); }
        if (nSeeds > 0) { ovParts.push(nSeeds + (nSeeds === 1 ? " extra seed" : " extra seeds")); }
        const unsavedBake = Boolean(meta.has_all_shipping_work && !meta.saved_to_map);
        const hasUnsaved = Boolean(meta.unsaved_changes || unsavedBake || (!meta.saved_to_map && ovParts.length > 0));
        if (hasUnsaved) {
          const detail = ovParts.length > 0 ? (" (" + ovParts.join(", ") + ")") : "";
          els.cacheActiveWarn.textContent =
            "Unsaved work on " + mapLabel(state.activeMap) + detail
            + ": local bake or edits have not been saved to usermaps yet and will be permanently lost if you clear this map's cache. Click Save to Map Folder first to keep them.";
          els.cacheActiveWarn.classList.remove("hidden");
        } else {
          els.cacheActiveWarn.classList.add("hidden");
        }
        els.btnClearMapCache.textContent = "Clear " + state.activeMap + " Only (" + mapMb + " MB)";
        els.btnClearMapCache.disabled = baking;
      }

      els.btnClearAllCache.textContent = mapCount > 0
        ? ("Wipe All " + mapCount + " Maps (" + cacheMb + " MB)")
        : "Wipe All Maps' Cache";
      els.btnClearAllCache.disabled = baking;
      els.cacheBakeWarn.classList.toggle("hidden", !baking);
      els.cacheModal.classList.remove("hidden");
    }

    els.btnCleanCache.addEventListener("click", function () {
      openCacheModal();
    });

    els.btnCloseCache.addEventListener("click", closeCacheModal);
    els.btnCancelCache.addEventListener("click", closeCacheModal);

    els.btnClearMapCache.addEventListener("click", async function () {
      if (!state.activeMap) { return; }
      const targetMap = state.activeMap;
      const label = mapLabel(targetMap);
      els.btnClearMapCache.disabled = true;
      els.btnClearAllCache.disabled = true;
      const res = await api().clear_map_cache(targetMap);
      closeCacheModal();
      if (res && res.ok) {
        showToast("Cleared local cache for " + label + " (" + res.freed_mb + " MB freed).", "ok");
        state.mesh3d = null;
        state.propsMesh3d = null;
        uploadGrayboxMesh(null);
        uploadPropsMesh(null);
        await refreshAll(true);
        const stillListed = state.maps.some(function (m) { return m.map === targetMap; });
        if (stillListed) {
          await selectMap(targetMap);
        } else {
          state.activeMap = null;
          state.preview = null;
          state.readiness = null;
          state.meta = null;
          rebuild3DScene();
          renderInspector();
          renderActiveViewport();
        }
      } else {
        showToast((res && res.error) || "Clear map cache failed.", "err");
      }
    });

    els.btnClearAllCache.addEventListener("click", async function () {
      els.btnClearMapCache.disabled = true;
      els.btnClearAllCache.disabled = true;
      const res = await api().clear_temp_cache();
      closeCacheModal();
      if (res && res.ok) {
        const n = res.cleared_maps != null ? res.cleared_maps : 0;
        const msg = n > 0
          ? ("Cleared temp cache for all " + n + " map(s) (" + res.freed_mb + " MB freed).")
          : ("Cleared temp cache (" + res.freed_mb + " MB freed).");
        showToast(msg, "ok");
        state.activeMap = null;
        state.preview = null;
        state.readiness = null;
        state.meta = null;
        state.mesh3d = null;
        state.propsMesh3d = null;
        uploadGrayboxMesh(null);
        uploadPropsMesh(null);
        rebuild3DScene();
        await refreshAll(false);
        renderInspector();
        renderActiveViewport();
      } else {
        showToast((res && res.error) || "Clear cache failed.", "err");
      }
    });

    // Settings modal
    els.btnSettings.addEventListener("click", function () {
      const s = state.settings || {};
      els.setPlutDir.value = s.plutonium_dir || "";
      els.setGameDir.value = s.game_dir || "";
      els.setWorkRoot.value = s.base_work_root || s.work_root || "";
      els.hintPlutDir.textContent = s.plutonium_ok ? "Detected OK" : (s.plutonium_error || "");
      els.hintGameDir.textContent = s.game_ok ? "Detected OK" : (s.game_error || "");
      refreshUpdateStatus().then(function (u) {
        if (u) {
          els.chkAutoUpdate.checked = Boolean(u.auto_check);
          els.txtInstalledVer.textContent = "Installed: BWR Map Studio v" + (u.installed_version || "1.0.0") + " (" + (u.install_mode || "source") + ")";
          els.hintUpdateStatus.textContent = u.available
            ? ("Update v" + u.latest_version + " available")
            : (u.state === "up_to_date" ? "Up to date" : (u.error || ""));
        }
      });
      els.settingsModal.classList.remove("hidden");
    });

    function closeSettings() {
      els.settingsModal.classList.add("hidden");
    }
    els.btnCloseSettings.addEventListener("click", closeSettings);
    els.btnCancelSettings.addEventListener("click", closeSettings);

    els.chkAutoUpdate.addEventListener("change", async function () {
      const a = api();
      if (!a || !a.update_updater_settings) { return; }
      const u = await a.update_updater_settings(Boolean(els.chkAutoUpdate.checked), null);
      paintUpdateStatus(u);
      showToast(els.chkAutoUpdate.checked ? "Automatic update checks enabled." : "Automatic update checks turned off.", "info");
    });

    els.btnCheckUpdatesNow.addEventListener("click", async function () {
      const a = api();
      if (!a || !a.check_for_updates) { return; }
      els.btnCheckUpdatesNow.disabled = true;
      els.hintUpdateStatus.textContent = "Checking GitHub Releases...";
      try {
        const u = await a.check_for_updates();
        paintUpdateStatus(u);
        if (u && u.available) {
          els.hintUpdateStatus.textContent = "Update v" + u.latest_version + " available";
          closeSettings();
          openUpdateModal(u);
        } else if (u && u.error) {
          els.hintUpdateStatus.textContent = u.error;
        } else {
          els.hintUpdateStatus.textContent = "You are on the latest version (v" + ((u && u.installed_version) || "1.0.0") + ").";
        }
      } finally {
        els.btnCheckUpdatesNow.disabled = false;
      }
    });

    // Update confirmation modal bindings
    let updatePollId = null;
    function stopUpdatePoll() {
      if (updatePollId !== null) {
        clearInterval(updatePollId);
        updatePollId = null;
      }
    }
    function closeUpdateModal() {
      stopUpdatePoll();
      els.updateModal.classList.add("hidden");
    }
    els.btnCloseUpdate.addEventListener("click", closeUpdateModal);
    els.btnUpdateNotNow.addEventListener("click", closeUpdateModal);

    els.btnUpdateAvailable.addEventListener("click", async function () {
      const u = await refreshUpdateStatus();
      if (u && u.available) {
        openUpdateModal(u);
      }
    });

    els.updateUrlLink.addEventListener("click", function (ev) {
      ev.preventDefault();
      const url = els.updateUrlLink.textContent || "";
      const a = api();
      if (url && a && a.open_external_url) {
        a.open_external_url(url);
      }
    });

    els.btnUpdateSkip.addEventListener("click", async function () {
      const a = api();
      const ver = (state.update && state.update.latest_version) || "";
      if (a && a.update_updater_settings) {
        const u = await a.update_updater_settings(null, ver);
        paintUpdateStatus(u);
      }
      closeUpdateModal();
      if (ver) {
        showToast("Skipped update v" + ver + ".", "info");
      }
    });

    els.btnUpdateDisable.addEventListener("click", async function () {
      const a = api();
      if (a && a.update_updater_settings) {
        const u = await a.update_updater_settings(false, null);
        paintUpdateStatus(u);
      }
      closeUpdateModal();
      showToast("Automatic update checks turned off. You can re-enable them in Folders/Settings.", "info");
    });

    els.btnUpdateApply.addEventListener("click", async function () {
      const a = api();
      if (!a || !a.download_and_apply_update) { return; }
      if (state.baking) {
        els.updateBakeWarn.classList.remove("hidden");
        showToast("Finish or cancel the active bake before installing an update.", "err");
        return;
      }
      paintUpdateModal(Object.assign({}, state.update || {}, {
        state: "downloading", busy: true, percent: 0, error: "",
      }));
      stopUpdatePoll();
      updatePollId = setInterval(async function () {
        try {
          const cur = await a.get_update_status();
          paintUpdateStatus(cur);
          if (!els.updateModal.classList.contains("hidden")) {
            paintUpdateModal(cur);
          }
        } catch (_err) {
          // ignore transient poll errors while exiting
        }
      }, 250);
      try {
        const res = await a.download_and_apply_update();
        stopUpdatePoll();
        const st = (res && res.status) ? res.status : await refreshUpdateStatus();
        if (st) {
          paintUpdateStatus(st);
          paintUpdateModal(st);
        }
        if (res && !res.ok && res.error) {
          els.updateProgressWrap.classList.remove("hidden");
          els.updateErrorText.textContent = res.error;
          els.updateErrorText.classList.remove("hidden");
          showToast(res.error, "err");
        } else if (res && res.portable) {
          showToast("Verified portable ZIP saved to Downloads.", "ok");
        }
      } catch (err) {
        stopUpdatePoll();
        showToast("Update failed: " + String(err), "err");
      }
    });

    els.btnPickPlut.addEventListener("click", async function () {
      const r = await api().pick_folder("plutonium_dir");
      if (r && r.ok && !r.cancelled) {
        els.setPlutDir.value = r.path;
      }
    });
    els.btnPickGame.addEventListener("click", async function () {
      const r = await api().pick_folder("game_dir");
      if (r && r.ok && !r.cancelled) {
        els.setGameDir.value = r.path;
      }
    });
    els.btnPickWork.addEventListener("click", async function () {
      const r = await api().pick_folder("work_root");
      if (r && r.ok && !r.cancelled) {
        els.setWorkRoot.value = r.path;
      }
    });
    els.btnSaveSettings.addEventListener("click", async function () {
      await api().save_settings(els.setPlutDir.value, els.setGameDir.value, els.setWorkRoot.value);
      closeSettings();
      showToast("Saved folder settings.", "ok");
      await refreshAll(false);
    });
  }

  function formatUpdateMB(bytes) {
    const n = Number(bytes || 0);
    if (!isFinite(n) || n <= 0) { return ""; }
    if (n >= 1024 * 1024) { return (n / (1024 * 1024)).toFixed(1) + " MB"; }
    return Math.max(1, Math.round(n / 1024)) + " KB";
  }

  function paintUpdateStatus(u) {
    state.update = u || null;
    if (u && u.installed_version && els.brandVer) {
      els.brandVer.textContent = "v" + String(u.installed_version).replace(/^[vV]/, "");
      document.title = "BWR Map Studio " + els.brandVer.textContent;
    }
    if (!els.btnUpdateAvailable) { return; }
    if (u && u.available && u.latest_version) {
      els.btnUpdateAvailable.textContent = "Update v" + u.latest_version + " available";
      els.btnUpdateAvailable.classList.remove("hidden");
    } else {
      els.btnUpdateAvailable.classList.add("hidden");
    }
  }

  async function refreshUpdateStatus() {
    const a = api();
    if (!a || !a.get_update_status) { return null; }
    try {
      const u = await a.get_update_status();
      paintUpdateStatus(u);
      return u;
    } catch (_err) {
      return null;
    }
  }

  function paintUpdateModal(u) {
    if (!u) { return; }
    const ver = u.latest_version || "";
    const sz = formatUpdateMB(u.size_bytes);
    const verb = u.install_mode === "portable" ? "download the portable ZIP for" : "download and install";
    els.updateModalTitle.textContent = ver ? ("Update v" + ver + " Available") : "Update Available";
    els.updateLeadText.textContent =
      "Do you want to " + verb + " BWR Map Studio v" + ver
      + (sz ? (" (" + sz + ")") : "") + " from GitHub?";
    els.updateUrlLink.textContent = u.download_url || u.release_url || "";

    if (u.summary) {
      els.updateSummaryText.textContent = u.summary;
      els.updateSummaryText.classList.remove("hidden");
    } else {
      els.updateSummaryText.classList.add("hidden");
    }

    els.updateBakeWarn.classList.toggle("hidden", !state.baking);
    if (u.loop_warning) {
      els.updateLoopWarn.textContent = u.loop_warning;
      els.updateLoopWarn.classList.remove("hidden");
    } else {
      els.updateLoopWarn.classList.add("hidden");
    }

    const busy = Boolean(u.busy || u.state === "downloading" || u.state === "launching");
    els.btnUpdateApply.disabled = busy || Boolean(state.baking) || u.state === "portable_ready";
    els.btnUpdateSkip.disabled = busy;
    els.btnUpdateDisable.disabled = busy;
    els.btnUpdateNotNow.disabled = u.state === "launching";

    if (u.state === "downloading") {
      els.updateProgressWrap.classList.remove("hidden");
      els.updateProgressMsg.textContent = "Downloading " + (u.filename || "update") + "...";
      els.updateProgressPct.textContent = String(u.percent || 0) + "%";
      els.updateProgressFill.style.width = String(u.percent || 0) + "%";
      els.updateErrorText.classList.add("hidden");
    } else if (u.state === "launching") {
      els.updateProgressWrap.classList.remove("hidden");
      els.updateProgressMsg.textContent = "Verified. Launching installer and closing Map Studio...";
      els.updateProgressPct.textContent = "100%";
      els.updateProgressFill.style.width = "100%";
      els.updateErrorText.classList.add("hidden");
    } else if (u.state === "portable_ready") {
      els.updateProgressWrap.classList.remove("hidden");
      els.updateProgressMsg.textContent = "Verified ZIP saved to " + (u.portable_path || "Downloads") + " (revealed in Explorer).";
      els.updateProgressPct.textContent = "100%";
      els.updateProgressFill.style.width = "100%";
      els.updateErrorText.classList.add("hidden");
    } else if (u.error) {
      els.updateProgressWrap.classList.remove("hidden");
      els.updateProgressMsg.textContent = "Update did not complete";
      els.updateProgressPct.textContent = "";
      els.updateProgressFill.style.width = "0%";
      els.updateErrorText.textContent = u.error;
      els.updateErrorText.classList.remove("hidden");
    } else {
      els.updateProgressWrap.classList.add("hidden");
      els.updateErrorText.classList.add("hidden");
    }
  }

  function openUpdateModal(u) {
    paintUpdateModal(u || state.update);
    els.updateModal.classList.remove("hidden");
  }

  function cacheElements() {
    [
      "winTitleDrag", "btnWinMin", "btnWinMax", "btnWinClose", "winResizeGrip",
      "brandVer", "activeMapTitle", "pillGameStatus", "pillDisk", "pillCache",
      "btnSettings", "btnCleanCache", "btnSaveMap", "btnExportZip", "btnUpdateAvailable",
      "wrapSelGame", "sepSelGame", "selGame", "rowLayWater", "rowLayTanks", "legWater", "legTank", "lblGameDir",
      "mapSearch", "btnRefreshMaps", "mapList", "btnBakeMap", "btnBakeAllUnbaked",
      "btnView3D", "btnView2D", "btnFlyToggle", "flySpeedPill", "btnToggleLayers", "selColorMode",
      "errorBanner", "errorBannerTitle", "errorBannerMsg", "errorBannerPath",
      "errorBannerLog", "btnToggleErrorLog", "btnDismissError",
      "coordReadout", "btnZoomOut", "btnZoomIn", "btnResetView",
      "canvasStage", "readonlyBadge", "sourceDot", "sourceBadgeText", "btnSwitchSource", "btnDiscardStaleCache",
      "overlayDrawer", "legendBar", "hintBar", "canvasTooltip",
      "cntAreas", "cntCrouch", "cntWater", "cntTanks", "cntMesh", "cntViewblockers", "cntLinks", "cntLkDrop", "cntLkPane", "cntLkMantle",
      "cntLkLadder", "cntLkJump", "cntLkDisabled", "cntVantages", "cntZones",
      "cntSky", "cntFoliage", "cntSpawns", "cntSeeds",
      "unbakedOverlay", "unbakedTitle", "unbakedDesc",
      "btnBakeFromOverlay", "bakeOverlay", "bakeTitle", "bakeTimer",
      "bakeStageBadge", "bakeStage", "bakePctText", "bakeProgressFill", "bakeLog", "btnCancelBake",
      "chkAllFloors", "allFloorsLabel", "zPresets", "zSliderLabel", "zValText", "zSlider",
      "zBandGroup", "zBandText", "zBandSlider",
      "badgeReady", "statSpawns", "statAreas", "statLinks", "statZonesObbs",
      "statMetaStrip", "warnList", "chkAutoRepack", "linkOverrideDesc", "disabledLinksList",
      "btnRepackLinks", "btnClearLinks", "badgeObbs", "inputFoliage",
      "btnAddFoliage", "foliageList", "btnRepackFoliage", "badgeRebake",
      "seedX", "seedY", "seedZ", "btnAddSeed", "seedsList", "btnRebakeSeeds",
      "settingsModal", "btnCloseSettings", "btnCancelSettings", "btnSaveSettings",
      "setPlutDir", "setGameDir", "setWorkRoot", "hintPlutDir", "hintGameDir",
      "btnPickPlut", "btnPickGame", "btnPickWork",
      "chkAutoUpdate", "txtInstalledVer", "btnCheckUpdatesNow", "hintUpdateStatus",
      "updateModal", "btnCloseUpdate", "updateModalTitle", "updateLeadText",
      "updateUrlLink", "updateSummaryText", "updateBakeWarn", "updateLoopWarn",
      "updateProgressWrap", "updateProgressMsg", "updateProgressPct", "updateProgressFill",
      "updateErrorText", "btnUpdateDisable", "btnUpdateSkip", "btnUpdateNotNow", "btnUpdateApply",
      "cacheModal", "btnCloseCache", "btnCancelCache", "cacheActiveBox", "cacheActiveInfo",
      "cacheActiveWarn", "cacheAllWarn", "cacheAllStats", "cacheWorkRootPath", "cacheBakeWarn",
      "btnClearMapCache", "btnClearAllCache",
      "toastStack",
    ].forEach(function (id) {
      els[id] = $(id);
    });
    els.canvas = $("mapCanvas");
    els.canvas3D = $("mapCanvas3D");
    els.canvasHud = $("mapCanvasHud");
  }

  function boot() {
    cacheElements();
    initWebGL2();
    bindEvents();
    updateModeUI();
    resizeViewports();
    window.__bwrRenderStats = function () {
      return {
        frames3d: state.renderFrames3d,
        rafActive: state.rafId != null,
        dirty3d: state.dirty3d,
        hidden: Boolean(document.hidden),
      };
    };
    function onApiReady() {
      refreshAll(false);
      refreshUpdateStatus();
      setTimeout(function () { refreshUpdateStatus(); }, 3200);
    }
    if (api()) {
      onApiReady();
    } else {
      window.addEventListener("pywebviewready", onApiReady);
    }
  }

  window.addEventListener("DOMContentLoaded", boot);
})();
