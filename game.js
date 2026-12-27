/* ============================================================
   YARD TRUCK DRIVER — Top-down 2D tractor-trailer simulator
   Implements the kinematics spec in info.txt:
   - European standard semi (16.5 m combined, 2.55 m wide)
   - Bicycle-model tractor + passively-pulled trailer (off-tracking)
   - Heavy linear steering: 45° lock, 22.5°/s, dry steering allowed
   - Articulation angle capped at 85° (physical hard stop),
     jackknife warnings while reversing (counter-steer to recover)
   ============================================================ */
"use strict";

// ---------- Canvas ----------
const canvas = document.getElementById("game");
const ctx = canvas.getContext("2d");

// ---------- Responsive sizing / phone fullscreen ----------
// The game is DESIGNED at a fixed logical resolution (1200 x 680 px; the
// world fills it exactly: 60 m * 20 px/m = 1200, 34 m * 20 = 680). All
// drawing below uses LOGICAL_W/LOGICAL_H coordinates.
// On touch devices (phones/tablets) the canvas backing store is resized to
// the real screen pixels and `view` maps the logical rectangle onto it,
// letterboxed and centered — so everything scales to the screen size.
// On desktop the canvas stays 1200x680 and view is the identity transform.
const LOGICAL_W = canvas.width;
const LOGICAL_H = canvas.height;
const IS_TOUCH = (window.matchMedia && matchMedia("(pointer: coarse)").matches) || "ontouchstart" in window;
const view = { scale: 1, ox: 0, oy: 0 };   // logical -> physical canvas mapping

// Visible viewport size. visualViewport excludes browser chrome (Safari toolbars);
// innerWidth/innerHeight on iOS include the area hidden behind them.
function viewportMetrics() {
  const vv = window.visualViewport;
  return { w: (vv && vv.width) || window.innerWidth,
           h: (vv && vv.height) || window.innerHeight };
}

function resizeCanvas() {
  if (!IS_TOUCH) { view.scale = 1; view.ox = 0; view.oy = 0; return; }
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const m = viewportMetrics();
  canvas.width  = Math.round(m.w * dpr);
  canvas.height = Math.round(m.h * dpr);
  // explicit CSS px so the canvas matches the VISIBLE area exactly
  // (overrides any 100vw/100vh stylesheet sizing, which overshoots on iOS)
  canvas.style.width  = Math.round(m.w) + "px";
  canvas.style.height = Math.round(m.h) + "px";
  view.scale = Math.min(canvas.width / LOGICAL_W, canvas.height / LOGICAL_H);
  view.ox = (canvas.width  - LOGICAL_W * view.scale) / 2;
  view.oy = (canvas.height - LOGICAL_H * view.scale) / 2;
}

const IS_IOS = /iPad|iPhone|iPod/.test(navigator.userAgent) ||
               (navigator.platform === "MacIntel" && navigator.maxTouchPoints > 1);
let fsHintShown = false;
function fsHint() {
  // full screen is genuinely unavailable — explain the real workaround once
  if (fsHintShown) return;
  fsHintShown = true;
  const h = document.getElementById("fsHint");
  if (!h) return;
  h.textContent = IS_IOS
    ? "Safari cannot go fullscreen. Tap the Share button → “Add to Home Screen”, then open the game from the home-screen icon — it will fill the screen."
    : "The browser blocked full screen. Try opening this page from the device menu, or rotate to landscape.";
  h.style.display = "block";
  setTimeout(() => { h.style.display = "none"; }, 8000);
}

function goFullscreen() {
  document.body.classList.add("fs");
  const el = document.documentElement;
  const rf = el.requestFullscreen || el.webkitRequestFullscreen || el.msRequestFullscreen;
  try {
    const p = rf && rf.call(el, { navigationUI: "hide" });
    if (p && p.then) p.then(lockLandscape, fsHint);
    else if (!rf) fsHint();          // no Fullscreen API at all (iPhone Safari)
    else lockLandscape();
  } catch (e) { fsHint(); }
  setTimeout(resizeCanvas, 120);
}
function lockLandscape() {
  try {
    if (screen.orientation && screen.orientation.lock)
      screen.orientation.lock("landscape").catch(() => {});
  } catch (e) { /* not supported — game still runs in whatever orientation */ }
}
if (IS_TOUCH) {
  // browsers require a user gesture for fullscreen: first tap triggers it
  window.addEventListener("pointerdown", () => goFullscreen(), { once: true });
  window.addEventListener("orientationchange", () => setTimeout(resizeCanvas, 150));
  const fsBtn = document.getElementById("fsBtn");
  if (fsBtn) fsBtn.addEventListener("click", goFullscreen);
}
document.addEventListener("fullscreenchange", () => {
  if (!document.fullscreenElement) document.body.classList.remove("fs");
  setTimeout(resizeCanvas, 80);
});
window.addEventListener("resize", resizeCanvas);
// Safari/Chrome fire visualViewport resize when toolbars show/hide —
// the visible area changes even when window "resize" does not.
if (window.visualViewport)
  window.visualViewport.addEventListener("resize", resizeCanvas);
resizeCanvas();

// ---------- World / scale ----------
const S = 20;                        // pixels per meter
const WORLD_W = 60;                  // meters
const WORLD_H = 34;                  // meters
const WALL = 0.6;                    // perimeter curb thickness

// ---------- Vehicle dimensions (meters, EU standard) ----------
const VEH_W      = 2.55;             // width of tractor & trailer
const TRACTOR_WB = 3.7;              // front axle -> rear drive axle (fifth-wheel pivot)
const TRACTOR_F_OVH = 1.4;           // front axle -> front bumper
const TRACTOR_R_OVH = 0.9;           // rear axle -> rear frame
const TRAILER_LEN = 13.6;
const TRAILER_KP_SETBACK = 1.55;     // trailer front -> fifth-wheel pivot
const TRAILER_WB   = 7.75;           // pivot -> center of tandem rear axles
const TRAILER_R_OVH = 4.25;          // rear axles -> rear bumper
// 1.55 + 7.75 + 4.25 = 13.55 ~= 13.6 (spec ranges)

// Local-frame extents (x measured along heading from the reference axle, +x = forward)
const TRACTOR_X0 = -TRACTOR_R_OVH;                  // -0.9
const TRACTOR_X1 = TRACTOR_WB + TRACTOR_F_OVH;     //  5.1
const TRAILER_X0 = -TRAILER_R_OVH;                  // -4.25
const TRAILER_X1 = TRAILER_WB + TRAILER_KP_SETBACK; //  9.3
const HALF_W = VEH_W / 2;

// ---------- Physics constants ----------
const MAX_STEER      = 45 * Math.PI / 180;    // 45° steering lock
const STEER_RATE     = 22.5 * Math.PI / 180;  // rad/s — 2.0 s lock-to-center, 4.0 s full sweep
const BETA_MAX       = 85 * Math.PI / 180;    // articulation physical hard stop
const BETA_JACK_WARN = 50 * Math.PI / 180;    // point of no return while reversing
const MAX_FWD   = 10 / 3.6;   // m/s = 10 km/h top speed forward
const MAX_REV   = 6 / 3.6;    // m/s =  6 km/h top speed in reverse
const ACCEL     = 2.5;    // m/s^2 engine
const BRAKE     = 6.0;    // m/s^2 service brakes
const HANDBRAKE = 9.0;    // m/s^2
const ROLLING   = 0.8;    // m/s^2 coast-down
const KMH = 3.6;

// ---------- Level: seeded random generation ----------
// The yard layout comes from a seed in the page address:
//   index.html?seed=123456   -> that exact layout (numbers or words)
//   index.html               -> a random seed, written back into the address bar
//   index.html?seed=fixed    -> the hand-made classic layout (used by tests)
// Press N in game for a fresh random yard.
//
// Guaranteed-clear zones (no parked trailers / islands may intrude):
//   south driving lane:  x 2..58,   y 24.6..33.0   (start pocket is inside)
//   east yard + dock lane: x 14..57.4, y 12.8..24.4 (goal zone is inside)
//   trailer approach strip: y 15.0..17.6 — cones may only sit in the
//   flanking bands (y 12.9..13.9 / 18.7..19.7), never in the strip.
// Randomness therefore only ever changes the north parking rows, the two
// island pockets, and cone positions — the route stays solvable.

// seeded PRNG: xmur3 string hash + mulberry32
function xmur3(str) {
  let h = 1779033703 ^ str.length;
  for (let i = 0; i < str.length; i++) {
    h = Math.imul(h ^ str.charCodeAt(i), 3432918353);
    h = (h << 13) | (h >>> 19);
  }
  return () => {
    h = Math.imul(h ^ (h >>> 16), 2246822507);
    h = Math.imul(h ^ (h >>> 13), 3266489909);
    h ^= h >>> 16;
    return h >>> 0;
  };
}
function mulberry32(a) {
  return () => {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const makeRng = seed => mulberry32(xmur3(String(seed))());

// perimeter curbs + dock building (fixed in every layout)
function fixedStructures() {
  return [
    { x: 0,         y: 0,         w: WORLD_W, h: WALL,  kind: "wall" },
    { x: 0,         y: WORLD_H - WALL, w: WORLD_W, h: WALL, kind: "wall" },
    { x: 0,         y: 0,         w: WALL,    h: WORLD_H, kind: "wall" },
    { x: WORLD_W - WALL, y: 0,    w: WALL,    h: WORLD_H, kind: "wall" },
    // dock building along the right wall, with a door gap at y 14..18.4
    { x: 57.4, y: 8.0,  w: 2.0, h: 6.0,  kind: "building" },
    { x: 57.4, y: 18.4, w: 2.0, h: 5.6,  kind: "building" },
  ];
}

// Hand-made classic layout (also the reference for the headless test harness).
function classicLevel() {
  return {
    obstacles: fixedStructures().concat([
      { x: 8.0,  y: 17.0, w: TRAILER_LEN, h: VEH_W, kind: "trailer" },
      { x: 28.0, y: 22.0, w: TRAILER_LEN, h: VEH_W, kind: "trailer" },
      { x: 30.0, y: 8.0,  w: 3.0, h: 1.6, kind: "island" },
    ]),
    cones: [
      { x: 43.0, y: 13.4, r: 0.35 },   // flanking the dock approach
      { x: 43.0, y: 19.4, r: 0.35 },
      { x: 25.0, y: 25.8, r: 0.35 },   // along the outbound lane
      { x: 20.0, y: 7.5,  r: 0.35 },
      { x: 36.0, y: 11.5, r: 0.35 },
    ],
  };
}

function buildLevel(seed) {
  if (String(seed).toLowerCase() === "fixed") return classicLevel();
  const rng = makeRng(seed);
  const obstacles = fixedStructures();
  const cones = [];

  // parked semi-trailers: candidate slots in the north parking rows only.
  // Row 1 occupies y 3.2..5.75, row 2 y 9.0..11.55 — both above the
  // guaranteed-clear east yard (y >= 12.8).
  const trailerSlots = [
    { x: 6,  y: 3.2 }, { x: 24, y: 3.2 }, { x: 42, y: 3.2 },
    { x: 10, y: 9.0 }, { x: 28, y: 9.0 }, { x: 43, y: 9.0 },
  ];
  for (const s of trailerSlots) {
    if (rng() < 0.45) {
      obstacles.push({ x: s.x, y: s.y, w: TRAILER_LEN, h: VEH_W, kind: "trailer" });
    }
  }

  // concrete islands: two fixed pockets in the south part of the east yard,
  // far from the trailer approach strip (y 15..17.6)
  const islandSlots = [ { x: 46, y: 22.2 }, { x: 20, y: 22.2 } ];
  for (const s of islandSlots) {
    if (rng() < 0.5) obstacles.push({ x: s.x, y: s.y, w: 3.0, h: 1.6, kind: "island" });
  }

  const rectHit = (c, o, pad) =>
    c.x + c.r + pad > o.x && c.x - c.r - pad < o.x + o.w &&
    c.y + c.r + pad > o.y && c.y - c.r - pad < o.y + o.h;

  // cones flanking the dock approach — randomised inside safe bands only
  const flankBands = [ { y0: 12.9, y1: 13.9 }, { y0: 18.7, y1: 19.7 } ];
  const nFlank = 2 + Math.floor(rng() * 3);            // 2..4 cones
  for (let i = 0; i < nFlank * 8 && cones.length < nFlank; i++) {
    const band = flankBands[i % 2];
    const c = { x: 39.5 + rng() * 8, y: band.y0 + rng() * (band.y1 - band.y0), r: 0.35 };
    if (cones.every(k => Math.hypot(k.x - c.x, k.y - c.y) > 1.6)) cones.push(c);
  }

  // a few cones edging the south driving lane (slalom flavour)
  const nLane = 2 + Math.floor(rng() * 3);
  for (let i = 0; i < nLane; i++) {
    cones.push({ x: 22 + rng() * 24, y: 24.9 + rng() * 0.7, r: 0.35 });
  }

  // decorative cones in the north parking area, kept clear of everything
  const trailersSoFar = obstacles.filter(o => o.kind === "trailer" || o.kind === "island");
  let placed = 0, guard = 0;
  while (placed < 3 && guard++ < 60) {
    const c = { x: 2 + rng() * 54, y: 1.2 + rng() * 11, r: 0.35 };
    if (trailersSoFar.some(o => rectHit(c, o, 1.2))) continue;
    if (cones.some(k => Math.hypot(k.x - c.x, k.y - c.y) < 1.5)) continue;
    cones.push(c); placed++;
  }

  return { obstacles, cones };
}

// ---------- Active seed (from the address bar) ----------
function readSeedFromUrl() {
  try {
    const p = new URLSearchParams(location.search).get("seed");
    if (p && p.trim() !== "") return p.trim();
  } catch (e) { /* ignore */ }
  return null;
}
const randomSeed = () => String(Math.floor(100000 + Math.random() * 900000));
function writeSeedToUrl(seed) {
  try { history.replaceState(null, "", location.pathname + "?seed=" + encodeURIComponent(seed)); }
  catch (e) { /* file:// etc. — seed still shown in the HUD */ }
}
let SEED = readSeedFromUrl() || randomSeed();
writeSeedToUrl(SEED);

let level = buildLevel(SEED);
let OBSTACLES = level.obstacles;
let CONES = level.cones;

function newYard() {           // N key: fresh random yard, same mechanics
  SEED = randomSeed();
  writeSeedToUrl(SEED);
  level = buildLevel(SEED);
  OBSTACLES = level.obstacles;
  CONES = level.cones;
  reset();
}

// Parking goal: dock apron in front of the dock door. The win requires the
// trailer fully inside this zone, vehicle stopped, and backed in TAIL-FIRST
// (trailer tail toward the building, cab out to the west). For a straight
// backed-in park the pivot window is x ~ 43.1..44.8.
const GOAL = { x: 41.5, y: 14.2, w: 15.3, h: 4.2 };

// Start: fifth-wheel at (16, 28) facing east; trailer trails 12 m west.
const START = { px: 16, py: 28, at: 0, ar: 0 };

// ---------- Input ----------
const keys = { w: false, a: false, s: false, d: false, space: false };
window.addEventListener("keydown", e => {
  const k = e.key.toLowerCase();
  if (k === "w") keys.w = true;
  if (k === "a") keys.a = true;
  if (k === "s") keys.s = true;
  if (k === "d") keys.d = true;
  if (k === " ") { keys.space = true; e.preventDefault(); }
  if (k === "r") reset();
  if (k === "n") newYard();
  if (["arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) e.preventDefault();
});
window.addEventListener("keyup", e => {
  const k = e.key.toLowerCase();
  if (k === "w") keys.w = false;
  if (k === "a") keys.a = false;
  if (k === "s") keys.s = false;
  if (k === "d") keys.d = false;
  if (k === " ") keys.space = false;
});

// ---------- Steering-wheel widget (middle-left; drag with mouse or thumb) ----------
// The drawn wheel is bound to veh.delta: A/D keys (or dragging the wheel)
// rotate it, and dragging it rotates the road wheels. Hand-wheel rotation is
// geared: WHEEL_RATIO road-wheel degrees per hand-wheel degree
// (45° full lock = 540° of hand-wheel = 1.5 turns each way from center).
const WHEEL_RATIO = 12;
const STEER_WHEEL = { x: 92, y: LOGICAL_H / 2, r: 72 };
let wheelDrag = null;               // { id, last } pointer id + angle while held on the wheel

function canvasPos(e) {
  const r = canvas.getBoundingClientRect();
  // client px -> physical canvas px -> logical game coordinates
  const x = (e.clientX - r.left) * canvas.width / r.width;
  const y = (e.clientY - r.top)  * canvas.height / r.height;
  return { x: (x - view.ox) / view.scale, y: (y - view.oy) / view.scale };
}
canvas.addEventListener("pointerdown", e => {
  const p = canvasPos(e);
  if (Math.hypot(p.x - STEER_WHEEL.x, p.y - STEER_WHEEL.y) <= STEER_WHEEL.r * 1.6) {
    // Each widget remembers WHICH pointer owns it, so two thumbs can steer
    // and drive at the same time (multitouch).
    if (wheelDrag) return;   // wheel already held by another finger
    wheelDrag = { id: e.pointerId, last: Math.atan2(p.y - STEER_WHEEL.y, p.x - STEER_WHEEL.x) };
  } else if (nearSlider(p)) {
    if (pedal.dragging) return;   // slider already held by another finger
    pedal.dragId = e.pointerId;
    pedal.dragging = true;
    pedal.target = pedalValueAtY(p.y);
  } else {
    return;
  }
  try { canvas.setPointerCapture(e.pointerId); } catch (err) { /* synthetic events */ }
  e.preventDefault();
});
canvas.addEventListener("pointermove", e => {
  const p = canvasPos(e);
  if (wheelDrag && e.pointerId === wheelDrag.id) {
    const a = Math.atan2(p.y - STEER_WHEEL.y, p.x - STEER_WHEEL.x);
    const d = normAngle(a - wheelDrag.last);
    wheelDrag.last = a;
    // clockwise drag (screen coords) = positive steer = right, same as D
    veh.delta = clamp(veh.delta + d / WHEEL_RATIO, -MAX_STEER, MAX_STEER);
  } else if (pedal.dragging && e.pointerId === pedal.dragId) {
    pedal.target = pedalValueAtY(p.y);
  }
});
// ---------- Throttle / brake slider (middle-right; drag with finger) ----------
// Vertical pedal: top = +10, middle = 0, bottom = -6 — target speed in km/h
// (+ forward, - reverse). The knob eases toward the finger at PEDAL_RATE
// units/s — it never jumps as fast as the finger moves. While no key is
// pressed, the knob value is the target speed: set +3 and the truck drives
// 3 km/h, never more. Releasing the finger returns the target to 0, so the
// truck coasts to a stop by itself.
const PEDAL_UP = 10, PEDAL_DN = -6, PEDAL_RATE = 12;   // units per second
const SLIDER = { x: 1128, yTop: 150, yBot: 530 };
const pedal = { target: 0, value: 0, dragging: false };
const PEDAL_PPU = (SLIDER.yBot - SLIDER.yTop) / (PEDAL_UP - PEDAL_DN);  // px per unit
const pedalY = v => SLIDER.yTop + (PEDAL_UP - v) * PEDAL_PPU;
const pedalValueAtY = y => clamp(PEDAL_UP - (y - SLIDER.yTop) / PEDAL_PPU, PEDAL_DN, PEDAL_UP);
const nearSlider = p => Math.abs(p.x - SLIDER.x) <= 52 &&
                        p.y >= SLIDER.yTop - 30 && p.y <= SLIDER.yBot + 30;

// Release only the drag OWNED by the pointer that went up — lifting the
// steering thumb must not kill the throttle finger, and vice versa.
function endPointerDrag(e) {
  if (wheelDrag && e.pointerId === wheelDrag.id) wheelDrag = null;
  if (pedal.dragging && e.pointerId === pedal.dragId) {
    pedal.dragging = false;
    pedal.dragId = null;
    pedal.target = 0;       // releasing the throttle eases the target back to 0
  }
}
canvas.addEventListener("pointerup", endPointerDrag);
canvas.addEventListener("pointercancel", endPointerDrag);

// ---------- Vehicle state ----------
// Tractor reference point = rear drive axle = fifth-wheel pivot.
// Trailer state is a single heading; its rear-axle position is derived.
let veh, time, hits, won, wonTime, flash, lastHitAt, warnMsg;

function reset() {
  veh = { px: START.px, py: START.py, at: START.at, ar: START.ar, delta: 0, v: 0 };
  time = 0; hits = 0; won = false; wonTime = 0; flash = 0; lastHitAt = -9; warnMsg = "";
  pedal.value = 0; pedal.target = 0; pedal.dragging = false; pedal.dragId = null;
  wheelDrag = null;
}
reset();

// ---------- Helpers ----------
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
function normAngle(a) {
  while (a >  Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}
function dirOf(a)  { return { x: Math.cos(a), y: Math.sin(a) }; }
function perpOf(a) { return { x: -Math.sin(a), y: Math.cos(a) }; }

function tractorCornerWorld(lx, ly) {
  const d = dirOf(veh.at), p = perpOf(veh.at);
  return { x: veh.px + d.x * lx + p.x * ly, y: veh.py + d.y * lx + p.y * ly };
}
function trailerRearAxle() {
  const d = dirOf(veh.ar);
  return { x: veh.px - d.x * TRAILER_WB, y: veh.py - d.y * TRAILER_WB };
}
function trailerCornerWorld(lx, ly) {
  const ra = trailerRearAxle(), d = dirOf(veh.ar), p = perpOf(veh.ar);
  return { x: ra.x + d.x * lx + p.x * ly, y: ra.y + d.y * lx + p.y * ly };
}
function truckRectCorners() {
  return [
    tractorCornerWorld(TRACTOR_X0, -HALF_W), tractorCornerWorld(TRACTOR_X0,  HALF_W),
    tractorCornerWorld(TRACTOR_X1, -HALF_W), tractorCornerWorld(TRACTOR_X1,  HALF_W),
    trailerCornerWorld(TRAILER_X0, -HALF_W), trailerCornerWorld(TRAILER_X0,  HALF_W),
    trailerCornerWorld(TRAILER_X1, -HALF_W), trailerCornerWorld(TRAILER_X1,  HALF_W),
  ];
}

// distance (m) from a point to an oriented box
function pointOBBdist(px, py, cx, cy, ang, x0, x1) {
  const dx = px - cx, dy = py - cy;
  const d = dirOf(ang), p = perpOf(ang);
  const lx = dx * d.x + dy * d.y;   // along heading
  const ly = dx * p.x + dy * p.y;   // across
  const qx = clamp(lx, x0, x1), qy = clamp(ly, -HALF_W, HALF_W);
  return Math.hypot(lx - qx, ly - qy);
}

function collides() {
  const corners = truckRectCorners();
  const ra = trailerRearAxle();
  const boxes = [
    [veh.px, veh.py, veh.at, TRACTOR_X0, TRACTOR_X1],
    [ra.x, ra.y, veh.ar, TRAILER_X0, TRAILER_X1],
  ];
  // vs axis-aligned obstacle rects
  for (const o of OBSTACLES) {
    for (const c of corners) {
      if (c.x > o.x && c.x < o.x + o.w && c.y > o.y && c.y < o.y + o.h) return true;
    }
    const rCorners = [
      { x: o.x, y: o.y }, { x: o.x + o.w, y: o.y },
      { x: o.x, y: o.y + o.h }, { x: o.x + o.w, y: o.y + o.h },
    ];
    for (const [cx, cy, ang, x0, x1] of boxes) {
      for (const rc of rCorners) {
        if (pointOBBdist(rc.x, rc.y, cx, cy, ang, x0, x1) < 0.02) return true;
      }
    }
  }
  // vs cones
  for (const c of CONES) {
    if (pointOBBdist(c.x, c.y, veh.px, veh.py, veh.at, TRACTOR_X0, TRACTOR_X1) < c.r) return true;
    if (pointOBBdist(c.x, c.y, ra.x, ra.y, veh.ar, TRAILER_X0, TRAILER_X1) < c.r) return true;
  }
  return false;
}

function trailerFullyInGoal() {
  const pts = [
    trailerCornerWorld(TRAILER_X0, -HALF_W), trailerCornerWorld(TRAILER_X0,  HALF_W),
    trailerCornerWorld(TRAILER_X1, -HALF_W), trailerCornerWorld(TRAILER_X1,  HALF_W),
  ];
  return pts.every(p => p.x > GOAL.x && p.x < GOAL.x + GOAL.w &&
                        p.y > GOAL.y && p.y < GOAL.y + GOAL.h);
}

// The delivery must be made by REVERSING in: the trailer's rear bumper end
// (tail) has to be the end nearest the dock building (east). Driving in
// front-first with the cab toward the building does not count.
function trailerTailFirst() {
  const tail  = trailerCornerWorld(TRAILER_X0, 0);   // rear-bumper end
  const front = trailerCornerWorld(TRAILER_X1, 0);   // kingpin end
  return tail.x > front.x;
}

// ---------- Simulation step ----------
function step(dt) {
  if (won) return;
  time += dt;
  flash = Math.max(0, flash - dt * 2);

  // throttle slider knob eases toward the finger target, rate-limited so it
  // never keeps up with a fast finger drag
  pedal.value += clamp(pedal.target - pedal.value, -PEDAL_RATE * dt, PEDAL_RATE * dt);

  // snapshot for collision revert
  const prev = { px: veh.px, py: veh.py, at: veh.at, ar: veh.ar, delta: veh.delta, v: veh.v };

  // --- steering: linear interpolation, no snapping; dry steering allowed ---
  const steerInput = (keys.d ? 1 : 0) + (keys.a ? -1 : 0);
  if (steerInput !== 0) {
    const target = steerInput * MAX_STEER;
    veh.delta += clamp(target - veh.delta, -STEER_RATE * dt, STEER_RATE * dt);
  } else if (Math.abs(veh.v) > 0.3) {
    // Wheels hold their angle while stationary and self-center whenever the
    // truck is rolling — forward OR in reverse — proportional to speed.
    // (User tweak over spec Option A: reversing also returns the wheel.)
    const rate = clamp(0.35 * Math.abs(veh.v), 0.25, 2.2);
    veh.delta -= clamp(veh.delta, -rate * dt, rate * dt);
  }

  // --- longitudinal dynamics ---
  if (keys.space) {
    veh.v -= clamp(veh.v, -HANDBRAKE * dt, HANDBRAKE * dt);
  } else if (keys.w) {
    if (veh.v >= -0.05) veh.v = clamp(veh.v + ACCEL * dt, -MAX_REV, MAX_FWD);
    else veh.v = clamp(veh.v + BRAKE * dt, -MAX_REV, MAX_FWD);   // braking while reversing
  } else if (keys.s) {
    if (veh.v > 0.05) veh.v = clamp(veh.v - BRAKE * dt, 0, MAX_FWD);
    else veh.v = clamp(veh.v - ACCEL * dt, -MAX_REV, MAX_FWD);   // engage reverse once stopped
  } else if (Math.abs(pedal.value) > 0.01) {
    // touch slider: knob value = TARGET SPEED in km/h (+ forward, - reverse).
    // The truck ramps toward it (engine accel / brake rate) and then HOLDS it —
    // slider at +3 means 3 km/h, never more.
    const vT = pedal.value / KMH;
    const rate = Math.abs(vT) > Math.abs(veh.v) ? ACCEL : BRAKE;
    veh.v += clamp(vT - veh.v, -rate * dt, rate * dt);
  } else {
    veh.v -= clamp(veh.v, -ROLLING * dt, ROLLING * dt);
  }

  // --- jackknife drivetrain lock: if articulation is at the hard limit and
  //     current motion would fold it further (d|beta|/dt > 0), the vehicle
  //     cannot move — reversing into a jackknife locks the cab against the trailer ---
  const beta0 = normAngle(veh.at - veh.ar);
  const betaDot = veh.v * (Math.tan(veh.delta) / TRACTOR_WB - Math.sin(beta0) / TRAILER_WB);
  if (Math.abs(beta0) > BETA_MAX - 0.03 && beta0 * betaDot > 0) veh.v = 0;

  // --- integrate tractor (bicycle model, rear axle = pivot) ---
  if (Math.abs(veh.v) > 1e-6) {
    veh.at += (veh.v / TRACTOR_WB) * Math.tan(veh.delta) * dt;
    const d = dirOf(veh.at);
    veh.px += d.x * veh.v * dt;
    veh.py += d.y * veh.v * dt;
  }

  // --- integrate trailer: passively pulled, rear axles align with travel.
  //     This produces the off-tracking / "cutting the corner" effect. ---
  const beta = normAngle(veh.at - veh.ar);
  veh.ar += (veh.v / TRAILER_WB) * Math.sin(beta) * dt;

  // --- clamp articulation angle at the physical hard stop (85°) ---
  const beta2 = normAngle(veh.at - veh.ar);
  if (Math.abs(beta2) > BETA_MAX) {
    veh.ar = veh.at - Math.sign(beta2) * BETA_MAX;
  }

  // --- warnings ---
  warnMsg = "";
  const bAbs = Math.abs(normAngle(veh.at - veh.ar));
  if (bAbs > BETA_MAX - 0.02) warnMsg = "ARTICULATION HARD LIMIT — CAB CONTACT";
  else if (veh.v < -0.1 && bAbs > BETA_JACK_WARN) warnMsg = "JACKKNIFE RISK — PULL FORWARD TO STRAIGHTEN";

  // --- collision: revert to the pre-move state (steering keeps turning) ---
  if (collides()) {
    veh.px = prev.px; veh.py = prev.py; veh.at = prev.at;
    veh.ar = prev.ar; veh.v = 0;
    if (time - lastHitAt > 0.8) { hits++; lastHitAt = time; flash = 1; }
  }

  // --- win: trailer reversed fully into the dock zone (tail-first), stopped ---
  if (Math.abs(veh.v) < 0.08 && trailerFullyInGoal() && trailerTailFirst()) {
    won = true; wonTime = time;
  }
}

// ---------- Rendering ----------
function drawRectWorld(x, y, w, h, fill, stroke) {
  ctx.fillStyle = fill; ctx.fillRect(x * S, y * S, w * S, h * S);
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.5; ctx.strokeRect(x * S, y * S, w * S, h * S); }
}
function roundRectPath(x, y, w, h, r) {
  ctx.beginPath();
  if (ctx.roundRect) ctx.roundRect(x, y, w, h, r);
  else ctx.rect(x, y, w, h);
}

function drawWorld() {
  // asphalt
  ctx.fillStyle = "#3a3c41";
  ctx.fillRect(0, 0, LOGICAL_W, LOGICAL_H);
  ctx.strokeStyle = "rgba(255,255,255,0.035)"; ctx.lineWidth = 1;
  for (let i = 4; i < WORLD_W; i += 4) {
    ctx.beginPath(); ctx.moveTo(i * S, 0); ctx.lineTo(i * S, LOGICAL_H); ctx.stroke();
  }
  for (let j = 4; j < WORLD_H; j += 4) {
    ctx.beginPath(); ctx.moveTo(0, j * S); ctx.lineTo(LOGICAL_W, j * S); ctx.stroke();
  }

  // goal zone (dock apron)
  const pulse = 0.5 + 0.5 * Math.sin(performance.now() / 450);
  ctx.fillStyle = `rgba(46, 204, 113, ${0.10 + 0.09 * pulse})`;
  ctx.fillRect(GOAL.x * S, GOAL.y * S, GOAL.w * S, GOAL.h * S);
  ctx.setLineDash([10, 7]);
  ctx.strokeStyle = "#2ecc71"; ctx.lineWidth = 2.5;
  ctx.strokeRect(GOAL.x * S, GOAL.y * S, GOAL.w * S, GOAL.h * S);
  ctx.setLineDash([]);
  ctx.fillStyle = "rgba(46,204,113,0.95)";
  ctx.font = "bold 13px Segoe UI, Arial";
  ctx.textAlign = "center";
  ctx.fillText("DOCK 2 — BACK IN: TAIL FIRST, THEN STOP", (GOAL.x + GOAL.w / 2) * S, (GOAL.y + GOAL.h / 2) * S + 4);

  // obstacles
  for (const o of OBSTACLES) {
    if (o.kind === "wall") {
      drawRectWorld(o.x, o.y, o.w, o.h, "#5b5e66", "#23252a");
    } else if (o.kind === "building") {
      drawRectWorld(o.x, o.y, o.w, o.h, "#39424e", "#20262e");
      ctx.fillStyle = "#20262e";
      ctx.fillRect(o.x * S, (o.y + o.h - 0.45) * S, o.w * S, 0.45 * S);
    } else if (o.kind === "trailer") {
      drawRectWorld(o.x, o.y, o.w, o.h, "#7d8087", "#4a4d53");
      ctx.strokeStyle = "rgba(0,0,0,0.18)"; ctx.lineWidth = 1;
      for (let rx = o.x + 1.2; rx < o.x + o.w - 0.5; rx += 1.6) {
        ctx.beginPath(); ctx.moveTo(rx * S, (o.y + 0.15) * S); ctx.lineTo(rx * S, (o.y + o.h - 0.15) * S); ctx.stroke();
      }
      ctx.fillStyle = "#1c1d20";
      const wy = o.y + o.h / 2;
      ctx.fillRect((o.x + o.w - 3.4) * S, (wy - o.h / 2 - 0.08) * S, 1.9 * S, 0.28 * S);
      ctx.fillRect((o.x + o.w - 3.4) * S, (wy + o.h / 2 - 0.20) * S, 1.9 * S, 0.28 * S);
    } else if (o.kind === "island") {
      drawRectWorld(o.x, o.y, o.w, o.h, "#6b6e57", "#3f4132");
      ctx.fillStyle = "#4f7a3a";
      ctx.beginPath(); ctx.arc((o.x + o.w / 2) * S, (o.y + o.h / 2) * S, 0.55 * S, 0, Math.PI * 2); ctx.fill();
    }
  }

  // dock door marker (gap in the right-wall building)
  ctx.strokeStyle = "#f0b429"; ctx.lineWidth = 2;
  ctx.setLineDash([6, 5]);
  ctx.beginPath();
  ctx.moveTo(57.4 * S, 14.0 * S); ctx.lineTo(57.4 * S, 18.4 * S);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = "#f0b429"; ctx.font = "bold 11px Segoe UI, Arial"; ctx.textAlign = "left";
  ctx.save();
  ctx.translate(56.9 * S, 16.2 * S); ctx.rotate(-Math.PI / 2);
  ctx.textAlign = "center";
  ctx.fillText("DOCK DOOR", 0, 0);
  ctx.restore();

  // cones
  for (const c of CONES) {
    ctx.fillStyle = "#e67e22";
    ctx.beginPath(); ctx.arc(c.x * S, c.y * S, c.r * S, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = "#f5f5f5";
    ctx.beginPath(); ctx.arc(c.x * S, c.y * S, c.r * S * 0.45, 0, Math.PI * 2); ctx.fill();
  }
}

function drawTruck() {
  const ra = trailerRearAxle();

  // ---- trailer ----
  ctx.save();
  ctx.translate(ra.x * S, ra.y * S);
  ctx.rotate(veh.ar);
  ctx.fillStyle = flash > 0 ? "#e74c3c" : "#d9dade";
  ctx.strokeStyle = "#8b8e95"; ctx.lineWidth = 1.5;
  ctx.fillRect(TRAILER_X0 * S, -HALF_W * S, TRAILER_LEN * S, VEH_W * S);
  ctx.strokeRect(TRAILER_X0 * S, -HALF_W * S, TRAILER_LEN * S, VEH_W * S);
  ctx.strokeStyle = "rgba(0,0,0,0.12)"; ctx.lineWidth = 1;
  for (let lx = TRAILER_X0 + 1.2; lx < TRAILER_X1 - 0.5; lx += 1.5) {
    ctx.beginPath(); ctx.moveTo(lx * S, (-HALF_W + 0.12) * S); ctx.lineTo(lx * S, (HALF_W - 0.12) * S); ctx.stroke();
  }
  // landing legs
  ctx.fillStyle = "#55585e";
  ctx.fillRect(3.5 * S, (-HALF_W + 0.25) * S, 0.5 * S, 0.4 * S);
  ctx.fillRect(3.5 * S, (HALF_W - 0.65) * S, 0.5 * S, 0.4 * S);
  // tandem rear wheels
  ctx.fillStyle = "#17181b";
  for (const ax of [-2.4, -3.5]) {
    ctx.fillRect((ax - 0.55) * S, (-HALF_W - 0.12) * S, 1.1 * S, 0.3 * S);
    ctx.fillRect((ax - 0.55) * S, (HALF_W - 0.18) * S, 1.1 * S, 0.3 * S);
  }
  // rear bumper marking (tail-swing end)
  ctx.fillStyle = "#c0392b";
  ctx.fillRect(TRAILER_X0 * S, -HALF_W * S, 0.18 * S, VEH_W * S);
  ctx.restore();

  // ---- tractor ----
  ctx.save();
  ctx.translate(veh.px * S, veh.py * S);
  ctx.rotate(veh.at);
  // chassis
  ctx.fillStyle = "#2c2f34";
  ctx.fillRect(TRACTOR_X0 * S, (-HALF_W + 0.25) * S, (TRACTOR_X1 - TRACTOR_X0) * S, (VEH_W - 0.5) * S);
  // cab
  const cabX0 = TRACTOR_WB - 2.6;
  ctx.fillStyle = flash > 0 ? "#ff6b5b" : "#c0392b";
  ctx.strokeStyle = "#7d241a"; ctx.lineWidth = 1.5;
  roundRectPath(cabX0 * S, -HALF_W * S, (TRACTOR_X1 - cabX0) * S, VEH_W * S, 0.25 * S);
  ctx.fill(); ctx.stroke();
  // windshield
  ctx.fillStyle = "#aee3f5";
  ctx.fillRect((TRACTOR_X1 - 0.75) * S, (-HALF_W + 0.3) * S, 0.45 * S, (VEH_W - 0.6) * S);
  // exhaust stacks
  ctx.fillStyle = "#b9bcc2";
  ctx.beginPath(); ctx.arc((cabX0 + 0.15) * S, (-HALF_W + 0.28) * S, 0.14 * S, 0, Math.PI * 2); ctx.fill();
  ctx.beginPath(); ctx.arc((cabX0 + 0.15) * S, (HALF_W - 0.28) * S, 0.14 * S, 0, Math.PI * 2); ctx.fill();
  // rear drive wheels
  ctx.fillStyle = "#17181b";
  ctx.fillRect(-0.6 * S, (-HALF_W - 0.14) * S, 1.2 * S, 0.32 * S);
  ctx.fillRect(-0.6 * S, (HALF_W - 0.18) * S, 1.2 * S, 0.32 * S);
  // front steering wheels (rotate with delta)
  for (const side of [-1, 1]) {
    ctx.save();
    ctx.translate(TRACTOR_WB * S, side * (HALF_W - 0.05) * S);
    ctx.rotate(veh.delta);
    ctx.fillStyle = "#17181b";
    ctx.fillRect(-0.55 * S, -0.16 * S, 1.1 * S, 0.32 * S);
    ctx.restore();
  }
  ctx.restore();

  // fifth-wheel pivot marker
  ctx.fillStyle = "rgba(240,180,41,0.9)";
  ctx.beginPath(); ctx.arc(veh.px * S, veh.py * S, 3, 0, Math.PI * 2); ctx.fill();
}

// ---------- Steering-wheel widget (drawn from veh.delta, so A/D spin it) ----------
function drawSteeringWheel() {
  const { x, y, r } = STEER_WHEEL;
  ctx.save();
  ctx.translate(x, y);
  // dial backdrop
  ctx.fillStyle = "rgba(0,0,0,0.55)";
  ctx.beginPath(); ctx.arc(0, 0, r + 18, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = "rgba(255,255,255,0.10)"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.arc(0, 0, r + 18, 0, Math.PI * 2); ctx.stroke();
  // rotate the whole wheel by the geared hand-wheel angle
  ctx.rotate(veh.delta * WHEEL_RATIO);
  // rim: dark outer tire + lighter inner ring
  ctx.strokeStyle = "#1c1e22"; ctx.lineWidth = 13;
  ctx.beginPath(); ctx.arc(0, 0, r, 0, Math.PI * 2); ctx.stroke();
  ctx.strokeStyle = "#565a63"; ctx.lineWidth = 7;
  ctx.beginPath(); ctx.arc(0, 0, r, 0, Math.PI * 2); ctx.stroke();
  // 12-o'clock marker: yellow while centered, so rotation is readable
  ctx.strokeStyle = "#f0b429"; ctx.lineWidth = 7;
  ctx.beginPath(); ctx.arc(0, 0, r, -Math.PI / 2 - 0.32, -Math.PI / 2 + 0.32); ctx.stroke();
  // three spokes: left, right, down
  ctx.strokeStyle = "#565a63"; ctx.lineWidth = 10; ctx.lineCap = "round";
  for (const a of [0, Math.PI, Math.PI / 2]) {
    ctx.beginPath();
    ctx.moveTo(Math.cos(a) * 16, Math.sin(a) * 16);
    ctx.lineTo(Math.cos(a) * (r - 6), Math.sin(a) * (r - 6));
    ctx.stroke();
  }
  // hub
  ctx.fillStyle = "#3a3d44";
  ctx.beginPath(); ctx.arc(0, 0, 16, 0, Math.PI * 2); ctx.fill();
  ctx.restore();
  ctx.fillStyle = "rgba(207,211,218,0.7)";
  ctx.font = "12px Segoe UI, Arial"; ctx.textAlign = "center";
  ctx.fillText("STEERING — drag to turn", x, y - r - 28);
}

// ---------- Throttle slider widget (drawn from pedal.value) ----------
function drawThrottleSlider() {
  const { x, yTop, yBot } = SLIDER;
  const yZero = pedalY(0);
  // panel backdrop
  ctx.fillStyle = "rgba(0,0,0,0.55)";
  ctx.fillRect(x - 42, yTop - 32, 84, (yBot - yTop) + 60);
  ctx.strokeStyle = "rgba(255,255,255,0.10)"; ctx.lineWidth = 1;
  ctx.strokeRect(x - 42, yTop - 32, 84, (yBot - yTop) + 60);
  // track: green up-zone, red down-zone
  ctx.lineWidth = 11; ctx.lineCap = "round";
  ctx.strokeStyle = "rgba(46,204,113,0.35)";
  ctx.beginPath(); ctx.moveTo(x, yTop); ctx.lineTo(x, yZero); ctx.stroke();
  ctx.strokeStyle = "rgba(231,76,60,0.45)";
  ctx.beginPath(); ctx.moveTo(x, yZero); ctx.lineTo(x, yBot); ctx.stroke();
  // zero tick
  ctx.strokeStyle = "#cfd3da"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(x - 16, yZero); ctx.lineTo(x + 16, yZero); ctx.stroke();
  // labels
  ctx.fillStyle = "rgba(207,211,218,0.85)";
  ctx.font = "13px Consolas, monospace"; ctx.textAlign = "right";
  ctx.fillText("+10", x - 20, yTop + 5);
  ctx.fillText("0",   x - 20, yZero + 5);
  ctx.fillText("-6",  x - 20, yBot + 5);
  ctx.fillStyle = "rgba(207,211,218,0.7)";
  ctx.font = "12px Segoe UI, Arial"; ctx.textAlign = "center";
  ctx.fillText("km/h TARGET", x, yTop - 40);
  // knob at the eased value
  const ky = pedalY(pedal.value);
  ctx.fillStyle = pedal.dragging ? "#f0b429" : "#cfd3da";
  ctx.strokeStyle = "#17181b"; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.arc(x, ky, 18, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.fillStyle = "#17181b"; ctx.font = "bold 13px Consolas, monospace"; ctx.textAlign = "center";
  ctx.fillText(Math.abs(pedal.value) < 0.05 ? "0" : pedal.value.toFixed(0), x, ky + 4.5);
}

function drawHUD() {
  const beta = normAngle(veh.at - veh.ar);
  const bAbsDeg = Math.abs(beta) * 180 / Math.PI;

  ctx.textAlign = "left";
  ctx.font = "bold 14px Consolas, monospace";

  // top-left: time / hits / seed
  ctx.fillStyle = "rgba(0,0,0,0.55)";
  ctx.fillRect(10, 10, 210, 72);
  ctx.fillStyle = "#f0b429";
  ctx.fillText(`TIME  ${time.toFixed(1)} s`, 20, 30);
  ctx.fillStyle = hits > 0 ? "#e74c3c" : "#9adcf0";
  ctx.fillText(`HITS  ${hits}`, 20, 50);
  ctx.fillStyle = "#8a8f99";
  ctx.font = "12px Consolas, monospace";
  const seedShown = SEED.length > 18 ? SEED.slice(0, 18) + "…" : SEED;
  ctx.fillText(`SEED ${seedShown}  (N = new yard)`, 20, 70);
  ctx.font = "bold 14px Consolas, monospace";

  // top-right: speed + gear + steering + articulation (tractor vs trailer)
  ctx.fillStyle = "rgba(0,0,0,0.55)";
  ctx.fillRect(LOGICAL_W - 210, 10, 200, 72);
  const gear = veh.v > 0.05 ? "D" : (veh.v < -0.05 ? "R" : "N");
  ctx.fillStyle = "#9adcf0"; ctx.textAlign = "right";
  ctx.fillText(`${Math.abs(veh.v * KMH).toFixed(1)} km/h  [${gear}]`, LOGICAL_W - 20, 30);
  ctx.fillStyle = "#cfd3da";
  ctx.fillText(`STEER ${(veh.delta * 180 / Math.PI).toFixed(0)}°`, LOGICAL_W - 20, 52);
  ctx.fillStyle = bAbsDeg > BETA_JACK_WARN * 180 / Math.PI ? "#e74c3c" : "#cfd3da";
  ctx.fillText(`ARTIC ${bAbsDeg.toFixed(0)}°`, LOGICAL_W - 20, 72);

  // bottom-center: articulation gauge (-90°..+90° mapped to the bar)
  const gx = LOGICAL_W / 2, gy = LOGICAL_H - 26;
  ctx.fillStyle = "rgba(0,0,0,0.55)";
  ctx.fillRect(gx - 220, gy - 32, 440, 48);
  const barW = 320, barX = gx - barW / 2, barY = gy - 12;
  ctx.fillStyle = "#23252a"; ctx.fillRect(barX, barY, barW, 10);
  // safe zone (|beta| < 50°)
  const safeW = barW * (2 * BETA_JACK_WARN) / (2 * Math.PI);
  ctx.fillStyle = "rgba(46,204,113,0.30)";
  ctx.fillRect(gx - safeW / 2, barY, safeW, 10);
  // danger ends
  const dangerW = barW * (Math.PI - BETA_JACK_WARN) / (2 * Math.PI);
  ctx.fillStyle = "rgba(231,76,60,0.55)";
  ctx.fillRect(barX, barY, dangerW, 10);
  ctx.fillRect(barX + barW - dangerW, barY, dangerW, 10);
  // needle
  const nx = gx + (beta / Math.PI) * barW;
  ctx.fillStyle = bAbsDeg > BETA_JACK_WARN * 180 / Math.PI ? "#e74c3c" : "#f0b429";
  ctx.fillRect(nx - 2, barY - 4, 4, 18);
  ctx.fillStyle = "#cfd3da"; ctx.textAlign = "center"; ctx.font = "11px Segoe UI, Arial";
  ctx.fillText(`ARTICULATION ${bAbsDeg.toFixed(0)}°  —  danger past ${BETA_JACK_WARN * 180 / Math.PI}° in reverse, hard stop at ${BETA_MAX * 180 / Math.PI}°`, gx, gy + 13);

  // warning banner
  if (warnMsg && Math.floor(performance.now() / 250) % 2 === 0) {
    ctx.fillStyle = "#e74c3c";
    ctx.font = "bold 22px Segoe UI, Arial"; ctx.textAlign = "center";
    ctx.fillText(warnMsg, LOGICAL_W / 2, 108);
  }

  // objective
  ctx.fillStyle = "rgba(207,211,218,0.8)";
  ctx.font = "12.5px Segoe UI, Arial"; ctx.textAlign = "center";
  ctx.fillText("Objective: loop the yard, then COUNTER-STEER to reverse the trailer tail-first into DOCK 2 (right side). Drive in front-first will NOT count — stop with the trailer fully inside the green zone.", LOGICAL_W / 2, 24);

  drawSteeringWheel();
  drawThrottleSlider();

  // win overlay
  if (won) {
    ctx.fillStyle = "rgba(10,12,16,0.78)";
    ctx.fillRect(0, 0, LOGICAL_W, LOGICAL_H);
    ctx.fillStyle = "#2ecc71"; ctx.font = "bold 44px Segoe UI, Arial"; ctx.textAlign = "center";
    ctx.fillText("DELIVERY COMPLETE", LOGICAL_W / 2, LOGICAL_H / 2 - 50);
    ctx.fillStyle = "#cfd3da"; ctx.font = "20px Segoe UI, Arial";
    ctx.fillText(`Time: ${wonTime.toFixed(1)} s        Collisions: ${hits}`, LOGICAL_W / 2, LOGICAL_H / 2 + 2);
    ctx.fillStyle = "#f0b429"; ctx.font = "16px Segoe UI, Arial";
    ctx.fillText(`Seed: ${SEED}    —    Press R to retry · N for a new random yard`, LOGICAL_W / 2, LOGICAL_H / 2 + 44);
  }
}

// ---------- Main loop ----------
let lastT = performance.now();
function frame(now) {
  const dt = Math.min((now - lastT) / 1000, 0.05); // clamp dt (tab switches etc.)
  lastT = now;

  const sub = 3, sdt = dt / sub;   // sub-step physics for stability
  for (let i = 0; i < sub; i++) step(sdt);

  // letterbox: black bars first (physical pixels), then map logical 1200x680
  // onto the screen via the view transform (identity on desktop)
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.fillStyle = "#000";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.setTransform(view.scale, 0, 0, view.scale, view.ox, view.oy);

  drawWorld();
  drawTruck();
  drawHUD();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);