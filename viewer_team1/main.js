// Team1 SLAM viewer: a second window on the same flight as the standard viewer (same websocket, read only).
// It draws only what our agent built or estimated (debug(): hud every tick, plan after each replan), never the
// map's truth files or the survivor's true position. Open while `python -m cavesim.run ... --wait` waits:
//   http://localhost:8000/viewer_team1/?ws=8765
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const Q = new URLSearchParams(location.search);
const WS_PORT = Q.get("ws") || "8765";
const REF_S = Number(Q.get("ref")) || 305;        // our median lap (s), the amber mark on the lap bar
const MISSION_S = 600;
const RES = 0.5;
const C = { amber: 0xffb020, cyan: 0x38e1d0, pink: 0xff4fa3, green: 0x59e08a, blue: 0x4c8dff, red: 0xff5a4f, text: 0xe6edf2 };
const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------- colour ramps
const lerpStops = (stops, t) => {
  t = Math.max(0, Math.min(1, t));
  const x = t * (stops.length - 1), i = Math.min(stops.length - 2, Math.floor(x)), f = x - i, a = stops[i], b = stops[i + 1];
  return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f].map((v) => v / 255);
};
const HEIGHT = [[61, 220, 132], [40, 200, 190], [58, 120, 255], [154, 90, 255]];
const SPEED = [[255, 90, 79], [255, 176, 32], [89, 224, 138]];
const css = (rgb) => `rgb(${rgb.map((v) => Math.round(v * 255)).join(",")})`;

// ---------------------------------------------------------------- scene
const renderer = new THREE.WebGLRenderer({ canvas: $("gl"), antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(window.devicePixelRatio);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x04060a);
scene.fog = new THREE.FogExp2(0x04060a, 0.006);
const camera = new THREE.PerspectiveCamera(60, 1, 0.1, 2000);
camera.up.set(0, 0, 1);
camera.position.set(-30, -30, 40);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
const resize = () => {
  renderer.setSize(innerWidth, innerHeight, false);
  for (const m of [globalThis.mapPts, globalThis.frontPts]) if (m) m.material.uniforms.scale.value = innerHeight / 2;
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
};
addEventListener("resize", resize);
resize();

// map: our rock voxels, coloured by height, a brighter band every 2 m (contour lines)
const vox = new Map();                    // "i,j,k" -> [x, y, z]
let zLo = 0, zHi = 10;
const mapGeo = new THREE.BufferGeometry();
// a round dot (crisp edge via alphaTest), so the cloud reads as rock, not as a grid of squares
const dotTex = (() => {
  const c = document.createElement("canvas"); c.width = c.height = 64;
  const g = c.getContext("2d"), r = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  r.addColorStop(0, "rgba(255,255,255,1)"); r.addColorStop(0.55, "rgba(235,235,235,1)"); r.addColorStop(1, "rgba(255,255,255,0)");
  g.fillStyle = r; g.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(c);
})();
const SUB = [[-0.17, -0.12, 0.1], [0.14, 0.16, -0.13], [0.05, -0.18, -0.02], [-0.12, 0.15, 0.16]];   // dots per voxel
// round dots sized in metres but never over maxPx on screen, none within NEAR_CUT m of the camera (in the chase
// view the rock right by the lens would cover the screen), fogged with distance like the rest of the scene
const NEAR_CUT = 3.0;
function dotMaterial(size, maxPx, tint) {
  return new THREE.ShaderMaterial({
    uniforms: { size: { value: size }, scale: { value: innerHeight / 2 }, maxPx: { value: maxPx },
                tint: { value: new THREE.Color(tint ?? 0xffffff) }, useTint: { value: tint != null ? 1 : 0 },
                fogCol: { value: new THREE.Color(0x04060a) }, fogD: { value: 0.006 }, nearCut: { value: NEAR_CUT } },
    vertexShader: `
      uniform float size, scale, maxPx, useTint, nearCut; uniform vec3 tint;
      attribute vec3 color; varying vec3 vC; varying float vD;
      void main() {
        vec4 mv = modelViewMatrix * vec4(position, 1.0);
        vD = -mv.z;
        gl_PointSize = vD < nearCut ? 0.0 : clamp(size * scale / vD, 1.5, maxPx);
        vC = useTint > 0.5 ? tint : color;
        gl_Position = projectionMatrix * mv;
      }`,
    fragmentShader: `
      uniform vec3 fogCol; uniform float fogD; varying vec3 vC; varying float vD;
      void main() {
        vec2 q = gl_PointCoord * 2.0 - 1.0; float r = dot(q, q);
        if (r > 1.0) discard;
        vec3 c = vC * (1.08 - 0.3 * r);                    // a touch of roundness
        float f = 1.0 - exp(-fogD * fogD * vD * vD);
        gl_FragColor = vec4(mix(c, fogCol, f), 1.0);
      }`,
  });
}
const mapPts = new THREE.Points(mapGeo, dotMaterial(0.36, 7.0));
scene.add(mapPts);
// contour lines: every 2 m of height, rock voxels of that layer joined to their touching neighbours
const contourGeo = new THREE.BufferGeometry();
const contour = new THREE.LineSegments(contourGeo, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.9 }));
contour.frustumCulled = false;
scene.add(contour);
globalThis.mapPts = mapPts;

// cave walls, built live from the LiDAR: every tick, each 0.5 m cell a return lands in for the first time gets the
// faces of its cube that look back toward the sensor, corners nudged by a fixed hash (shared corners move together,
// so the walls come out as faceted rock without cracks). The returns come in the simulator's frame; they are shifted
// by (our position estimate - the sensor's position) so they sit on our track and our map. Back faces are culled:
// from outside you look in through the roof (cutaway).
const LIVE_MAX = 1800000;                 // vertices (6 per face)
const livePos = new THREE.BufferAttribute(new Float32Array(LIVE_MAX * 3), 3).setUsage(THREE.DynamicDrawUsage);
const liveCol = new THREE.BufferAttribute(new Float32Array(LIVE_MAX * 3), 3).setUsage(THREE.DynamicDrawUsage);
const caveGeo = new THREE.BufferGeometry();
caveGeo.setAttribute("position", livePos);
caveGeo.setAttribute("color", liveCol);
caveGeo.setDrawRange(0, 0);
const caveMat = new THREE.MeshStandardMaterial({ vertexColors: true, flatShading: true, roughness: 0.92, metalness: 0.0,
  transparent: true, opacity: 0.16, depthWrite: false });   // faint: the dots and contour lines lead
const cave = new THREE.Mesh(caveGeo, caveMat);
cave.frustumCulled = false;
scene.add(cave);
let meshMode = true;                      // M: faint cave walls on / off (dots and contour lines always)
const liveVox = new Set();
let liveN = 0, liveDirty = -1;
const FACES = [                            // dir, 4 corners (unit cube offsets), counter-clockwise seen from the air
  [[1, 0, 0], [[1, 0, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1]]],
  [[-1, 0, 0], [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]]],
  [[0, 1, 0], [[0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]]],
  [[0, -1, 0], [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]]],
  [[0, 0, 1], [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]],
  [[0, 0, -1], [[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]]],
];
const jit = (x, y, z, s) => { const h = Math.sin(x * 12.9898 + y * 78.233 + z * 37.719 + s * 4.1) * 43758.5453; return (h - Math.floor(h) - 0.5) * 0.3; };
function addScan(L, truePos, ourPos) {
  const off = [ourPos[0] - truePos[0], ourPos[1] - truePos[1], ourPos[2] - truePos[2]];
  const P = livePos.array, Cc = liveCol.array, start = liveN;
  for (let i = 0; i + 2 < L.length; i += 3) {
    const x = L[i] + off[0], y = L[i + 1] + off[1], z = L[i + 2] + off[2];
    const a = Math.floor(x / RES), b = Math.floor(y / RES), c = Math.floor(z / RES), k = `${a},${b},${c}`;
    if (liveVox.has(k)) continue;
    liveVox.add(k);
    const zc = (c + 0.5) * RES;
    const tint = lerpStops(HEIGHT, (zc - zLo) / (zHi - zLo));           // the dots' height colours
    const band = ((zc % 2) + 2) % 2 < RES;
    const grain = 0.88 + 0.12 * ((((a * 7 + b * 13 + c * 3) % 5) + 5) % 5) / 4;
    const col = band ? tint.map((v) => Math.min(1, v * 1.2 + 0.25))      // the 2 m contour, painted on the wall
      : tint.map((v) => v * 0.72 * grain);
    const to = [ourPos[0] - (a + 0.5) * RES, ourPos[1] - (b + 0.5) * RES, ourPos[2] - zc];
    for (const [d, corners] of FACES) {
      if (d[0] * to[0] + d[1] * to[1] + d[2] * to[2] <= 0) continue;  // faces away from the sensor
      if (liveVox.has(`${a + d[0]},${b + d[1]},${c + d[2]}`)) continue;
      if (liveN + 6 > LIVE_MAX) return;
      const q = corners.map(([u, v, w]) => {
        const X = a + u, Y = b + v, Z = c + w;
        return [(X + jit(X, Y, Z, 0)) * RES, (Y + jit(X, Y, Z, 1)) * RES, (Z + jit(X, Y, Z, 2)) * RES];
      });
      for (const v of [q[0], q[1], q[2], q[0], q[2], q[3]]) { P.set(v, liveN * 3); Cc.set(col, liveN * 3); liveN += 1; }
    }
  }
  if (liveN > start) liveDirty = liveDirty < 0 ? start : Math.min(liveDirty, start);
}
function flushLive() {                    // once a frame: upload only the new faces
  if (liveDirty < 0) return;
  for (const at of [livePos, liveCol]) { at.clearUpdateRanges(); at.addUpdateRange(liveDirty * 3, (liveN - liveDirty) * 3); at.needsUpdate = true; }
  caveGeo.setDrawRange(0, liveN);
  liveDirty = -1;
}
function applyMeshMode() {
  cave.visible = meshMode;
  mapPts.visible = contour.visible = true;
}

const mapSphere = new THREE.Sphere();
let dotsStale = true;
function rebuildMap() {
  const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
  for (const p of vox.values()) for (let j = 0; j < 3; j++) { mn[j] = Math.min(mn[j], p[j]); mx[j] = Math.max(mx[j], p[j]); }
  if (!vox.size) return;
  zLo = mn[2]; zHi = Math.max(mx[2], mn[2] + 1);
  mapSphere.center.set((mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, (mn[2] + mx[2]) / 2);
  mapSphere.radius = Math.hypot(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]) / 2;
  dotsStale = true;
  scheduleDots();
  applyMeshMode();
  drawMiniBase();
}
let dotsTimer = 0, dotsLast = -1e9;
function scheduleDots() {                 // at most every 1.5 s, off the message handler
  if (dotsTimer) return;
  dotsTimer = setTimeout(() => { dotsTimer = 0; dotsLast = performance.now(); buildDots(); },
    Math.max(0, 1500 - (performance.now() - dotsLast)));
}
function buildDots() {
  const t0 = performance.now();
  dotsStale = false;
  const n = vox.size * SUB.length, pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
  let i = 0;
  for (const p of vox.values()) {
    let c = lerpStops(HEIGHT, (p[2] - zLo) / (zHi - zLo));
    const band = ((p[2] % 2) + 2) % 2 < RES;                       // one voxel layer every 2 m
    c = band ? c.map((v) => Math.min(1, v * 1.25 + 0.25)) : c.map((v) => v * 0.7);
    const h = ((p[0] * 73.1 + p[1] * 37.7 + p[2] * 19.3) % 1 + 1) % 1;  // fixed per voxel: no shimmer on rebuild
    for (let k = 0; k < SUB.length; k++) {
      const o = SUB[(k + Math.floor(h * 4)) % SUB.length];
      pos[i * 3] = p[0] + o[0]; pos[i * 3 + 1] = p[1] + o[1]; pos[i * 3 + 2] = p[2] + o[2];
      const sh = 0.85 + 0.3 * ((h + k * 0.37) % 1);                   // a little grain, like real returns
      col[i * 3] = Math.min(1, c[0] * sh); col[i * 3 + 1] = Math.min(1, c[1] * sh); col[i * 3 + 2] = Math.min(1, c[2] * sh);
      i += 1;
    }
  }
  const seg = [], segC = [];
  for (const [k, p] of vox) {
    if (((p[2] % 2) + 2) % 2 >= RES) continue;                   // only the contour layers
    const [a, b, c] = k.split(",").map(Number);
    const col = lerpStops(HEIGHT, (p[2] - zLo) / (zHi - zLo)).map((v) => Math.min(1, v * 1.3 + 0.3));
    for (const [da, db] of [[1, 0], [0, 1], [1, 1], [1, -1]]) {
      const q = vox.get(`${a + da},${b + db},${c}`);
      if (!q) continue;
      seg.push(p[0], p[1], p[2], q[0], q[1], q[2]);
      segC.push(...col, ...col);
    }
  }
  contourGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(seg), 3));
  contourGeo.setAttribute("color", new THREE.BufferAttribute(new Float32Array(segC), 3));
  mapGeo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  mapGeo.setAttribute("color", new THREE.BufferAttribute(col, 3));
  mapGeo.computeBoundingSphere();
  globalThis.dotsMs = performance.now() - t0;
}

// track: our own position every tick, coloured by speed; dashed on the way home
const TRACK_N = 12000;
const makeTrack = (dashed) => {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(TRACK_N * 3), 3));
  g.setAttribute("color", new THREE.BufferAttribute(new Float32Array(TRACK_N * 3), 3));
  g.setDrawRange(0, 0);
  const m = dashed ? new THREE.LineDashedMaterial({ vertexColors: true, dashSize: 0.8, gapSize: 0.5 })
    : new THREE.LineBasicMaterial({ vertexColors: true });
  const line = new THREE.Line(g, m);
  line.frustumCulled = false;
  scene.add(line);
  return { line, g, n: 0, dashed };
};
const trackOut = makeTrack(false), trackBack = makeTrack(true);
const track2d = [];                       // [x, y, back] for the minimap
function addTrack(tr, p, speed) {
  if (tr.n >= TRACK_N) return;
  tr.g.attributes.position.array.set(p, tr.n * 3);
  tr.g.attributes.color.array.set(lerpStops(SPEED, speed / 3), tr.n * 3);
  tr.n += 1;
  tr.g.setDrawRange(0, tr.n);
  tr.g.attributes.position.needsUpdate = tr.g.attributes.color.needsUpdate = true;
  if (tr.dashed && tr.n % 20 === 0) tr.line.computeLineDistances();
}

// plan: path (amber), carrot, goal, frontiers (cyan)
const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: C.amber, dashSize: 0.6, gapSize: 0.35 }));
pathLine.frustumCulled = false;
scene.add(pathLine);
const carrot = new THREE.Mesh(new THREE.SphereGeometry(0.22, 12, 8), new THREE.MeshBasicMaterial({ color: C.amber }));
scene.add(carrot);
const goal = new THREE.Mesh(new THREE.TorusGeometry(0.8, 0.07, 6, 32), new THREE.MeshBasicMaterial({ color: C.cyan }));
scene.add(goal);
const frontGeo = new THREE.BufferGeometry();
const frontPts = new THREE.Points(frontGeo, dotMaterial(0.5, 6.0, C.cyan));
scene.add(frontPts);
globalThis.frontPts = frontPts;
let fronts = [];

// drone: a slim quadcopter drawn 2.6x life size -- teardrop body with a cyan stripe, thin carbon arms, two-blade
// props in thin guards, green nose / red tail lights, the LiDAR puck underneath -- with a headlamp that lights the
// rock around it (the cave is dark), the command arrow and the detector fan (6 m, +-60 deg)
const drone = new THREE.Group();
const droneGoal = new THREE.Vector3();
const quad = new THREE.Group();
quad.scale.setScalar(2.6);
drone.add(quad);
const hemi = new THREE.HemisphereLight(0xbfd4ff, 0x3a2f28, 1.5);
scene.add(hemi);
const sun = new THREE.DirectionalLight(0xfff1dc, 1.2);
sun.position.set(0.4, -0.6, 1);
scene.add(sun);
const lamp = new THREE.PointLight(0xffe2b8, 60, 22, 1.6);       // headlamp
lamp.position.set(0.6, 0, 0.2);
drone.add(lamp);
const carbon = new THREE.MeshStandardMaterial({ color: 0x1b1f24, metalness: 0.4, roughness: 0.45 });
const bodyMat = new THREE.MeshStandardMaterial({ color: 0xf2f5f8, metalness: 0.25, roughness: 0.28 });
const accent = new THREE.MeshStandardMaterial({ color: 0x38e1d0, emissive: 0x38e1d0, emissiveIntensity: 0.6 });
const body = new THREE.Mesh(new THREE.CapsuleGeometry(0.055, 0.2, 6, 18), bodyMat);
body.rotation.z = Math.PI / 2;                                  // long axis forward
body.scale.set(1, 1, 0.55);
quad.add(body);
const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.012, 0.004), accent);
stripe.position.set(0, 0, 0.032);
quad.add(stripe);
const canopy = new THREE.Mesh(new THREE.SphereGeometry(0.035, 16, 10), new THREE.MeshStandardMaterial({ color: 0x0b1a24, metalness: 0.9, roughness: 0.1 }));
canopy.position.set(0.1, 0, 0.012);
canopy.scale.set(1.3, 0.9, 0.6);
quad.add(canopy);
const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.04, 0.04, 20), carbon);
puck.rotation.x = Math.PI / 2;
puck.position.z = -0.045;                                       // the LiDAR hangs under the body
quad.add(puck);
const props = [];
for (let k = 0; k < 4; k++) {
  const a = Math.PI / 4 + k * Math.PI / 2, L = 0.27, x = Math.cos(a) * L, y = Math.sin(a) * L;
  const armM = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.012, L, 10), carbon);
  armM.position.set(x / 2, y / 2, 0);
  armM.rotation.z = a - Math.PI / 2;
  quad.add(armM);
  const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.026, 0.03, 16), carbon);
  motor.rotation.x = Math.PI / 2;
  motor.position.set(x, y, 0.012);
  quad.add(motor);
  const disc = new THREE.Mesh(new THREE.CircleGeometry(0.115, 32), new THREE.MeshBasicMaterial({ color: 0xcfefff,
    transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false }));
  disc.position.set(x, y, 0.03);
  quad.add(disc);
  const blade = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.014, 0.003), new THREE.MeshStandardMaterial({ color: 0xe9eef2 }));
  blade.position.set(x, y, 0.031);
  quad.add(blade);
  props.push(blade);
  const guard = new THREE.Mesh(new THREE.TorusGeometry(0.125, 0.004, 6, 40), carbon);   // prop guards (the frame has them)
  guard.position.set(x, y, 0.03);
  quad.add(guard);
  const led = new THREE.Mesh(new THREE.SphereGeometry(0.012, 8, 6), new THREE.MeshBasicMaterial({ color: x > 0 ? C.green : C.red }));
  led.position.set(x, y, -0.008);
  quad.add(led);
}
const halo = new THREE.Sprite(new THREE.SpriteMaterial({ map: dotTex, color: 0xffe7b0, transparent: true, opacity: 0.22, depthWrite: false }));
halo.scale.setScalar(2.0);
drone.add(halo);
const fanGeo = new THREE.CircleGeometry(6, 32, -Math.PI / 3, 2 * Math.PI / 3);
const fan = new THREE.Mesh(fanGeo, new THREE.MeshBasicMaterial({ color: C.pink, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false }));
drone.add(fan);
scene.add(drone);
// safety zones the agent keeps round itself, as wire spheres (three rings each), drawn through the rock:
// 0.5 m RED_M (rock this close pushes us off), 1.0 m TIGHT_M (at most 2 m/s across), 1.2 m YELLOW_M (turbulence:
// closing speed capped). A zone lights up while the nearest rock is inside it.
const ZONES = [[0.5, 0xff4a4a], [1.0, 0xff9a3c], [1.2, 0xffe066]];
const hitbox = new THREE.Group();
const zoneMats = ZONES.map(([r, c]) => {
  const m = new THREE.LineBasicMaterial({ color: c, transparent: true, opacity: 0.7, depthTest: false });
  const pts = [];
  for (let i = 0; i <= 96; i++) { const a = (i / 96) * Math.PI * 2; pts.push(new THREE.Vector3(Math.cos(a) * r, Math.sin(a) * r, 0)); }
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  for (const [rx, ry] of [[0, 0], [Math.PI / 2, 0], [Math.PI / 2, Math.PI / 2]]) {
    const ring = new THREE.Line(g, m);
    ring.rotation.set(rx, ry, 0);
    ring.renderOrder = 10;
    hitbox.add(ring);
  }
  return m;
});
scene.add(hitbox);
const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, C.text, 0.5, 0.3);
scene.add(arrow);

// survivor (estimate or detector fix) with the error circle, and the base
const surv = new THREE.Mesh(new THREE.OctahedronGeometry(0.7), new THREE.MeshBasicMaterial({ color: C.pink, transparent: true }));
scene.add(surv);
const ring = new THREE.Mesh(new THREE.RingGeometry(0.97, 1, 96), new THREE.MeshBasicMaterial({ color: C.pink, transparent: true, opacity: 0.45, side: THREE.DoubleSide }));
scene.add(ring);
const base = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 0.15), new THREE.MeshBasicMaterial({ color: C.green }));
scene.add(base);
[surv, ring, base, goal, carrot, drone, arrow].forEach((o) => (o.visible = false));

// ---------------------------------------------------------------- state from the sim
const S = { t: 0, hud: null, phase: "", found: null, done: null, map: "", yaw: 0, vel: [0, 0, 0], battery: 1,
            lidar: null, truePos: null, segs: [], events: [], lastNearToast: -99 };

function onState(msg) {
  const d = msg.drones && msg.drones[0];
  if (!d) return;
  S.t = msg.t;
  S.yaw = d.odom_yaw ?? d.yaw;
  S.vel = d.vel || S.vel;
  S.battery = d.battery ?? S.battery;
  S.truePos = d.pos;                       // only to put this sweep's returns around the sensor (polar plot)
  if (d.lidar) S.lidar = d.lidar;
  const hp = d.debug && d.debug.hud && d.debug.hud.pos;
  if (d.lidar && hp && d.pos) addScan(d.lidar, d.pos, hp);
  const dbg = d.debug || {};
  if (dbg.plan) onPlan(dbg.plan);
  if (dbg.path && dbg.path.length > 1) {
    pathLine.geometry.setFromPoints(dbg.path.map((p) => new THREE.Vector3(...p)));
    pathLine.computeLineDistances();
    pathLine.visible = true;
  } else pathLine.visible = false;
  if (dbg.goal) { goal.position.set(...dbg.goal); goal.visible = true; } else goal.visible = false;
  if (dbg.hud) onHud(dbg.hud, d);
  if (d.status === "landed" || d.status === "crashed") setPhase(d.status === "landed" ? "done" : "crashed");
}

function onPlan(plan) {
  const [lo, hi] = [plan.lo, plan.hi];
  for (const [k] of vox) {                 // the window is re-read whole: drop what it no longer holds
    const c = k.split(",").map(Number);
    if (c[0] >= lo[0] && c[0] <= hi[0] && c[1] >= lo[1] && c[1] <= hi[1] && c[2] >= lo[2] && c[2] <= hi[2]) vox.delete(k);
  }
  const v = plan.vox;
  for (let i = 0; i < v.length; i += 3) vox.set(`${v[i]},${v[i + 1]},${v[i + 2]}`, [(v[i] + 0.5) * RES, (v[i + 1] + 0.5) * RES, (v[i + 2] + 0.5) * RES]);
  fronts = plan.front || [];
  frontGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(fronts.flat()), 3));
  frontGeo.computeBoundingSphere();
  rebuildMap();
}

function onHud(h, d) {
  S.hud = h;
  if (!h.pos) return;
  const p = h.pos;
  const speed = Math.hypot(...S.vel);
  addTrack(h.phase === "back" || h.phase === "home" ? trackBack : trackOut, p, speed);
  if (S.t - (track2d.at(-1)?.[3] ?? -1) >= 0.5) track2d.push([p[0], p[1], h.phase === "back" || h.phase === "home", S.t]);
  droneGoal.set(...p);
  if (!drone.visible) drone.position.copy(droneGoal);
  drone.visible = true;
  const v = new THREE.Vector3(...h.v);
  arrow.setDirection(v.length() > 1e-3 ? v.clone().normalize() : new THREE.Vector3(1, 0, 0));
  arrow.setLength(Math.max(0.3, v.length() * 1.6), 0.45, 0.28);
  arrow.visible = true;
  if (h.carrot) { carrot.position.set(...h.carrot); carrot.visible = true; } else carrot.visible = false;
  if (h.base) { base.position.set(h.base[0], h.base[1], h.base[2]); base.visible = true; }
  const fix = h.survivor;
  const s = fix || h.target;
  if (s) {
    surv.position.set(...s);
    surv.material.opacity = fix ? 1 : 0.55;
    surv.visible = true;
    ring.visible = !fix && h.terr > 0;
    if (ring.visible) { ring.position.set(...s); ring.scale.setScalar(h.terr); }
  }
  if (fix && S.found == null) {
    S.found = S.t;
    S.events.push([S.t, "생존자 발견"]);
    toast(`생존자 발견 — ${S.t.toFixed(1)} s`, "pink", 5000);
    cinematicEvent();
  }
  setPhase(h.phase);
  if (h.near != null && h.near < 1.2 && S.t - S.lastNearToast > 4) {
    S.lastNearToast = S.t;
    toast(`벽 ${h.near.toFixed(1)} m · 난류 구역 — 감속`, "red", 2200);
  }
}

const PHASE_KO = { enter: "진입", explore: "탐색", back: "귀환", home: "착륙", done: "완료", crashed: "추락" };
const PHASE_COL = { enter: "#3ccfa0", explore: "#ffb020", back: "#4c8dff", home: "#59e08a", done: "#59e08a", crashed: "#ff5a4f" };
function setPhase(p) {
  if (!p || p === S.phase) return;
  if (S.phase === "done" || S.phase === "crashed") return;
  S.phase = p;
  S.segs.push([p, S.t]);
  if (p === "back") toast("귀환 시작 — 지도 고정, 스캔 매칭", "amber", 3500);
  if (p === "home") toast("기지 위 — 착륙", "amber", 3000);
  if (p === "done") { S.events.push([S.t, "착륙"]); cinematicEvent(); }
  if (p === "crashed") toast("추락", "red", 10000);
  const order = ["enter", "explore", "found", "back", "home", "done"];
  const now = p === "explore" && S.found != null ? "found" : p;
  const at = order.indexOf(now);
  document.querySelectorAll("#chips span").forEach((el) => {
    const i = order.indexOf(el.dataset.p);
    el.className = i < at ? "done" : i === at ? "now" : "";
  });
}

function toast(text, cls = "", ms = 2500) {
  const key = text.replace(/[0-9.]+/g, "#");                   // one at a time per kind (the wall warning repeats)
  document.querySelectorAll("#toasts .toast").forEach((o) => { if (o.dataset.key === key) o.remove(); });
  const el = document.createElement("div");
  el.dataset.key = key;
  el.className = `toast ${cls}`;
  el.textContent = text;
  $("toasts").prepend(el);
  setTimeout(() => { el.style.opacity = 0; setTimeout(() => el.remove(), 700); }, ms);
}

// ---------------------------------------------------------------- HUD panels
const fmt = (s) => `${String(Math.floor(s / 60)).padStart(2, "0")}:${(s % 60).toFixed(1).padStart(4, "0")}`;
const dist = (a, b) => (a && b ? Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) : null);
$("lapref").style.left = `${(REF_S / MISSION_S) * 100}%`;
$("lapref-l").textContent = `우리 중앙값 ${REF_S} s`;

function updatePanels() {
  const t = S.done?.lap ?? S.t;
  $("lap").textContent = fmt(t);
  $("lapfill").style.width = `${Math.min(100, (t / MISSION_S) * 100)}%`;
  $("lapgoal").textContent = S.done ? (S.done.ok ? "구조 완료" : "실패") : `미션 ${S.t.toFixed(0)} / ${MISSION_S} s`;
  const speed = Math.hypot(...S.vel);
  $("spd").textContent = speed.toFixed(2);
  $("spdbar").style.width = `${Math.min(100, (speed / 3) * 100)}%`;
  $("spdbar").classList.toggle("alert", speed >= 2);
  $("vz").textContent = `${S.vel[2] >= 0 ? "+" : ""}${S.vel[2].toFixed(2)} m/s`;
  $("bat").textContent = Math.round(S.battery * 100);
  $("batbar").style.width = `${S.battery * 100}%`;
  const h = S.hud;
  if (!h) return;
  $("vcmd").textContent = h.v ? Math.hypot(...h.v).toFixed(1) : "-";
  $("near").textContent = h.near == null ? "-" : Math.min(h.near, 99).toFixed(2);
  $("nearbar").style.width = `${h.near == null ? 100 : Math.min(100, (h.near / 5) * 100)}%`;
  $("nearbar").classList.toggle("alert", h.near != null && h.near < 1.2);
  $("fwd").textContent = h.fwd == null || h.fwd > 50 ? "열림" : `${h.fwd.toFixed(1)} m`;
  $("rd").textContent = h.rd == null || h.rd > 50 ? "-" : `${h.rd.toFixed(1)} m`;
  const ds = dist(h.pos, h.survivor || h.target);
  $("dsurv").textContent = ds == null ? "-" : `${ds.toFixed(0)} m${h.survivor ? " (발견)" : ""}`;
  $("dhome").textContent = h.base ? `${dist(h.pos, h.base).toFixed(0)} m` : "-";
  $("nvox").textContent = `${vox.size.toLocaleString()} 칸`;
  $("nfront").textContent = `${fronts.length}`;
  $("kind").textContent = { frontier: "프런티어", target: "생존자 지점", search: "주변 수색", home: "기지", "home*": "기지 (지도 경로)" }[h.kind] || h.kind || "-";
  $("sub").textContent = `${S.map} · ${PHASE_KO[S.phase] || ""}`;
}

// polar plot of this sweep around the sensor, nose up; red ring = 1.2 m turbulence line
const pc = $("polar").getContext("2d");
function drawPolar() {
  const W = 200, c = W / 2, maxR = 8, k = (c - 8) / maxR;
  pc.clearRect(0, 0, W, W);
  pc.strokeStyle = "rgba(255,255,255,.1)";
  for (const r of [2, 4, 6, 8]) { pc.beginPath(); pc.arc(c, c, r * k, 0, 7); pc.stroke(); }
  pc.setLineDash([3, 2]); pc.strokeStyle = "#ff5a4f";
  pc.beginPath(); pc.arc(c, c, 1.2 * k, 0, 7); pc.stroke(); pc.setLineDash([]);
  if (!S.lidar || !S.truePos) return;
  const L = S.lidar, p = S.truePos, cy = Math.cos(-S.yaw), sy = Math.sin(-S.yaw);
  let best = [99, 0];
  for (let i = 0; i < L.length; i += 3) {
    const dz = L[i + 2] - p[2];
    if (Math.abs(dz) > 1.0) continue;                  // a slice at our height
    const dx = L[i] - p[0], dy = L[i + 1] - p[1];
    const fx = dx * cy - dy * sy, fy = dx * sy + dy * cy;  // body frame: x forward, y left
    const r = Math.hypot(fx, fy);
    if (r > maxR) continue;
    if (r < best[0]) best = [r, Math.atan2(fy, fx)];
    pc.fillStyle = css(lerpStops(SPEED, r / 6));
    pc.fillRect(c - fy * k - 1, c - fx * k - 1, 2, 2);
  }
  pc.fillStyle = "#e6edf2";
  pc.beginPath(); pc.moveTo(c, c - 7); pc.lineTo(c + 5, c + 5); pc.lineTo(c, c + 2); pc.lineTo(c - 5, c + 5); pc.fill();
  const deg = (best[1] * 180) / Math.PI;
  const side = Math.abs(deg) < 45 ? "앞" : Math.abs(deg) > 135 ? "뒤" : deg > 0 ? "왼쪽" : "오른쪽";
  $("nearest-dir").textContent = best[0] < 99 ? `최근접 ${best[0].toFixed(1)} m · ${side}` : "";
}

// minimap: the map drawn once per replan into an offscreen canvas, the moving parts on top every frame
const mini = $("minimap").getContext("2d");
const miniBase = document.createElement("canvas");
miniBase.width = 360; miniBase.height = 240;
let MB = null;                                       // [x0, y0, scale]
function drawMiniBase() {
  if (!vox.size) return;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const p of vox.values()) { x0 = Math.min(x0, p[0]); x1 = Math.max(x1, p[0]); y0 = Math.min(y0, p[1]); y1 = Math.max(y1, p[1]); }
  const s = Math.min(348 / (x1 - x0 + 1), 228 / (y1 - y0 + 1));
  MB = [x0 - (360 / s - (x1 - x0)) / 2, y0 - (240 / s - (y1 - y0)) / 2, s];
  const g = miniBase.getContext("2d");
  g.fillStyle = "#06080b"; g.fillRect(0, 0, 360, 240);
  for (const p of vox.values()) {
    g.fillStyle = css(lerpStops(HEIGHT, (p[2] - zLo) / (zHi - zLo)).map((v) => v * 0.75));
    const [u, w] = toMini(p);
    g.fillRect(u, w, Math.max(1, RES * s), Math.max(1, RES * s));
  }
}
const toMini = (p) => [(p[0] - MB[0]) * MB[2], 240 - (p[1] - MB[1]) * MB[2]];
function drawMini() {
  if (!MB) return;
  mini.drawImage(miniBase, 0, 0);
  mini.fillStyle = "#38e1d0";
  for (const f of fronts) { const [u, w] = toMini(f); mini.fillRect(u - 1, w - 1, 2, 2); }
  mini.lineWidth = 1.6;
  for (const back of [false, true]) {
    mini.strokeStyle = back ? "rgba(76,141,255,.75)" : "#4c8dff";
    mini.setLineDash(back ? [3, 2] : []);
    mini.beginPath();
    let first = true;
    for (const q of track2d) {
      if (q[2] !== back) { first = true; continue; }
      const [u, w] = toMini(q);
      if (first) mini.moveTo(u, w); else mini.lineTo(u, w);
      first = false;
    }
    mini.stroke();
  }
  mini.setLineDash([]);
  if (pathLine.visible) {
    const a = pathLine.geometry.attributes.position.array;
    mini.strokeStyle = "#ffb020"; mini.setLineDash([3, 2]); mini.beginPath();
    for (let i = 0; i < a.length; i += 3) { const [u, w] = toMini([a[i], a[i + 1]]); i ? mini.lineTo(u, w) : mini.moveTo(u, w); }
    mini.stroke(); mini.setLineDash([]);
  }
  const h = S.hud;
  if (!h) return;
  if (h.base) { const [u, w] = toMini(h.base); mini.fillStyle = "#59e08a"; mini.fillRect(u - 3, w - 3, 6, 6); }
  const s = h.survivor || h.target;
  if (s) {
    const [u, w] = toMini(s);
    mini.fillStyle = "#ff4fa3";
    mini.beginPath(); mini.moveTo(u, w - 5); mini.lineTo(u + 5, w); mini.lineTo(u, w + 5); mini.lineTo(u - 5, w); mini.fill();
    if (!h.survivor && h.terr > 0) { mini.strokeStyle = "rgba(255,79,163,.6)"; mini.beginPath(); mini.arc(u, w, h.terr * MB[2], 0, 7); mini.stroke(); }
  }
  if (h.pos) {
    const [u, w] = toMini(h.pos);
    mini.save(); mini.translate(u, w); mini.rotate(-S.yaw);
    mini.fillStyle = "rgba(56,225,208,.2)"; mini.beginPath(); mini.arc(0, 0, 7, 0, 7); mini.fill();
    mini.fillStyle = "#38e1d0"; mini.beginPath(); mini.moveTo(6, 0); mini.lineTo(-4, -4); mini.lineTo(-2, 0); mini.lineTo(-4, 4); mini.fill();
    mini.restore();
  }
}

// timeline: phase bands and events over the mission
function drawTimeline() {
  const W = $("tl").clientWidth, span = Math.max(MISSION_S, S.t), x = (t) => (t / span) * W;
  const html = [];
  S.segs.forEach(([p, t0], i) => {
    const t1 = i + 1 < S.segs.length ? S.segs[i + 1][1] : S.done?.lap ?? S.t;
    html.push(`<div class="seg" style="left:${x(t0)}px;width:${Math.max(2, x(t1) - x(t0) - 2)}px;background:${PHASE_COL[p] || "#888"}">${PHASE_KO[p] || p}</div>`);
  });
  S.events.forEach(([t, label]) => html.push(`<div class="ev" style="left:${x(t)}px">${label} ${t.toFixed(0)} s</div>`));
  $("tl").innerHTML = html.join("");
  $("tlnow").style.left = `${10 + x(S.done?.lap ?? S.t)}px`;
}

// ---------------------------------------------------------------- camera: 1 chase, 2 overview, 3 top, C auto
let camMode = "chase", auto = true, autoUntil = 0;
addEventListener("keydown", (e) => {
  if (e.key === "1") { camMode = "chase"; auto = false; }
  if (e.key === "2") {
    camMode = "overview"; auto = false;
    const bs = mapSphere.radius ? mapSphere : null;   // step back to see the whole map
    if (bs) { camera.position.set(bs.center.x + bs.radius, bs.center.y - bs.radius, bs.center.z + bs.radius * 0.9); controls.target.copy(bs.center); }
  }
  if (e.key === "3") { camMode = "top"; auto = false; }
  if (e.key === "m" || e.key === "M") { meshMode = !meshMode; applyMeshMode(); toast(meshMode ? "동굴 벽 켬" : "동굴 벽 끔", "", 1200); }
  if (e.key === "h" || e.key === "H") { hitbox.visible = !hitbox.visible; toast(hitbox.visible ? "안전 구역 켬" : "안전 구역 끔", "", 1200); }
  if (e.key === "c" || e.key === "C") { auto = !auto; toast(auto ? "카메라 자동" : "카메라 수동", "", 1200); }
});
function cinematicEvent() { if (auto) autoUntil = performance.now() + 6000; }
const camGoal = new THREE.Vector3(), lookGoal = new THREE.Vector3();
function updateCamera(k = 0.1) {
  const h = S.hud;
  let mode = camMode;
  if (auto) mode = performance.now() < autoUntil || S.done ? "overview" : "chase";
  controls.enabled = mode === "overview";
  const near = mode === "chase" ? 4.0 : 0.1;          // chase: cut away the rock between the lens and the drone
  if (camera.near !== near) { camera.near = near; camera.updateProjectionMatrix(); }
  if (!h || !h.pos) return;
  const p = drone.position;                           // the smoothed drone, not the last state
  if (mode === "chase") {
    const yaw = drone.rotation.z, f = new THREE.Vector3(Math.cos(yaw), Math.sin(yaw), 0);
    camGoal.copy(p).addScaledVector(f, -6.5).add(new THREE.Vector3(0, 0, 3.0));
    lookGoal.copy(p).addScaledVector(f, 5);
    camera.position.lerp(camGoal, k * 0.5);
    controls.target.lerp(lookGoal, k);
    camera.lookAt(controls.target);
  } else if (mode === "top") {
    camGoal.copy(p).add(new THREE.Vector3(0, -0.01, 70));
    camera.position.lerp(camGoal, 0.08);
    controls.target.lerp(p, 0.1);
    camera.lookAt(controls.target);
  } else {
    if (mapSphere.radius) {
      const bs = mapSphere;
      controls.target.lerp(bs.center, 0.03);
      if (auto) {                                   // slow orbit around the whole map
        const a = performance.now() / 12000;
        camGoal.set(bs.center.x + Math.cos(a) * bs.radius * 1.4, bs.center.y + Math.sin(a) * bs.radius * 1.4, bs.center.z + bs.radius * 0.9);
        camera.position.lerp(camGoal, 0.02);
      }
    }
    controls.update();
  }
}

// ---------------------------------------------------------------- websocket
function connect() {
  const ws = new WebSocket(`ws://${location.hostname || "localhost"}:${WS_PORT}`);
  ws.onopen = () => { ws.send(JSON.stringify({ cmd: "viewer" })); $("sub").textContent = "연결됨 · 비행 대기"; };
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.type === "init") S.map = msg.map;
    else if (msg.type === "history") msg.states.forEach(onState);
    else if (msg.type === "state") onState(msg);
    else if (msg.type === "done") {
      const sc = msg.score || {};
      const lap = sc.laps_s ? Object.values(sc.laps_s)[0] : null;
      S.done = { ok: lap != null, lap: lap ?? S.t };
      setPhase(lap != null ? "done" : "crashed");
      toast(lap != null ? `구조 완료 — 랩 타임 ${lap.toFixed(1)} s` : "미션 실패", lap != null ? "pink" : "red", 60000);
    }
  };
  ws.onclose = () => { $("sub").textContent = "연결 끊김 · 다시 시도"; setTimeout(connect, 2000); };
}
connect();

let lastPanel = 0, lastFrame = 0;
function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min(0.1, (now - lastFrame) / 1000 || 0.016);
  lastFrame = now;
  const k = 1 - Math.exp(-dt * 10);                       // ease toward the last state (10 states/s)
  drone.position.lerp(droneGoal, k);
  const dy = Math.atan2(Math.sin(S.yaw - drone.rotation.z), Math.cos(S.yaw - drone.rotation.z));
  drone.rotation.z += dy * k;
  arrow.position.copy(drone.position);
  hitbox.position.copy(drone.position);
  hitbox.rotation.z = drone.rotation.z;
  const nr = S.hud && S.hud.near;
  ZONES.forEach(([r], i) => { zoneMats[i].opacity = nr != null && nr < r ? 1.0 : 0.7; });
  updateCamera(k);
  flushLive();
  for (const b of props) b.rotation.z += 0.9;               // props spin
  if (now - lastPanel > 100) { lastPanel = now; updatePanels(); drawPolar(); drawMini(); drawTimeline(); }
  renderer.render(scene, camera);
}
requestAnimationFrame(frame);
