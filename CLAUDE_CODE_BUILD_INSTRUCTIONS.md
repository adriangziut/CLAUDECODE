# DEPIX PARAMETRIC RENDERER — CLAUDE CODE BUILD INSTRUCTIONS

## What to build

A browser-based 3D car renderer with physically-based materials, parametric constraint editing, and Catmull-Clark subdivision surfaces. The user loads a GLB car model, clicks on surfaces to define named dimensions, and drags sliders to deform the mesh while maintaining physical accuracy. This is an MVP — no multi-agent orchestration yet, just the core rendering and editing mathematics running in a single app.

## Tech stack

- **Frontend**: React 19 + TypeScript + Vite
- **3D engine**: Three.js (latest, use ES modules via npm, not CDN)
- **GLB loading**: Three.js GLTFLoader + DRACOLoader
- **Styling**: Tailwind CSS + shadcn/ui
- **No backend needed for MVP** — everything runs client-side

## Project structure

```
depix-renderer/
  src/
    main.tsx
    App.tsx
    components/
      Viewport.tsx          # Three.js canvas + renderer
      FeatureTree.tsx        # Left panel: construction tree + constraints
      MaterialPanel.tsx      # Right panel: paint, finish, lighting
      Toolbar.tsx            # Top bar: mode selection
      ConstraintSlider.tsx   # Individual constraint with slider
    engine/
      Renderer.ts           # Three.js setup, lighting, shadows, tone mapping
      SceneManager.ts       # Model loading, auto-framing, ground plane
      MaterialSystem.ts     # PBR materials, paint colours, finish presets
      SubdivisionEngine.ts  # Catmull-Clark subdivision (full implementation below)
      ConstraintSystem.ts   # Click-to-define dimensions, slider deformation
      DeformationEngine.ts  # Vertex displacement with constraint influence
      MeasurementTool.ts    # Point-to-point measurement with visual lines
      CameraControls.ts     # Orbit, pan, zoom (custom, not OrbitControls)
    math/
      brdf.ts               # Cook-Torrance, GGX, Schlick Fresnel
      subdivision.ts        # Catmull-Clark core algorithm
      sdf.ts                # Signed distance functions (future use)
    types/
      index.ts              # TypeScript interfaces
```

## Core mathematics to implement

### 1. Catmull-Clark subdivision

This is the geometry engine. It takes a coarse control cage and produces a smooth surface.

```typescript
interface ControlCage {
  vertices: [number, number, number][];
  faces: number[][];     // quads (4 indices per face)
  creases?: { edge: [number, number]; sharpness: number }[];
}

function subdivide(cage: ControlCage, levels: number): { vertices: number[][]; faces: number[][] } {
  let V = cage.vertices.map(v => [...v]);
  let F = cage.faces.map(f => [...f]);

  for (let L = 0; L < levels; L++) {
    const origCount = V.length;

    // Step 1: Face points — average of all vertices in each face
    const facePoints: number[][] = [];
    const fpStart = V.length;
    for (const face of F) {
      const fp = [0, 0, 0];
      for (const vi of face) {
        fp[0] += V[vi][0]; fp[1] += V[vi][1]; fp[2] += V[vi][2];
      }
      const n = face.length;
      facePoints.push([fp[0]/n, fp[1]/n, fp[2]/n]);
      V.push([fp[0]/n, fp[1]/n, fp[2]/n]);
    }

    // Step 2: Edge points — average of edge endpoints + adjacent face points
    const edgeKey = (a: number, b: number) => a < b ? `${a},${b}` : `${b},${a}`;
    const edgeFaces: Record<string, number[]> = {};
    F.forEach((face, fi) => {
      for (let i = 0; i < face.length; i++) {
        const k = edgeKey(face[i], face[(i+1) % face.length]);
        if (!edgeFaces[k]) edgeFaces[k] = [];
        edgeFaces[k].push(fi);
      }
    });

    const edgePointIndex: Record<string, number> = {};
    for (const k in edgeFaces) {
      const [a, b] = k.split(',').map(Number);
      const adj = edgeFaces[k];
      let ep: number[];
      if (adj.length === 2) {
        // Interior edge: average of endpoints + adjacent face points
        ep = [
          (V[a][0] + V[b][0] + facePoints[adj[0]][0] + facePoints[adj[1]][0]) / 4,
          (V[a][1] + V[b][1] + facePoints[adj[0]][1] + facePoints[adj[1]][1]) / 4,
          (V[a][2] + V[b][2] + facePoints[adj[0]][2] + facePoints[adj[1]][2]) / 4,
        ];
      } else {
        // Boundary edge: midpoint
        ep = [(V[a][0]+V[b][0])/2, (V[a][1]+V[b][1])/2, (V[a][2]+V[b][2])/2];
      }
      edgePointIndex[k] = V.length;
      V.push(ep);
    }

    // Step 3: Move original vertices
    const vertFaces: Record<number, number[]> = {};
    const vertEdges: Record<number, string[]> = {};
    F.forEach((face, fi) => {
      for (const v of face) {
        if (!vertFaces[v]) vertFaces[v] = [];
        vertFaces[v].push(fi);
      }
    });
    for (const k in edgeFaces) {
      const [a, b] = k.split(',').map(Number);
      for (const v of [a, b]) {
        if (!vertEdges[v]) vertEdges[v] = [];
        vertEdges[v].push(k);
      }
    }

    for (let v = 0; v < origCount; v++) {
      if (!vertFaces[v]) continue;
      const aF = vertFaces[v];
      const aE = vertEdges[v] || [];
      const n = aF.length;

      // F = average of adjacent face points
      const Fp = [0, 0, 0];
      for (const fi of aF) {
        Fp[0] += facePoints[fi][0]; Fp[1] += facePoints[fi][1]; Fp[2] += facePoints[fi][2];
      }
      Fp[0] /= n; Fp[1] /= n; Fp[2] /= n;

      // R = average of adjacent edge midpoints
      const Rp = [0, 0, 0];
      for (const ek of aE) {
        const [a, b] = ek.split(',').map(Number);
        const o = a === v ? b : a;
        Rp[0] += (V[v][0] + V[o][0]) / 2;
        Rp[1] += (V[v][1] + V[o][1]) / 2;
        Rp[2] += (V[v][2] + V[o][2]) / 2;
      }
      const en = aE.length;
      Rp[0] /= en; Rp[1] /= en; Rp[2] /= en;

      // New position: (F + 2R + (n-3)P) / n
      V[v] = [
        (Fp[0] + 2*Rp[0] + (n-3)*V[v][0]) / n,
        (Fp[1] + 2*Rp[1] + (n-3)*V[v][1]) / n,
        (Fp[2] + 2*Rp[2] + (n-3)*V[v][2]) / n,
      ];
    }

    // Step 4: Create new quad faces
    const newFaces: number[][] = [];
    F.forEach((face, fi) => {
      const fp = fpStart + fi;
      for (let i = 0; i < face.length; i++) {
        const v = face[i];
        const vNext = face[(i+1) % face.length];
        const vPrev = face[(i-1+face.length) % face.length];
        newFaces.push([v, edgePointIndex[edgeKey(v, vNext)], fp, edgePointIndex[edgeKey(vPrev, v)]]);
      }
    });
    F = newFaces;
  }

  return { vertices: V, faces: F };
}
```

### 2. Cook-Torrance BRDF (for material system reference)

The PBR material model. Three.js MeshStandardMaterial implements this internally, but understanding the maths matters for the material panel and for the future agent system.

```
// The rendering equation (what Three.js evaluates per pixel):
// L_o(p, w_o) = L_e + integral[ f_r(p, w_i, w_o) * L_i(p, w_i) * (n . w_i) dw_i ]

// Cook-Torrance microfacet BRDF:
// f_r = kD * f_lambert + kS * (D * F * G) / (4 * (n.w_o) * (n.w_i))

// GGX Normal Distribution Function:
// D(h) = alpha^2 / (pi * ((n.h)^2 * (alpha^2 - 1) + 1)^2)
// where alpha = roughness^2

// Schlick Fresnel Approximation:
// F(theta) = F0 + (1 - F0) * (1 - cos(theta))^5
// F0 for dielectrics (plastic, paint) ~ 0.04
// F0 for metals (chrome, aluminium) ~ 0.7-1.0
// F0 = mix(0.04, albedo, metalness)  // Disney metallic workflow

// Smith Geometry Function (GGX):
// G(l, v, h) = G1(l) * G1(v)
// G1(v) = (n.v) / ((n.v)(1 - k) + k)
// k = (roughness + 1)^2 / 8  (for direct lighting)

// Three-layer automotive paint model (unique to this system):
// Layer 1 — Base coat: Lambertian diffuse with pigment colour
// Layer 2 — Metallic flake: micro-facet Fresnel with random flake normals
// Layer 3 — Clearcoat: GGX specular, IOR ~ 1.5, roughness ~ 0.03-0.1
//   Clearcoat Fresnel: F0 = ((1.5 - 1) / (1.5 + 1))^2 = 0.04
//   Kelemen visibility: V(l,h) = 1 / (4 * (l.h)^2)
```

### 3. Constraint-based deformation

The Bench-style workflow: click two points on the model, define a named dimension, drag a slider to deform.

```typescript
interface Constraint {
  id: number;
  name: string;
  pointA: THREE.Vector3;
  pointB: THREE.Vector3;
  baseDist: number;       // original distance
  currentDist: number;    // slider value
  axis: 'x' | 'y' | 'z'; // dominant deformation axis
  direction: THREE.Vector3;
  color: string;
}

// Store original vertex positions when model loads
const originalPositions: Map<string, Float32Array> = new Map();

// When constraint slider changes, deform affected vertices
function applyConstraintDeformation(
  mesh: THREE.Mesh,
  constraints: Constraint[],
  globalDeform: { dx: number; dy: number; dz: number; taperF: number; taperR: number; roof: number }
) {
  const orig = originalPositions.get(mesh.uuid);
  if (!orig) return;

  const pos = mesh.geometry.attributes.position;
  const arr = pos.array as Float32Array;

  // Get mesh bounds for normalisation
  let minZ = Infinity, maxZ = -Infinity, maxY = -Infinity;
  for (let i = 0; i < orig.length; i += 3) {
    if (orig[i+2] < minZ) minZ = orig[i+2];
    if (orig[i+2] > maxZ) maxZ = orig[i+2];
    if (orig[i+1] > maxY) maxY = orig[i+1];
  }
  const zRange = maxZ - minZ || 1;
  const midZ = (minZ + maxZ) / 2;

  for (let i = 0; i < orig.length; i += 3) {
    let x = orig[i] * globalDeform.dx;
    let y = orig[i+1] * globalDeform.dy;
    let z = orig[i+2] * globalDeform.dz;

    // Front/rear taper
    const zNorm = (z - midZ) / zRange;
    if (zNorm < 0) x *= 1 + (globalDeform.taperF - 1) * Math.abs(zNorm) * 2;
    if (zNorm > 0) x *= 1 + (globalDeform.taperR - 1) * zNorm * 2;

    // Roof height
    if (maxY > 0) {
      const yNorm = orig[i+1] / maxY;
      if (yNorm > 0.5) y = orig[i+1] * globalDeform.dy * (1 + (globalDeform.roof - 1) * (yNorm - 0.5) * 2);
    }

    // Per-constraint deformation with quadratic falloff
    const worldPt = new THREE.Vector3(orig[i], orig[i+1], orig[i+2]);

    for (const con of constraints) {
      const scale = con.currentDist / con.baseDist;
      if (Math.abs(scale - 1) < 0.001) continue;

      const mid = con.pointA.clone().add(con.pointB).multiplyScalar(0.5);
      const halfLen = con.baseDist / 2;
      const toVert = worldPt.clone().sub(mid);
      const along = toVert.dot(con.direction);
      const perpDist = toVert.clone().sub(con.direction.clone().multiplyScalar(along)).length();

      // Quadratic falloff — vertices near constraint line affected most
      let influence = Math.max(0, 1 - perpDist / (halfLen * 3));
      influence = influence * influence;

      if (influence > 0.01) {
        const delta = (scale - 1) * influence;
        if (con.axis === 'x') x += orig[i] * delta;
        else if (con.axis === 'y') y += orig[i+1] * delta;
        else z += orig[i+2] * delta;
      }
    }

    arr[i] = x; arr[i+1] = y; arr[i+2] = z;
  }

  pos.needsUpdate = true;
  mesh.geometry.computeVertexNormals();
  mesh.geometry.computeBoundingSphere();
}
```

## Renderer setup

```typescript
// Three.js renderer configuration for physically accurate output
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.outputColorSpace = THREE.SRGBColorSpace;     // or outputEncoding = THREE.sRGBEncoding for older Three.js
renderer.toneMapping = THREE.ACESFilmicToneMapping;    // cinematic tone curve
renderer.toneMappingExposure = 1.3;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

// Lighting rig (automotive studio setup)
// Key light — main directional, warm, casts shadows
const keyLight = new THREE.DirectionalLight(0xfff5e0, 1.8);
keyLight.position.set(5, 8, 6);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);

// Fill light — cool blue, opposite side, no shadows
const fillLight = new THREE.DirectionalLight(0x6688cc, 0.5);
fillLight.position.set(-5, 4, -4);

// Rim light — warm accent from behind
const rimLight = new THREE.DirectionalLight(0xffcc88, 0.8);
rimLight.position.set(-2, 2, -8);

// Hemisphere light — sky/ground ambient
const hemiLight = new THREE.HemisphereLight(0x99aabb, 0x222211, 0.6);

// Top fill
const topLight = new THREE.PointLight(0xffffff, 0.4, 30);
topLight.position.set(0, 8, 0);
```

## Material system

```typescript
// Paint colours
const PAINTS = [
  { name: 'Lamborghini Yellow', hex: '#F2C811' },
  { name: 'Arancio Borealis', hex: '#FF6B00' },
  { name: 'Verde Mantis', hex: '#44CC44' },
  { name: 'Blu Le Mans', hex: '#003478' },
  { name: 'Rosso Mars', hex: '#CC1111' },
  { name: 'Nero Nemesis', hex: '#0a0a0a' },
  { name: 'Bianco Monocerus', hex: '#e8e4df' },
  { name: 'Grigio Titans', hex: '#6a6a6a' },
  { name: 'Viola Pasifae', hex: '#6B1A8a' },
  { name: 'Grabber Blue', hex: '#0071ce' },
  { name: 'Desert Gold', hex: '#b8941a' },
  { name: 'Arctic Frost', hex: '#c0d4e4' },
];

// Finish presets (metalness, roughness)
const FINISHES = {
  metallic: { metalness: 0.80, roughness: 0.25 },
  matte:    { metalness: 0.10, roughness: 0.85 },
  gloss:    { metalness: 0.50, roughness: 0.05 },
  chrome:   { metalness: 1.00, roughness: 0.02 },
  carbon:   { metalness: 0.30, roughness: 0.40 },
};

// Environment presets (background, hemisphere, key light, exposure)
const ENVIRONMENTS = {
  studio:   { bg: 0x111114, hemiSky: 0x99aabb, hemiGnd: 0x222211, hemiInt: 0.6, keyColor: 0xfff5e0, keyInt: 1.8, exposure: 1.3 },
  showroom: { bg: 0x0f0f12, hemiSky: 0xffffff, hemiGnd: 0x333333, hemiInt: 0.7, keyColor: 0xffffff, keyInt: 2.2, exposure: 1.5 },
  sunset:   { bg: 0x1a0e05, hemiSky: 0xff8844, hemiGnd: 0x1a0a05, hemiInt: 0.5, keyColor: 0xff9944, keyInt: 2.5, exposure: 1.6 },
  night:    { bg: 0x020210, hemiSky: 0x2244aa, hemiGnd: 0x050510, hemiInt: 0.3, keyColor: 0x4466cc, keyInt: 0.6, exposure: 0.5 },
  forest:   { bg: 0x0e1a0e, hemiSky: 0x88aa77, hemiGnd: 0x332211, hemiInt: 0.5, keyColor: 0xfff4e0, keyInt: 1.8, exposure: 1.2 },
};
```

## GLB model loading

```typescript
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader';
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader';

const loader = new GLTFLoader();
const draco = new DRACOLoader();
draco.setDecoderPath('https://cdn.jsdelivr.net/npm/three@0.163.0/examples/jsm/libs/draco/');
loader.setDRACOLoader(draco);

function loadModel(url: string): Promise<THREE.Group> {
  return new Promise((resolve, reject) => {
    loader.load(url, (gltf) => {
      const model = gltf.scene;

      // Auto-frame: center, normalise scale, place on ground
      const box = new THREE.Box3().setFromObject(model);
      const center = box.getCenter(new THREE.Vector3());
      const size = box.getSize(new THREE.Vector3());
      const maxDim = Math.max(size.x, size.y, size.z);

      model.position.sub(center);
      if (maxDim > 8) model.scale.setScalar(5 / maxDim);
      else if (maxDim < 0.5) model.scale.setScalar(3 / maxDim);

      const box2 = new THREE.Box3().setFromObject(model);
      model.position.y -= box2.min.y;

      // Store original vertex positions for deformation
      model.traverse((child) => {
        if ((child as THREE.Mesh).isMesh) {
          const mesh = child as THREE.Mesh;
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          const pos = mesh.geometry.attributes.position;
          if (pos) {
            originalPositions.set(mesh.uuid, new Float32Array(pos.array));
          }
        }
      });

      resolve(model);
    }, undefined, reject);
  });
}
```

## Constraint workflow (the Bench-style interaction)

```typescript
// MODE: 'orbit' | 'select' | 'measure'
// When mode = 'measure':
//   Click 1: place point A (yellow sphere on model surface)
//   Click 2: place point B (coloured sphere + line + create constraint)
//   A named slider appears in the feature tree
//   Dragging the slider calls applyConstraintDeformation()

// Raycasting for surface clicks:
const raycaster = new THREE.Raycaster();

function onCanvasClick(event: PointerEvent, camera: THREE.Camera, meshes: THREE.Mesh[]) {
  const mouse = new THREE.Vector2(
    (event.clientX / window.innerWidth) * 2 - 1,
    -(event.clientY / window.innerHeight) * 2 + 1
  );
  raycaster.setFromCamera(mouse, camera);
  const hits = raycaster.intersectObjects(meshes, false);

  if (hits.length > 0) {
    const point = hits[0].point.clone();
    // ... create constraint point or complete constraint
  }
}

// Constraint names auto-generated:
const CONSTRAINT_NAMES = [
  'Wheelbase', 'Track width', 'Overhang front', 'Overhang rear',
  'Belt line', 'Roof span', 'Feature line', 'Shoulder width',
  'Section A', 'Section B', 'Profile depth', 'Chord length',
];

// Constraint colours:
const CONSTRAINT_COLORS = [
  '#4ECDC4', '#6C63FF', '#FFA502', '#FF6B6B',
  '#2ED573', '#FFD93D', '#A55EEA', '#45AAF2',
];
```

## Camera controls (custom orbit, not OrbitControls)

```typescript
interface SphericalCoords {
  theta: number;   // horizontal angle
  phi: number;     // vertical angle (0.2 to 2.8, clamped)
  radius: number;  // distance from target
}

const spherical: SphericalCoords = { theta: 0.6, phi: 1.1, radius: 8 };
const target = new THREE.Vector3(0, 0.5, 0);

function updateCamera(camera: THREE.PerspectiveCamera) {
  const sp = Math.sin(spherical.phi);
  camera.position.set(
    target.x + spherical.radius * sp * Math.sin(spherical.theta),
    target.y + spherical.radius * Math.cos(spherical.phi),
    target.z + spherical.radius * sp * Math.cos(spherical.theta)
  );
  camera.lookAt(target);
}

// Pointer events:
// Left click + drag (orbit mode): adjust theta and phi
// Right click + drag: always orbit regardless of mode
// Scroll: adjust radius
// Middle click + drag: pan target position
```

## UI layout

```
+----------+----------------------------------+----------+
|          |  [Orbit] [Select] [Measure] [Spin]|          |
| DEPIX    |                                    | Materials|
| Feature  |                                    |          |
| Tree     |        3D VIEWPORT                 | Paint    |
|          |                                    | Finish   |
| Parts    |        (Three.js canvas)           | Metal    |
| list     |                                    | Rough    |
|          |                                    |          |
| Defined  |                                    | Environ  |
| constr-  |                                    | Lighting |
| aints    |                                    | Exposure |
| (sliders)|                                    |          |
|          |                                    |          |
| Global   |                                    |          |
| deform   |                                    |          |
| sliders  |                                    |          |
+----------+----------------------------------+----------+
|  Model: name  |  Tris: 000  |  FPS: 00  | PBR Active |
+----------+----------------------------------+----------+
```

## Brand identity

- Background: #0A0A0A (primary), #0c0c0c (panels), #111114 (viewport)
- Accent: #6C63FF (primary purple), #4ECDC4 (teal/measurements)
- Text: #FFFFFF (primary), #888888 (secondary), #444444 (muted)
- Font: Inter (UI), JetBrains Mono (values/measurements)
- All panels have border: 1px solid #1a1a1a
- Buttons: bg #151515, border #222, hover border #6C63FF

## How to run

```bash
npm create vite@latest depix-renderer -- --template react-ts
cd depix-renderer
npm install three @types/three
npm install -D tailwindcss @tailwindcss/vite
npm run dev
```

Drop a GLB file into public/ folder. Load it via:
```typescript
const model = await loadModel('/car-model.glb');
scene.add(model);
```

## What this MVP proves

1. GLB models load and render with PBR materials at 60 FPS
2. Constraint-based editing works: click two points, get a slider, deform the mesh
3. Material experimentation works: swap paint, finish, environment in real-time
4. The deformation engine handles real automotive geometry (29MB Lamborghini)
5. All the mathematics (SubD, BRDF, constraint influence) work client-side

## What comes next (not in this MVP)

- OpenClaw orchestration (115 agents)
- OpenUSD as shared scene state
- Server-side agent execution with Redis pub/sub
- 3D Gaussian Splatting for real-time preview
- Hunyuan3D for AI geometry generation
- Aerodynamics agent (DrivAerNet++)
- Manufacturing feasibility agent
- VR mode (Unity build, separate project)
