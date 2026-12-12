/**
 * Unit tests for car loader texture budget registration in light mode,
 * replaced wheel geometry disposal in alignWheelAxles(), and per-rig material /
 * helper disposal across ported, LC26, and GT3 rigs.
 *
 *   node scripts/verify/run-verify.mjs car-rig-disposal
 */
import assert from "node:assert/strict";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { disposeTree } from "../../src/lib/render/dispose-tree";
import {
  createPortedCarRig,
  loadTemplate as loadPortedTemplate,
} from "../../src/lib/ported-car-model";
import {
  attachLc26Model,
  loadLc26Template,
} from "../../src/lib/lc26-car-model";
import {
  createGt3CarRig,
  loadGt3Cockpit,
  loadGt3Template,
} from "../../src/lib/gt3-car-model";
import { LC26_CHASSIS } from "../../src/lib/sim/lc26-data";

let passed = 0;
async function check(name: string, fn: () => void | Promise<void>): Promise<void> {
  await fn();
  passed++;
  console.log(`  ok  ${name}`);
}

function makeMockCanvas() {
  const noop = () => {};
  const grad = { addColorStop: noop };
  const ctx: Record<string, unknown> = {
    canvas: null,
    save: noop,
    restore: noop,
    scale: noop,
    translate: noop,
    rotate: noop,
    transform: noop,
    setTransform: noop,
    resetTransform: noop,
    beginPath: noop,
    closePath: noop,
    moveTo: noop,
    lineTo: noop,
    bezierCurveTo: noop,
    quadraticCurveTo: noop,
    arc: noop,
    arcTo: noop,
    ellipse: noop,
    rect: noop,
    roundRect: noop,
    clip: noop,
    fill: noop,
    stroke: noop,
    fillRect: noop,
    strokeRect: noop,
    clearRect: noop,
    fillText: noop,
    strokeText: noop,
    measureText: () => ({ width: 10 }),
    setLineDash: noop,
    getLineDash: () => [],
    drawImage: noop,
    createLinearGradient: () => grad,
    createRadialGradient: () => grad,
    createConicGradient: () => grad,
    createPattern: () => ({}),
    fillStyle: "",
    strokeStyle: "",
    lineWidth: 1,
    lineCap: "butt",
    lineJoin: "miter",
    miterLimit: 10,
    globalAlpha: 1,
    globalCompositeOperation: "source-over",
    font: "",
    textAlign: "left",
    textBaseline: "alphabetic",
    shadowColor: "",
    shadowBlur: 0,
    shadowOffsetX: 0,
    shadowOffsetY: 0,
    imageSmoothingEnabled: true,
    imageSmoothingQuality: "high",
  };
  const canvas = {
    width: 0,
    height: 0,
    getContext: (kind: string) => (kind === "2d" ? ctx : null),
  };
  ctx.canvas = canvas;
  return canvas;
}

function setWindowSearch(search: string): void {
  (globalThis as unknown as { window: unknown }).window = {
    location: { search },
    innerWidth: 1280,
    innerHeight: 720,
    devicePixelRatio: 1,
  };
}

function installMockDocument(): void {
  const makeEl = (tag: string) => {
    if (tag === "canvas") return makeMockCanvas();
    return {
      addEventListener: () => {},
      removeEventListener: () => {},
      src: "",
    };
  };
  (globalThis as unknown as { document: unknown }).document = {
    referrer: "",
    createElement: makeEl,
    createElementNS: (_ns: string, tag: string) => makeEl(tag),
  };
}

function trackDispose<T extends { dispose: () => void }>(obj: T): { obj: T; count: () => number } {
  let calls = 0;
  const orig = obj.dispose.bind(obj);
  obj.dispose = () => {
    calls++;
    orig();
  };
  return { obj, count: () => calls };
}

/** Builds a minimal ported car GLB scene with tilted wheel geometry, brake disc, and cockpit camera */
function makeSyntheticPortedScene(tag: string, tiltWheel = false) {
  const scene = new THREE.Group();
  const car = new THREE.Group();
  car.name = "CAR";
  car.userData = {
    wheelCentres: {
      WHEEL_LF: [0.8, 0.35, 1.4],
      WHEEL_RF: [-0.8, 0.35, 1.4],
      WHEEL_LR: [0.8, 0.35, -1.4],
      WHEEL_RR: [-0.8, 0.35, -1.4],
    },
    tyreRadius: { LF: 0.35, RF: 0.35, LR: 0.35, RR: 0.35 },
    tyreHalfWidth: { LF: 0.15, RF: 0.15, LR: 0.15, RR: 0.15 },
    cameras: {
      cockpit: { pos: [0, 0.9, 0.1], pitchDeg: -4, fov: 58 },
    },
  };
  scene.add(car);

  const body = new THREE.Group();
  body.name = "BODY";
  const bodyMesh = new THREE.Mesh(
    new THREE.BoxGeometry(1.6, 0.6, 4.0),
    new THREE.MeshStandardMaterial({ name: "BODY_PAINT" })
  );
  bodyMesh.name = `BODY_SHELL_${tag}`;
  body.add(bodyMesh);

  const discMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(0.18, 0.18, 0.03, 12),
    new THREE.MeshStandardMaterial({ name: "BRAKE_DISC" })
  );
  discMesh.name = "BODY_BRAKE_DISC";
  body.add(discMesh);

  const steer = new THREE.Group();
  steer.name = "STEER";
  steer.add(new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.3, 0.1), new THREE.MeshStandardMaterial({ name: "STEER_MAT" })));
  body.add(steer);
  car.add(body);

  let replacedWheelGeoTracker: { count: () => number } | null = null;
  for (const [name, pos] of Object.entries(car.userData.wheelCentres as Record<string, [number, number, number]>)) {
    const wheel = new THREE.Group();
    wheel.name = name;
    wheel.position.set(...pos);
    const tyreGeo = new THREE.CylinderGeometry(0.35, 0.35, 0.25, 16);
    tyreGeo.rotateZ(Math.PI / 2);
    if (tiltWheel && name === "WHEEL_LF") {
      // Bake 5 deg camber tilt so alignWheelAxles clones and replaces this geometry
      tyreGeo.rotateZ(THREE.MathUtils.degToRad(5));
      replacedWheelGeoTracker = trackDispose(tyreGeo);
    }
    const tyreMesh = new THREE.Mesh(tyreGeo, new THREE.MeshStandardMaterial({ name: `${name}_TYRE_MAT` }));
    tyreMesh.name = `${name}_TYRE`;
    wheel.add(tyreMesh);
    car.add(wheel);
  }

  return { scene, replacedWheelGeoTracker };
}

/** Builds a minimal LC26 scene with brake discs and LED_RPM_0 shift lights */
function makeSyntheticLc26Scene() {
  const scene = new THREE.Group();
  const root = new THREE.Group();
  root.name = "LC26";
  root.userData = {
    wheelCentres: {
      WHEEL_LF: [0.8, 0.36, 1.8],
      WHEEL_RF: [-0.8, 0.36, 1.8],
      WHEEL_LR: [0.8, 0.36, -1.8],
      WHEEL_RR: [-0.8, 0.36, -1.8],
    },
    tyreRadius: { LF: 0.36, RF: 0.36, LR: 0.36, RR: 0.36 },
  };
  scene.add(root);

  const body = new THREE.Group();
  body.name = "BODY";
  body.add(new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.5, 4.5), new THREE.MeshStandardMaterial({ name: "EXT_PAINT_PRIMARY" })));

  const ledGroup = new THREE.Group();
  ledGroup.name = "LED_RPM_0";
  for (let i = 0; i < 3; i++) {
    const led = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.02, 0.02), new THREE.MeshStandardMaterial({ name: `LED_${i}` }));
    led.name = `LED_${i}`;
    ledGroup.add(led);
  }
  body.add(ledGroup);
  root.add(body);

  for (const side of ["LF", "RF", "LR", "RR"] as const) {
    const wheel = new THREE.Group();
    wheel.name = `WHEEL_${side}`;
    const pos = root.userData.wheelCentres[`WHEEL_${side}`] as [number, number, number];
    wheel.position.set(...pos);
    const tyre = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.72, 0.72), new THREE.MeshStandardMaterial({ name: `TYRE_${side}` }));
    tyre.name = `WHEEL_${side}_TYRE`;
    wheel.add(tyre);
    root.add(wheel);

    const disc = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.3, 0.3), new THREE.MeshStandardMaterial({ name: `DISC_${side}_MAT` }));
    disc.name = `DISC_${side}`;
    disc.position.set(...pos);
    root.add(disc);
  }

  return scene;
}

/** Builds minimal GT3 exterior + cockpit scenes with shift LEDs, TC LED, and limiter LED */
function makeSyntheticGt3Scenes() {
  const exterior = new THREE.Group();
  const gt3 = new THREE.Group();
  gt3.name = "GT3";
  gt3.userData = {
    wheelCentres: {
      WHEEL_LF: [0.85, 0.34, 1.35],
      WHEEL_RF: [-0.85, 0.34, 1.35],
      WHEEL_LR: [0.85, 0.34, -1.35],
      WHEEL_RR: [-0.85, 0.34, -1.35],
    },
    tyreRadius: { LF: 0.34, RF: 0.34, LR: 0.34, RR: 0.34 },
    tyreHalfWidth: { LF: 0.16, RF: 0.16, LR: 0.16, RR: 0.16 },
  };
  exterior.add(gt3);

  const body = new THREE.Group();
  body.name = "BODY";
  body.add(new THREE.Mesh(new THREE.BoxGeometry(1.8, 0.6, 4.4), new THREE.MeshStandardMaterial()));
  gt3.add(body);

  for (const side of ["LF", "RF", "LR", "RR"] as const) {
    const wheel = new THREE.Group();
    wheel.name = `WHEEL_${side}`;
    wheel.position.set(...(gt3.userData.wheelCentres[`WHEEL_${side}`] as [number, number, number]));
    const tyre = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.68, 0.68), new THREE.MeshStandardMaterial());
    tyre.name = `WHEEL_${side}_TYRE`;
    wheel.add(tyre);
    gt3.add(wheel);
  }

  const cockpit = new THREE.Group();
  const cockpitRoot = new THREE.Group();
  cockpitRoot.name = "COCKPIT";
  cockpitRoot.userData = {
    leds: [
      { name: "LED_1", rpm: 5000, emissive: [0, 1, 0] },
      { name: "LED_2", rpm: 6000, emissive: [1, 0, 0] },
    ],
    ledBlinkRpm: 7200,
    steerLockDeg: 320,
  };
  cockpit.add(cockpitRoot);

  for (const name of ["LED_1", "LED_2", "LED_RPM_TC", "LED_RPM_LIMITER"]) {
    const m = new THREE.Mesh(
      new THREE.BoxGeometry(0.02, 0.02, 0.02),
      new THREE.MeshStandardMaterial({ name: `${name}_MAT` })
    );
    m.name = name;
    cockpitRoot.add(m);
  }
  return { exterior, cockpit };
}

async function main(): Promise<void> {
  console.log("Car loader texture budget & rig disposal");
  installMockDocument();

  const origRegister = GLTFLoader.prototype.register;
  const origLoadAsync = GLTFLoader.prototype.loadAsync;
  const origFetch = globalThis.fetch;

  const registeredPluginNames = new Map<string, string[]>();
  const sceneFactory = new Map<string, () => { scene: THREE.Group; animations: THREE.AnimationClip[] }>();

  GLTFLoader.prototype.register = function (callback: unknown) {
    const list = ((this as unknown as { __testPlugins?: string[] }).__testPlugins ??= []);
    try {
      const plugin = (callback as (parser: unknown) => { name?: string })({ json: {} });
      if (plugin?.name) list.push(plugin.name);
    } catch {
      // ignore
    }
    return origRegister.call(this, callback as never);
  };

  GLTFLoader.prototype.loadAsync = async function (url: string) {
    const plugins = (this as unknown as { __testPlugins?: string[] }).__testPlugins ?? [];
    registeredPluginNames.set(url, [...plugins]);
    const factory = sceneFactory.get(url);
    if (!factory) throw new Error(`No synthetic scene registered for ${url}`);
    return factory() as never;
  };

  (globalThis as unknown as { fetch: unknown }).fetch = async () => ({ ok: true });

  try {
    await check("carTextureBudget() is registered on GT3 exterior, GT3 cockpit, and LC26 loaders in light mode (and not LC26 in full mode)", async () => {
      const gt3Url = "/gt3/model/amg_gt3.glb";
      const cockpitUrl = "/gt3/model/amg_gt3_cockpit.glb";
      const lc26LightUrl = "/cars/test-lc26-light.glb";
      const lc26FullUrl = "/cars/test-lc26-full.glb";

      sceneFactory.set(gt3Url, () => ({ scene: makeSyntheticGt3Scenes().exterior, animations: [] }));
      sceneFactory.set(cockpitUrl, () => ({ scene: makeSyntheticGt3Scenes().cockpit, animations: [] }));
      sceneFactory.set(lc26LightUrl, () => ({ scene: makeSyntheticLc26Scene(), animations: [] }));
      sceneFactory.set(lc26FullUrl, () => ({ scene: makeSyntheticLc26Scene(), animations: [] }));

      setWindowSearch("?carmem=light");
      registeredPluginNames.clear();
      await loadGt3Template();
      await loadGt3Cockpit();
      await loadLc26Template(lc26LightUrl);

      assert.ok(
        registeredPluginNames.get(gt3Url)?.includes("librecorsa_car_texture_budget"),
        `GT3 exterior must register carTextureBudget() under ?carmem=light (got ${JSON.stringify(registeredPluginNames.get(gt3Url))})`
      );
      assert.ok(
        registeredPluginNames.get(cockpitUrl)?.includes("librecorsa_car_texture_budget"),
        `GT3 cockpit must register carTextureBudget() under ?carmem=light (got ${JSON.stringify(registeredPluginNames.get(cockpitUrl))})`
      );
      assert.ok(
        registeredPluginNames.get(lc26LightUrl)?.includes("librecorsa_car_texture_budget"),
        `LC26 loader must register carTextureBudget() under ?carmem=light (got ${JSON.stringify(registeredPluginNames.get(lc26LightUrl))})`
      );

      setWindowSearch("?carmem=full");
      registeredPluginNames.clear();
      await loadLc26Template(lc26FullUrl);
      assert.ok(
        !registeredPluginNames.get(lc26FullUrl)?.includes("librecorsa_car_texture_budget"),
        "LC26 loader must NOT register carTextureBudget() under ?carmem=full"
      );
    });

    await check("alignWheelAxles() disposes replaced wheel geometry", async () => {
      setWindowSearch("?carmem=full");
      const s = makeSyntheticPortedScene("WHEEL", true);
      sceneFactory.set("/cars/test-wheel-align.glb", () => ({ scene: s.scene, animations: [] }));
      await loadPortedTemplate("/cars/test-wheel-align.glb");
      assert.equal(s.replacedWheelGeoTracker?.count(), 1, "alignWheelAxles must dispose replaced wheel geometry");
    });

    await check("attachLc26Model().dispose() disposes cloned discMat and ledMats", async () => {
      setWindowSearch("?carmem=full");
      const tpl = await loadLc26Template("/cars/test-lc26-full.glb");
      assert.ok(tpl, "LC26 template should load");

      const root = new THREE.Group();
      const chassisGroup = new THREE.Group();
      root.add(chassisGroup);
      const inst = attachLc26Model(tpl, root, chassisGroup, { chassis: LC26_CHASSIS });

      const clonedDiscMats: { count: () => number }[] = [];
      const clonedLedMats: { count: () => number }[] = [];
      root.traverse((obj) => {
        const mesh = obj as THREE.Mesh;
        if (!mesh.isMesh) return;
        if (mesh.name.startsWith("DISC_")) clonedDiscMats.push(trackDispose(mesh.material as THREE.Material));
        if (mesh.name.startsWith("LED_")) clonedLedMats.push(trackDispose(mesh.material as THREE.Material));
      });
      assert.equal(clonedDiscMats.length, 4, "expected 4 cloned brake disc materials");
      assert.equal(clonedLedMats.length, 3, "expected 3 cloned steering-wheel LED materials");

      inst.dispose();
      inst.dispose(); // idempotent
      assert.ok(clonedDiscMats.every((m) => m.count() === 1), "every cloned discMat must be disposed once");
      assert.ok(clonedLedMats.every((m) => m.count() === 1), "every cloned ledMat must be disposed once");
    });

    await check("createGt3CarRig().dispose() disposes cloned shift LEDs, TC LED, and limiter LED materials", async () => {
      setWindowSearch("?carmem=light");
      const rig = createGt3CarRig();
      await new Promise((r) => setTimeout(r, 20));

      const ledTrackers: { name: string; count: () => number }[] = [];
      rig.root.traverse((obj) => {
        const mesh = obj as THREE.Mesh;
        if (!mesh.isMesh) return;
        if (["LED_1", "LED_2", "LED_RPM_TC", "LED_RPM_LIMITER"].includes(mesh.name)) {
          ledTrackers.push({ name: mesh.name, ...trackDispose(mesh.material as THREE.Material) });
        }
      });
      assert.equal(ledTrackers.length, 4, "expected 4 cloned GT3 cockpit LED materials (2 shift + TC + limiter)");

      rig.dispose();
      rig.dispose(); // idempotent
      for (const t of ledTrackers) {
        assert.equal(t.count(), 1, `GT3 cloned material ${t.name} must be disposed once`);
      }
    });

    await check("createPortedCarRig().dispose() cleans up stand-in helmet/figure, brakeGlow, and shadowTwin without detaching bodyGroup", async () => {
      setWindowSearch("?carmem=full");
      const s = makeSyntheticPortedScene("PORTED", false);
      sceneFactory.set("/cars/test-ported-dispose.glb", () => ({ scene: s.scene, animations: [] }));

      const rig = createPortedCarRig({
        url: "/cars/test-ported-dispose.glb",
        chassis: {
          wheelbase: LC26_CHASSIS.wheelbase,
          frontWeightFraction: LC26_CHASSIS.frontWeightFraction,
          maxRoadWheelDeg: 22,
        },
        steerLockDeg: 360,
        floor: { frontAxleZ: 1.4, rearAxleZ: -1.4, frontY: 0, rearY: 0 },
        shadowTwin: true,
      });
      await new Promise((r) => setTimeout(r, 25));

      const bodyGroup = rig.chassisGroup.getObjectByName("PORTED_BODY");
      assert.ok(bodyGroup, "PORTED_BODY should be attached");

      // Track cloned brake disc material (brakeGlow), stand-in helmet/figure materials, shadow twin, and body mesh
      const brakeDiscTrackers: { count: () => number }[] = [];
      const bodyGeoTrackers: { count: () => number }[] = [];
      const helmetFigureMatTrackers: { count: () => number }[] = [];

      bodyGroup.traverse((obj) => {
        const mesh = obj as THREE.Mesh;
        if (!mesh.isMesh) return;
        const mat = mesh.material as THREE.Material;
        if (mesh.name === "BODY_BRAKE_DISC") {
          brakeDiscTrackers.push(trackDispose(mat));
        } else if (mesh.name === "BODY_SHELL_PORTED") {
          bodyGeoTrackers.push(trackDispose(mesh.geometry));
        } else if (mat && (mat.name === "" || mat.name === undefined)) {
          // Stand-in helmet / driver figure materials created procedurally
          helmetFigureMatTrackers.push(trackDispose(mat));
        }
      });

      assert.equal(brakeDiscTrackers.length, 1, "expected 1 brakeGlow-owned disc material");
      assert.equal(bodyGeoTrackers.length, 1, "expected 1 ported body mesh geometry");
      assert.ok(helmetFigureMatTrackers.length >= 2, "expected stand-in helmet and driver figure materials");

      rig.dispose();
      rig.dispose(); // idempotent

      // 1. Extra cleanup ran during dispose()
      assert.equal(brakeDiscTrackers[0].count(), 1, "brakeGlow material must be disposed by rig.dispose()");
      assert.ok(
        helmetFigureMatTrackers.some((t) => t.count() >= 1),
        "stand-in helmet / driver figure materials must be disposed by rig.dispose()"
      );

      // 2. bodyGroup stayed attached to rig.root so disposeTree(rig.root) on car switch still reaches the ported body
      assert.equal(
        rig.chassisGroup.getObjectByName("PORTED_BODY"),
        bodyGroup,
        "PORTED_BODY must remain attached to rig.root after rig.dispose() so disposeTree(rig.root) reaches it"
      );
      assert.equal(bodyGeoTrackers[0].count(), 0, "body geometry is not yet disposed before disposeTree(rig.root)");

      disposeTree(rig.root);
      assert.equal(bodyGeoTrackers[0].count(), 1, "disposeTree(rig.root) must reach and dispose ported body geometry");
    });
  } finally {
    GLTFLoader.prototype.register = origRegister;
    GLTFLoader.prototype.loadAsync = origLoadAsync;
    globalThis.fetch = origFetch;
  }

  console.log(`\nAll ${passed} car loader texture budget & rig disposal checks passed.`);
}

void main().catch((err) => {
  console.error(err);
  process.exit(1);
});
