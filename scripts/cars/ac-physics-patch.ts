/**
 * An Assetto Corsa car's physics as a mod physics patch (src/lib/mods/mod-physics.ts): the values of a base vehicle
 * model's profile that the car's data states, converted as mod-physics-import.ts and verify-mod-parity.ts convert them,
 * written as `{ "format": 1, "profile": {…} }`. The base is chosen from the car's class, tags, year, drivetrain, mass and
 * power (`chooseBaseModel`), or named.
 *
 *   npx tsx scripts/cars/ac-physics-patch.ts <car or data folder> [--base <model>] [--out physics.json] [--drive]
 *
 * Every value is a path in the base's profile and the file and key it came from (`MappedValue`). A value the base has
 * no place for (a turbo's lag on a base without a turbo, a rear tyre value on a base with one tyre for both axles) is
 * listed as unmapped with the reason, and so is one `modSimProfile` refuses; the rest is the patch. What the data does
 * not state (the tyres' heat capacities, the AI's and the HUD's plans, the garage's ranges where setup.ini gives none) is
 * the base's. `--drive` runs the result on a flat pad (`driveCheck`): straight-line acceleration, top speed, braking,
 * and an autopilot lap of RISE when its files are here.
 */
import { existsSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { basename, dirname, join, resolve } from 'node:path';
import { parseArgs } from 'node:util';
import { isVehicleClassId, VEHICLE_CLASS_OF, type VehicleClassId } from '../../src/lib/cars/vehicle-class';
import { VEHICLE_MODELS } from '../../src/lib/cars/vehicle-models';
import { MOD_PHYSICS_FORMAT, modSimProfile } from '../../src/lib/mods/mod-physics';
import {
  lutPeakPowerW,
  turboSteadyBoost,
  type DeliveryInput,
  type DeliveryStage,
  type ElectricDriveAccounting,
  type ElectricDriveData,
  type ElectricDriveMode,
  type TurboData,
  carCompoundSlots,
  compoundData,
  compoundForSlot,
} from '../../src/lib/sim/f12026-car/F12026CarConfig';
import { createTyreRuntime } from '../../src/lib/sim/f12026-car/VehiclePhysics';
import { TC_LEVEL_PEAK_SHARE, tcLevelsForPeak, tcOneShare } from '../../src/lib/sim/tc-levels';
import { ABS_LEVEL_PEAK_SHARE } from '../../src/lib/sim/abs-levels';
import { createLc26ProfileCarModel } from '../../src/lib/sim/speed-profile';
import type { CarSimProfile } from '../../src/lib/sim/f12026-car/F12026CarSim';
import { acLagSeconds, AC_PHYSICS_HZ } from '../../src/lib/sim/ac-physics-rate';
import { modBodyHeightM, modCornerStops } from '../../src/lib/sim/mod-suspension';
import { WET_TYRE_TRAITS, type WetTyreTraits } from '../../src/lib/sim/wet-tyres';
import type { VehicleModelId } from '../../src/types/f1';
import { lutAt, ModData, type Lut, type Table2d } from '../lib/mod-data';
import { readUiCar, type UiCar } from './ac-car-info';

const G = 9.81;
const RHO = 1.225;

/** One value of the patch: where it goes in the base's profile, what it is, and the data it came from */
export interface MappedValue {
  path: string;
  value: unknown;
  from: string;
}

/** A value of the data the patch doesn't carry, and why */
export interface Unmapped {
  from: string;
  why: string;
}

// ---------------------------------------------------------------------------------------------------------------------
// Paths in a profile: `config.aero.wings[1].area`
// ---------------------------------------------------------------------------------------------------------------------

type Step = string | number;

function steps(path: string): Step[] {
  const out: Step[] = [];
  for (const part of path.split('.')) {
    const m = /^([^[]+)((?:\[\d+\])*)$/.exec(part);
    if (!m) throw new Error(`bad path ${path}`);
    out.push(m[1]);
    for (const idx of m[2].matchAll(/\[(\d+)\]/g)) out.push(Number(idx[1]));
  }
  return out;
}

const isObject = (v: unknown): v is Record<string, unknown> => typeof v === 'object' && v !== null && !Array.isArray(v);

/** The value at `path`, undefined when a step is missing */
export function valueAt(obj: unknown, path: string): unknown {
  let cur: unknown = obj;
  for (const s of steps(path)) {
    if (typeof s === 'number') cur = Array.isArray(cur) ? cur[s] : undefined;
    else cur = isObject(cur) && Object.hasOwn(cur, s) ? cur[s] : undefined;
    if (cur === undefined) return undefined;
  }
  return cur;
}

/** Sets `path` in a patch, making the objects and lists on the way (a list's earlier items `{}`: the base's own) */
function setAt(patch: Record<string, unknown>, path: string, value: unknown): void {
  const s = steps(path);
  let cur: Record<string, unknown> | unknown[] = patch;
  for (let i = 0; i < s.length - 1; i++) {
    const key = s[i];
    const next = s[i + 1];
    const container = cur as Record<string | number, unknown>;
    if (container[key] === undefined) container[key] = typeof next === 'number' ? [] : {};
    const child = container[key];
    if (Array.isArray(child) && typeof next === 'number') for (let k = 0; k < next; k++) child[k] ??= {};
    cur = child as Record<string, unknown> | unknown[];
  }
  (cur as Record<string | number, unknown>)[s[s.length - 1]] = value;
}

/** Top-level profile values a patch may set though the base leaves them out (mod-physics.ts OPTIONAL_PROFILE_KEYS) */
const OPTIONAL = new Set(['steerRatio', 'fuelLPerS1000Rpm', 'fuelFlowKgS', 'understeerRadPerMs2', 'setupPressureRefC', 'aiMaxKerbRiseM']);

/**
 * Values deeper in the config a patch may add to a base without them (mod-physics.ts OPTIONAL_PATHS), a tyre
 * compound's or an axle's name as `*`: wherever the object holding them is in the base
 */
const OPTIONAL_NESTED = [
  'config.clutch.launchRpm',
  'config.engine.turbo',
  'config.engine.extraTurbos',
  'config.engine.torqueByGear',
  'config.engine.airDensitySensitivity',
  'config.chassis.fuelTank',
  'config.suspensions.*.bumpStop.hardStop',
  'config.suspensions.*.rockerProgressivityPerM',
  'config.tyreCompounds.*.front.radiusGrowthPerRadS',
  'config.tyreCompounds.*.rear.radiusGrowthPerRadS',
  'config.tyreCompounds.*.modelData.rollingResistanceSlipGain',
  'config.tyreCompounds.*.pressureData.pressureRollingGain',
  'config.tyreCompounds.*.thermalData.surfaceHysteresis',
  'config.tyreCompounds.*.wetTraits',
  'config.tyreCompounds.*.wear',
  'config.brakes.handbrakeTorqueNm',
  'config.awd.centre.maxTorqueByGear',
  'config.eAxle',
  'config.electricDrive',
  // The AI's and the HUD's plan, on a base that plans without one (the 2026 F1 car: `mapPlanning`)
  'speedProfile',
];

/** Whether `path` is an optional value (`OPTIONAL_NESTED`, or a rear tyre value of its own) the base can take */
function optionalIn(base: CarSimProfile, path: string): boolean {
  const key = path.replace(/^(config\.tyreCompounds)\.[^.]+/, '$1.*').replace(/^(config\.suspensions)\.(front|rear)(?=\.)/, '$1.*');
  const hit = OPTIONAL_NESTED.find((p) => key === p || key.startsWith(`${p}.`));
  if (hit) {
    const holder = path.split('.').slice(0, hit.split('.').length - 1).join('.');
    return holder === '' || valueAt(base, holder) !== undefined;
  }
  // The rear tyre's own value of one the compound has (mod-physics.ts mergeRearOverride)
  const rear = /^config\.tyreCompounds\.([^.]+)\.rearOverride\.(modelData|camberData|pressureData|thermalData)\.([^.]+)$/.exec(path);
  if (!rear) return false;
  const front = `config.tyreCompounds.${rear[1]}.${rear[2]}.${rear[3]}`;
  return valueAt(base, front) !== undefined || optionalIn(base, front);
}

const finite = (v: unknown): boolean =>
  typeof v === 'number' ? Number.isFinite(v) : Array.isArray(v) ? v.length > 0 && v.every(finite) : isObject(v) ? Object.values(v).every(finite) : v !== undefined;

const same = (a: unknown, b: unknown): boolean => JSON.stringify(a) === JSON.stringify(b);

/**
 * A reason with the base's tyre compound taken out of its paths: one of the data's compounds fills several of the
 * base's slots (its soft, medium and hard), and what one of them can't take, none can
 */
const anyCompound = (why: string): string => why.replace(/config\.tyreCompounds\.[^.\s]+\./g, 'config.tyreCompounds.<compound>.');

/** Collects the patch's values against the base: a value the base has no place for is unmapped, with the reason */
/** Listed once: the same value, left out for the same reason, from each base slot it would have filled is one */
function leaveOnce(list: Unmapped[], from: string, why: string): void {
  const u = { from, why: anyCompound(why) };
  if (!list.some((x) => x.from === u.from && x.why === u.why)) list.push(u);
}

class Mapper {
  readonly values: MappedValue[] = [];
  readonly unmapped: Unmapped[] = [];
  /** Plain sentences for the player: what of the car's data the import had to leave out, and what it does instead */
  readonly warnings: string[] = [];
  constructor(readonly base: CarSimProfile) {}

  /** Whether the base has `path`, or can take it (an optional value of the simulation's) */
  has(path: string): boolean {
    return valueAt(this.base, path) !== undefined || optionalIn(this.base, path);
  }

  /** Whether the base has `path` of its own */
  owns(path: string): boolean {
    return valueAt(this.base, path) !== undefined;
  }

  /** Set where the car drives on its own engine: the data the launch rpm is read from (`launchRpmFor`) */
  launchFrom?: string;

  /**
   * The driver aids its data gives it, read once its tyres are built (`aidValuesFor`): each aid's slip target (the
   * data's SLIP_RATIO_LIMIT) where the car has it, and the TC switch's loosest position (electronics.ini
   * [TRACTION_CONTROL] CURVE), for the levels its own tyre's peaks make
   */
  aids?: { absTarget?: number; tcTarget?: number; tcLoosest?: number; from: { abs?: string; tc?: string } };

  private leave(from: string, why: string): void {
    leaveOnce(this.unmapped, from, why);
  }

  set(path: string, value: unknown, from: string): boolean {
    if (!finite(value)) {
      this.leave(from, 'not in the data (or not a number)');
      return false;
    }
    if (!this.has(path) && !(OPTIONAL.has(path) && !path.includes('.'))) {
      this.leave(from, `the base model has no ${path}`);
      return false;
    }
    this.put({ path, value: round(value), from });
    return true;
  }

  /** One value per path: a later one replaces it */
  private put(v: MappedValue): void {
    const i = this.values.findIndex((x) => x.path === v.path);
    if (i >= 0) this.values[i] = v;
    else this.values.push(v);
  }

  /** Sets it where the base has it; says nothing otherwise (a value of the base's own make-up, set to match the data) */
  quiet(path: string, value: unknown, from: string): void {
    if (this.has(path) && finite(value)) this.put({ path, value: round(value), from });
  }

  skip(from: string, why: string): void {
    this.leave(from, why);
  }

  warn(sentence: string): void {
    if (!this.warnings.includes(sentence)) this.warnings.push(sentence);
  }
}

/** Numbers to 6 significant figures, as the configs write them */
function round(v: unknown): unknown {
  if (typeof v === 'number') return Number(v.toPrecision(6));
  if (Array.isArray(v)) return v.map(round);
  if (isObject(v)) return Object.fromEntries(Object.entries(v).map(([k, x]) => [k, round(x)]));
  return v;
}

/** A table with its x rising strictly (repeats dropped), as a profile's curves must be */
const rising = (lut: Lut): [number, number][] => {
  const out: [number, number][] = [];
  for (const [x, y] of lut) if (!out.length || x > out[out.length - 1][0]) out.push([x, y]);
  return out;
};

// ---------------------------------------------------------------------------------------------------------------------
// The car, in a few numbers: what the base model is chosen by
// ---------------------------------------------------------------------------------------------------------------------

export type Traction = 'RWD' | 'FWD' | 'AWD' | 'AWD2';

export interface AcCarFacts {
  name: string;
  className: string;
  tags: string[];
  year?: number;
  traction: Traction;
  massKg: number;
  /** Peak crank power (kW), the full boost included */
  peakKw: number;
  turbo: boolean;
  /** Downforce coefficient × area at the static setup (m², + = downforce) */
  clA: number;
}

/** Whether an AC controller input name is an extension script channel (`SCRIPT_0`, `SCRIPT_1`, …) */
const isScriptInput = (input: string): boolean => /^SCRIPT_\d+$/.test(input);

/**
 * Whether `SCRIPT_n` stages in a controller chain can be safely bypassed without leaving a zero base feeding a `MULT`
 * stage: safe only when at least one non-script `ADD` stage precedes every non-script `MULT` stage. If a `SCRIPT_n`
 * `ADD` stage is the sole provider before a `MULT`, dropping it would evaluate `0 × MULT = 0`, so callers fall back
 */
function canBypassScriptSteps(allSteps: readonly { input: string; add: boolean }[]): boolean {
  let sawNonScriptAdd = false;
  for (const c of allSteps) {
    if (isScriptInput(c.input)) continue;
    if (c.add) sawNonScriptAdd = true;
    else if (!sawNonScriptAdd) return false;
  }
  return sawNonScriptAdd;
}

/** Nominal value for a charge / battery LUT (1 on 0..1 tables, 100 on 0..100 percentage tables) */
const nominalChargeFor = (lut: Lut): number => (lut.length && lut[lut.length - 1][0] > 2 ? Math.min(100, lut[lut.length - 1][0]) : 1);

/** The inputs a boost controller may read that a full-throttle straight-line curve can stand at */
const CONTROL_INPUTS = new Set([
  'RPMS',
  'RPM',
  'GEAR',
  'GAS',
  'THROTTLE',
  'BRAKE',
  'STEER',
  'STEER_ANGLE',
  'STEERING',
  'SPEED_KMH',
  'SPEEDKMH',
  'SPEED',
  'SLIP',
  'WHEEL_SLIP',
  'SLIPRATIO_MAX',
  'SLIP_RATIO_MAX',
  'SLIPRATIO_AVG',
  'SLIP_RATIO_AVG',
  'SLIPRATIO_AVERAGE',
  'LATG',
  'LAT_G',
  'G_LAT',
  'OVERSTEER_FACTOR',
  'OVERSTEER',
  'SLIPANGLE_FRONT_AVERAGE',
  'SLIPANGLE_FRONT_AVG',
  'SLIPANGLE_FRONT_MAX',
  'SLIPANGLE_REAR_AVERAGE',
  'SLIPANGLE_REAR_AVG',
  'SLIPANGLE_REAR_MAX',
  'REAR_SPEED_RATIO',
  'TURBO',
  'BOOST',
  'ERS_CHARGE',
  'BATTERY',
  'KERS_CHARGE',
  'SOC',
  'CONST',
]);

/**
 * A turbo's boost controller (ctrl_turboN.ini for [TURBO_N]): AC sets the turbo's wastegate from its controllers in
 * turn, each a table of one input added to (ADD) or multiplying (MULT) the value so far, which its DOWN_LIMIT and
 * UP_LIMIT then hold. Read at full throttle; undefined when there is none, null when one reads an unsupported input
 * (or only SCRIPT_n inputs). SCRIPT_n stages alongside valid stages are bypassed rather than zeroing the boost
 */
function acBoostControl(mod: ModData, n: number): ((rpm: number, gear: number) => number) | null | undefined {
  const file = `ctrl_turbo${n}.ini`;
  if (!mod.has(file)) return undefined;
  const allSteps = mod
    .sections(file)
    .filter((s) => /^CONTROLLER_\d+$/.test(s))
    .sort((a, b) => Number(a.slice(11)) - Number(b.slice(11)))
    .map((s) => ({
      input: (mod.text(file, s, 'INPUT') ?? '').toUpperCase().trim(),
      add: (mod.text(file, s, 'COMBINATOR') ?? 'ADD').toUpperCase().trim() !== 'MULT',
      lut: mod.lutOf(file, s, 'LUT'),
      constVal: mod.num(file, s, 'CONST_VALUE'),
      lo: Number.isFinite(mod.num(file, s, 'DOWN_LIMIT')) ? mod.num(file, s, 'DOWN_LIMIT') : -Infinity,
      hi: Number.isFinite(mod.num(file, s, 'UP_LIMIT')) ? mod.num(file, s, 'UP_LIMIT') : Infinity,
    }));
  const hasScript = allSteps.some((c) => isScriptInput(c.input));
  if (hasScript && !canBypassScriptSteps(allSteps)) return null;
  const steps = hasScript ? allSteps.filter((c) => !isScriptInput(c.input)) : allSteps;
  if (!steps.length || steps.some((c) => !CONTROL_INPUTS.has(c.input) || (c.input !== 'CONST' && !c.lut.length))) return null;
  const gearing = steps.some((c) => c.input === 'SPEED_KMH' || c.input === 'SPEEDKMH' || c.input === 'SPEED') ? acGearing(mod) : null;
  return (rpm, gear) => {
    let v = 0;
    // The limits hold the value so far, not the table's: a pedal table of 0.86–1 under an UP_LIMIT of 0.7 caps the
    // wastegate at 0.7 bar (Kunos's 991 Turbo S), where holding the table would make the pedal table moot
    for (const c of steps) {
      let x: number;
      if (c.input === 'CONST') {
        x = Number.isFinite(c.constVal) ? c.constVal : 0;
      } else {
        let arg = 0;
        if (c.input === 'RPMS' || c.input === 'RPM') arg = rpm;
        else if (c.input === 'GEAR') arg = gear;
        else if (c.input === 'GAS' || c.input === 'THROTTLE' || c.input === 'REAR_SPEED_RATIO') arg = 1;
        else if (c.input === 'SPEED_KMH' || c.input === 'SPEEDKMH' || c.input === 'SPEED') arg = gearing ? gearing.kmh(rpm, gear) : 120;
        else if (c.input === 'TURBO' || c.input === 'BOOST') arg = Math.max(0, v);
        else if (c.input === 'ERS_CHARGE' || c.input === 'BATTERY' || c.input === 'KERS_CHARGE' || c.input === 'SOC') arg = nominalChargeFor(c.lut);
        x = lutAt(c.lut, arg);
      }
      v = Math.min(c.hi, Math.max(c.lo, c.add ? v + x : v * x));
    }
    return Math.max(0, v);
  };
}

/**
 * What an AWD2 centre coupling's controllers (ctrl_awd2.ini) read, as the car accelerates hard in a straight line: the
 * gear, the axles turning together (a rear-to-front speed ratio of 1, no oversteer, no slip angles), 60 km/h, full
 * throttle, off the brakes
 */
const AWD2_INPUTS: Record<string, (gear: number) => number> = {
  GEAR: (g) => g,
  REAR_SPEED_RATIO: () => 1,
  OVERSTEER_FACTOR: () => 0,
  OVERSTEER: () => 0,
  SLIPANGLE_FRONT_AVERAGE: () => 0,
  SLIPANGLE_FRONT_AVG: () => 0,
  SLIPANGLE_FRONT_MAX: () => 0,
  SLIPANGLE_REAR_AVERAGE: () => 0,
  SLIPANGLE_REAR_AVG: () => 0,
  SLIPANGLE_REAR_MAX: () => 0,
  SLIP: () => 0,
  WHEEL_SLIP: () => 0,
  SLIPRATIO_MAX: () => 0,
  SLIP_RATIO_MAX: () => 0,
  SLIPRATIO_AVG: () => 0,
  SLIP_RATIO_AVG: () => 0,
  LATG: () => 0,
  LAT_G: () => 0,
  STEER: () => 0,
  STEER_ANGLE: () => 0,
  STEERING: () => 0,
  SPEED_KMH: () => 60,
  SPEEDKMH: () => 60,
  SPEED: () => 60,
  BRAKE: () => 0,
  GAS: () => 1,
  THROTTLE: () => 1,
};

/**
 * An AWD2 car's centre coupling as its controllers set it (ctrl_awd2.ini): AC replaces CENTRE_MAX_TORQUE with their
 * value, each a table of one input added to (ADD) or multiplying (MULT) the value so far, held by its DOWN_LIMIT and
 * UP_LIMIT. Read in each forward gear (`AWD2_INPUTS`): [gear, Nm] points. Undefined without controllers, null when one
 * reads an input a straight-line run can't stand at (or only SCRIPT_n inputs)
 */
function acAwd2Control(mod: ModData, gears: number): [number, number][] | null | undefined {
  const file = 'ctrl_awd2.ini';
  if (!mod.has(file)) return undefined;
  const allSteps = mod
    .sections(file)
    .filter((s) => /^CONTROLLER_\d+$/.test(s))
    .sort((a, b) => Number(a.slice(11)) - Number(b.slice(11)))
    .map((s) => ({
      input: (mod.text(file, s, 'INPUT') ?? '').toUpperCase().trim(),
      add: (mod.text(file, s, 'COMBINATOR') ?? 'ADD').toUpperCase().trim() !== 'MULT',
      lut: mod.lutOf(file, s, 'LUT'),
      constVal: mod.num(file, s, 'CONST_VALUE'),
      lo: Number.isFinite(mod.num(file, s, 'DOWN_LIMIT')) ? mod.num(file, s, 'DOWN_LIMIT') : -Infinity,
      hi: Number.isFinite(mod.num(file, s, 'UP_LIMIT')) ? mod.num(file, s, 'UP_LIMIT') : Infinity,
    }));
  if (!allSteps.length) return undefined;
  const hasScript = allSteps.some((c) => isScriptInput(c.input));
  if (hasScript && !canBypassScriptSteps(allSteps)) return null;
  const steps = hasScript ? allSteps.filter((c) => !isScriptInput(c.input)) : allSteps;
  if (!steps.length || steps.some((c) => c.input !== 'CONST' && (!AWD2_INPUTS[c.input] || !c.lut.length))) return null;
  return Array.from({ length: Math.max(1, gears) }, (_, i) => {
    let v = 0;
    for (const c of steps) {
      const x = c.input === 'CONST' ? (Number.isFinite(c.constVal) ? c.constVal : 0) : lutAt(c.lut, AWD2_INPUTS[c.input](i + 1));
      v = Math.min(c.hi, Math.max(c.lo, c.add ? v + x : v * x));
    }
    return [i + 1, Math.max(0, v)] as [number, number];
  });
}

interface AcTurbo {
  turbo: TurboData;
  section: string;
  /** Its controller's wastegate at full throttle (`acBoostControl`), the boost law's own cap when it has none */
  control?: (rpm: number, gear: number) => number;
  /** The boost law's cap, MAX_BOOST, where a controller sets the wastegate instead of WASTEGATE */
  lawMax: number;
  /** The forward gears a controller reading the gear is read in */
  gears: number;
}

/** The car's turbos (engine.ini [TURBO_n]) as the game's turbo law: boost = max · (rpm / reference)^gamma, capped */
function acTurbos(mod: ModData): AcTurbo[] {
  const gears = Math.max(1, mod.num('drivetrain.ini', 'GEARS', 'COUNT') || 1);
  return mod
    .sections('engine.ini')
    .filter((s) => /^TURBO_\d+$/.test(s))
    .sort((a, b) => Number(a.slice(6)) - Number(b.slice(6)))
    .map((s) => {
      const t = (k: string) => mod.num('engine.ini', s, k);
      // A key the turbo leaves out reads as 0 (the game's reader taken to give 0, as for ers.ini): no LAG_UP, LAG_DN is no lag
      const t0 = (k: string) => (Number.isFinite(t(k)) ? t(k) : 0);
      const control = acBoostControl(mod, Number(s.slice(6))) ?? undefined;
      const wastegate = t('WASTEGATE');
      const lawMax = t('MAX_BOOST');
      // AC's lag is the share of the gap to the boost kept each physics step, 333 a second (`acLagSeconds`)
      const lag = (k: string) => acLagSeconds(t0(k));
      // A REFERENCE_RPM of 0 (or none): the law's rpm ÷ 0 is full boost at any speed, as from 1 rpm (the check's least)
      const reference = t0('REFERENCE_RPM') > 0 ? t0('REFERENCE_RPM') : 1;
      const turbo: TurboData = {
        maxBoost: Math.min(lawMax, Number.isFinite(wastegate) && wastegate > 0 ? wastegate : Infinity),
        referenceRpm: reference,
        gamma: t('GAMMA'),
        spoolUpS: lag('LAG_UP'),
        spoolRefRpm: reference,
        spoolDownS: lag('LAG_DN'),
        displayMaxBoostBar: 0,
      };
      // A controlled turbo's cap: the most its controller lets it make, in any gear, up to 20 000 rpm
      if (control) {
        let most = 0;
        for (let rpm = 0; rpm <= 20_000; rpm += 250) for (let g = 1; g <= gears; g++) most = Math.max(most, Math.min(turboSteadyBoost({ ...turbo, maxBoost: lawMax }, rpm), control(rpm, g)));
        turbo.maxBoost = most;
      }
      // The gauge's top: DISPLAY_MAX_BOOST, or with none above 0 (a negative one) the turbo's full boost
      turbo.displayMaxBoostBar = t('DISPLAY_MAX_BOOST') > 0 ? t('DISPLAY_MAX_BOOST') : turbo.maxBoost;
      return { section: s, turbo, control, lawMax, gears };
    })
    .filter((x) => x.turbo.maxBoost > 0);
}

/**
 * Full-throttle boost of all the car's turbos together at `rpm` (AC adds them). A controlled turbo's boost is its law's
 * held under its controller's wastegate; where a controller reads the gear, the gear that boosts most at that rpm (the
 * base model has one power curve for every gear)
 */
const acBoost = (turbos: AcTurbo[], rpm: number): number => {
  const inGear = (gear: number) =>
    turbos.reduce((b, t) => b + (t.control ? Math.min(turboSteadyBoost({ ...t.turbo, maxBoost: t.lawMax }, rpm), t.control(rpm, gear)) : turboSteadyBoost(t.turbo, rpm)), 0);
  if (!turbos.some((t) => t.control)) return inGear(1);
  return Math.max(...Array.from({ length: Math.max(...turbos.map((t) => t.gears)) }, (_, i) => inGear(i + 1)));
};

/**
 * Each forward gear's torque against the curve's (which is boosted as the gear that boosts most, `acBoost`): the mean
 * over the top half of the rev range of (1 + the gear's boost) / (1 + the most boost). Undefined when every gear boosts
 * alike (to 0.5 %), as where no controller reads the gear
 */
function acBoostByGear(turbos: AcTurbo[], limiter: number): [number, number][] | undefined {
  if (!turbos.some((t) => t.control) || !(limiter > 0)) return undefined;
  const gears = Math.max(...turbos.map((t) => t.gears));
  const inGear = (gear: number, rpm: number) =>
    turbos.reduce((b, t) => b + (t.control ? Math.min(turboSteadyBoost({ ...t.turbo, maxBoost: t.lawMax }, rpm), t.control(rpm, gear)) : turboSteadyBoost(t.turbo, rpm)), 0);
  const shares: [number, number][] = [];
  for (let g = 1; g <= gears; g++) {
    let sum = 0;
    let n = 0;
    for (let rpm = limiter / 2; rpm <= limiter; rpm += limiter / 40) {
      sum += (1 + inGear(g, rpm)) / (1 + acBoost(turbos, rpm));
      n++;
    }
    shares.push([g, Math.min(1, sum / n)]);
  }
  return gears > 1 && shares.some(([, k]) => k < 0.995) ? shares : undefined;
}

/**
 * The engine's torque table: the one engine.ini [HEADER] POWER_CURVE names (a file, or a table written in its place),
 * power.lut when it names none or its file isn't in the data
 */
function acTorqueTable(mod: ModData): { lut: [number, number][]; name: string } {
  const named = mod.text('engine.ini', 'HEADER', 'POWER_CURVE');
  const name = named && (named.startsWith('(') || mod.has(named)) ? named : 'power.lut';
  return { lut: rising(mod.lut(name).filter(([rpm]) => rpm >= 0)), name: name.startsWith('(') ? 'engine.ini [HEADER] POWER_CURVE' : name };
}

/** The rev limiter (rpm): engine.ini LIMITER, or where the torque table ends when that is 0 (AC's "no limiter") */
function acLimiter(mod: ModData, torque: Lut): { rpm: number; from: string } {
  const limiter = mod.num('engine.ini', 'ENGINE_DATA', 'LIMITER');
  if (limiter > 0) return { rpm: limiter, from: 'engine.ini [ENGINE_DATA] LIMITER' };
  const end = [...torque].reverse().find(([, nm]) => nm > 0)?.[0] ?? NaN;
  return { rpm: end, from: 'the end of the torque table (engine.ini [ENGINE_DATA] LIMITER is 0: no limiter)' };
}

/**
 * The highest engine speed up to the limiter at which the engine still makes a tenth of its peak torque (rpm). A
 * drivable engine pulls nearly to its limiter (every car of the library past half of it); a traffic car made for a
 * server's AI script has a table that dies at 2000 rpm of a 9000 rpm limiter, the script driving it instead
 */
function pullsToRpm(torque: Lut, limiter: number): number {
  const within = torque.filter(([rpm]) => rpm <= limiter);
  const peak = Math.max(0, ...within.map(([, nm]) => nm));
  let top = 0;
  for (let rpm = 0; rpm <= limiter; rpm += limiter / 400) if (lutAt(torque, rpm) >= 0.1 * peak) top = rpm;
  return peak > 0 ? top : 0;
}

/** Whether the engine's data can drive the car: it makes torque at least halfway to its limiter */
const engineDrives = (torque: Lut, limiter: number): boolean => torque.length >= 2 && limiter > 0 && pullsToRpm(torque, limiter) >= 0.5 * limiter;

/** The car's default tyre compound: its tyres.ini section suffix ('' for FRONT / REAR, `_n` for FRONT_n) */
const PSI_PA = 6894.757;

/**
 * The brakes' torque at a wheel of each axle together (`maxTorqueNm`: the front wheel takes its share, the rear the
 * rest), their front share, and their pads' friction against disc temperature as a share of its best.
 *
 * An extension's advanced brakes (`brakes.ini [_EXTENSION] USE_ADVANCED_SYSTEM=1`) work the torque out from the
 * line pressure: `[DATA2] MAX_PRESSURE_SUM` (psi) split to the axles by FRONT_SHARE, the rear's held back above
 * PRESSURE_THRESHOLD_REAR to REDUCTION_RATIO_REAR of the rise, on each axle's pistons (`PISTON_DIAMETER_n`) at its
 * discs' radius (`DISC_EFFECTIVE_RADIUS`), times the pads' friction (`[TEMPS_*] PERF_CURVE`, their μ, about 0.4). On the
 * cars it was checked against that gives MAX_TORQUE back within a few per cent at the pads' best, and a front share
 * of 65–75 % where FRONT_SHARE says 50 %; read as AC's own brakes (MAX_TORQUE × the curve) they would brake at 40 %.
 * A PERF_CURVE of the pads' μ without the switch (its best under 0.75) is put as a share of its best too
 */
export function acBrakes(mod: ModData): { maxTorqueNm: number; frontShare: number; torqueFrom: string; shareFrom: string; pads: [number, number][]; padsFrom: string } {
  const brk = (s: string, k: string) => mod.num('brakes.ini', s, k);
  const curve = (axle: 'FRONT' | 'REAR') => rising(mod.lutOf('brakes.ini', `TEMPS_${axle}`, 'PERF_CURVE'));
  const front = curve('FRONT');
  const rear = curve('REAR');
  const best = (lut: Lut) => (lut.length ? Math.max(...lut.map(([, y]) => y)) : NaN);
  const own = { maxTorqueNm: brk('DATA', 'MAX_TORQUE'), frontShare: brk('DATA', 'FRONT_SHARE'), torqueFrom: 'brakes.ini [DATA] MAX_TORQUE', shareFrom: 'brakes.ini [DATA] FRONT_SHARE' };
  const advanced = mod.text('brakes.ini', '_EXTENSION', 'USE_ADVANCED_SYSTEM')?.trim() === '1' && brk('DATA2', 'MAX_PRESSURE_SUM') > 0;
  const padsOf = (why: string) => {
    const peak = best(front);
    return peak > 0 ? { pads: front.map(([x, y]) => [x, y / peak] as [number, number]), padsFrom: `brakes.ini [TEMPS_FRONT] PERF_CURVE (${why}: as a share of its best, ${peak.toFixed(3)})` } : { pads: front, padsFrom: 'brakes.ini [TEMPS_FRONT] PERF_CURVE' };
  };
  if (advanced) {
    const area = (axle: string) => {
      let a = 0;
      for (let i = 0; i < 32; i++) {
        const d = brk(axle, `PISTON_DIAMETER_${i}`);
        if (d > 0) a += (Math.PI * d * d) / 4;
      }
      return a;
    };
    const sum = brk('DATA2', 'MAX_PRESSURE_SUM') * PSI_PA;
    const share = brk('DATA', 'FRONT_SHARE');
    const threshold = brk('DATA2', 'PRESSURE_THRESHOLD_REAR') * PSI_PA;
    const ratio = brk('DATA2', 'REDUCTION_RATIO_REAR');
    const rearPressure = (p: number) => (threshold > 0 && p > threshold ? threshold + (p - threshold) * (Number.isFinite(ratio) ? Math.max(0, ratio) : 1) : p);
    const muF = best(front);
    const muR = best(rear) || muF;
    const tf = muF * sum * share * area('FRONT') * brk('FRONT', 'DISC_EFFECTIVE_RADIUS');
    const tr = muR * rearPressure(sum * (1 - share)) * area('REAR') * brk('REAR', 'DISC_EFFECTIVE_RADIUS');
    if (tf > 0 && tr >= 0 && share > 0 && share < 1) {
      const from = "brakes.ini [DATA2] MAX_PRESSURE_SUM, [FRONT]/[REAR] PISTON_DIAMETER_n, DISC_EFFECTIVE_RADIUS, the pads' best μ (an extension's advanced brakes)";
      return {
        maxTorqueNm: tf + tr,
        frontShare: tf / (tf + tr),
        torqueFrom: from,
        shareFrom: `${from}: FRONT_SHARE of the pressure${threshold > 0 ? ', the rear held back above PRESSURE_THRESHOLD_REAR' : ''}, by torque`,
        ...padsOf("the pads' μ"),
      };
    }
  }
  if (best(front) > 0 && best(front) < 0.75) return { ...own, ...padsOf("the pads' μ, not a share") };
  return { ...own, pads: front, padsFrom: 'brakes.ini [TEMPS_FRONT] PERF_CURVE' };
}

function defaultCompound(mod: ModData): string {
  const i = mod.num('tyres.ini', 'COMPOUND_DEFAULT', 'INDEX');
  return Number.isFinite(i) && i > 0 && mod.sections('tyres.ini').includes(`FRONT_${i}`) ? `_${i}` : '';
}

/** An aero element of aero.ini at the car's static ride: its CL·A and CD·A at its set angle and its height off the road */
interface AeroElement {
  section: string;
  name: string;
  area: number;
  /** [x, y above the CG, z ahead of it] */
  position: number[];
  angle: number;
  cl: Lut;
  cd: Lut;
  ghCl: Lut;
  ghCd: Lut;
  yawClGain: number;
  /** At the static setup */
  clA: number;
  cdA: number;
  /** The aero map this element stands for, read at the static ride (`acAeroMap`) */
  map?: AcAeroMap;
}

/** Reference road speed (km/h) at which speed-dependent aero map trims are evaluated */
const AERO_REF_SPEED_KMH = 200;

/**
 * An aero map (an extension's `aero.ini [MAP_n]`): the body's CL·A and CD·A (`CL_MULT`, `CD_MULT`) times
 * two-way tables over the ride heights at the pickups (columns the front's, rows the rear's), the front's share of the
 * downforce (its table plus `BALANCE_OFFSET`), and tables of yaw, roll, speed and steer: multipliers on CL and CD,
 * additions to the share. The cars that have one carry most of their downforce in it, their WING_n elements the wings
 * alone. The tables are put on the CL table's heights
 */
export interface AcAeroMap {
  section: string;
  /** How the map was picked (setup.ini [AEROMAP]'s default, or the first) */
  picked: string;
  clA: number;
  cdA: number;
  front: number[];
  rear: number[];
  /** [rear][front] multipliers on CL·A and CD·A, and the front's share (BALANCE_OFFSET in) */
  cl: number[][];
  cd: number[][];
  balance: number[][];
  yawCl: Lut;
  yawCd: Lut;
  yawBalance: Lut;
  rollCl: Lut;
  rollCd: Lut;
  rollBalance: Lut;
  /** Speed or steering tables that vary across speed/lock (not dynamically modelled, named) */
  speed: string[];
  /** Details for each varying speed/steer table: what operating point was folded and what stays unmodelled */
  speedNotes: Record<string, string>;
  /** Speed or steering trims folded into clA / cdA / balance at the operating point (200 km/h or 0°) */
  speedFolded: string[];
  delays: { front: number; rear: number; drag: number };
}

/** Bilinear look-up in a two-way table, held at its edges */
function table2dAt(t: Pick<Table2d, 'cols' | 'rows' | 'values'>, col: number, row: number): number {
  const at = (keys: number[], x: number): [number, number, number] => {
    if (!Number.isFinite(x)) {
      const mid = Math.floor(keys.length / 2);
      return [mid, mid, 0];
    }
    if (x <= keys[0]) return [0, 0, 0];
    const last = keys.length - 1;
    if (x >= keys[last]) return [last, last, 0];
    let i = 0;
    while (keys[i + 1] < x) i++;
    return [i, i + 1, (x - keys[i]) / (keys[i + 1] - keys[i])];
  };
  const [c0, c1, tc] = at(t.cols, col);
  const [r0, r1, tr] = at(t.rows, row);
  const v = (r: number, c: number) => t.values[r][c];
  const top = v(r0, c0) + (v(r0, c1) - v(r0, c0)) * tc;
  const bottom = v(r1, c0) + (v(r1, c1) - v(r1, c0)) * tc;
  return top + (bottom - top) * tr;
}

/** The map setup.ini picks by default: `[AEROMAP] DEFAULT` is a row of its `LUT` (`name|map index`) */
function pickedAeroMap(mod: ModData, maps: string[]): { section: string; picked: string } {
  const def = mod.num('setup.ini', 'AEROMAP', 'DEFAULT');
  if (Number.isFinite(def)) {
    const lutName = mod.text('setup.ini', 'AEROMAP', 'LUT');
    const rows = (lutName ? (mod.fileText(lutName) ?? '') : '')
      .split(/\r?\n/)
      .map((l) => l.replace(/(;|\/\/).*$/, '').trim())
      .filter((l) => l.includes('|'))
      .map((l) => Number(l.split('|')[1].trim()));
    const index = Number.isFinite(rows[def]) ? rows[def] : def;
    if (maps.includes(`MAP_${index}`)) return { section: `MAP_${index}`, picked: `setup.ini [AEROMAP] DEFAULT=${def}` };
  }
  return maps.includes('MAP_0') ? { section: 'MAP_0', picked: 'the first' } : { section: maps[0], picked: 'the first' };
}

/** The car's aero map, the one its setup picks by default: null when it has none, or none the game can read */
export function acAeroMap(mod: ModData): AcAeroMap | null {
  const maps = mod
    .sections('aero.ini')
    .filter((s) => /^MAP_\d+$/.test(s))
    .sort((a, b) => Number(a.slice(4)) - Number(b.slice(4)));
  if (!maps.length) return null;
  const { section, picked } = pickedAeroMap(mod, maps);
  const n = (k: string, or: number) => {
    const v = mod.num('aero.ini', section, k);
    return Number.isFinite(v) ? v : or;
  };
  const table = (k: string) => mod.table2dOf('aero.ini', section, k);
  const cl = table('MAP_CL_RH');
  const cd = table('MAP_CD_RH');
  const grid = cl ?? cd;
  if (!grid) return null;
  // An offset adds to the ride height the tables read: the table's heights less it
  const front = grid.cols.map((x) => x - n('FRONT_RH_OFFSET', 0));
  const rear = grid.rows.map((x) => x - n('REAR_RH_OFFSET', 0));
  // Another table on other heights: read at the base table's
  const onGrid = (t: Table2d | null, or: number, add = 0) =>
    grid.rows.map((r, i) =>
      grid.cols.map(
        (c, j) =>
          (t
            ? t.cols.length === grid.cols.length &&
              t.rows.length === grid.rows.length &&
              t.cols.every((x, k) => x === grid.cols[k]) &&
              t.rows.every((x, k) => x === grid.rows[k])
              ? t.values[i][j]
              : table2dAt(t, c, r)
            : or) + add,
      ),
    );
  const lut = (k: string, flat: number): Lut => {
    const l = rising(mod.lutOf('aero.ini', section, k));
    return l.length >= 2 ? l : [[-30, flat], [30, flat]];
  };
  // Speed & steer tables: fold constant trims completely, and fold the operating point (200 km/h for speed, 0° for
  // steer) of varying tables while accurately documenting the unmodelled variation
  let speedClMult = 1;
  let speedCdMult = 1;
  let speedBalOffset = 0;
  const speed: string[] = [];
  const speedNotes: Record<string, string> = {};
  const speedFolded: string[] = [];
  for (const k of ['MAP_SPEED_CL', 'MAP_SPEED_CD', 'MAP_SPEED_BALANCE', 'MAP_STEER_CL', 'MAP_STEER_CD', 'MAP_STEER_BALANCE'] as const) {
    const l = rising(mod.lutOf('aero.ini', section, k));
    if (!l.length) continue;
    const isBal = /BALANCE/.test(k);
    const flat = isBal ? 0 : 1;
    if (!l.some(([, y]) => Math.abs(y - flat) > 1e-3)) continue;
    const isSpeed = /SPEED/.test(k);
    const refX = isSpeed ? AERO_REF_SPEED_KMH : 0;
    const refVal = lutAt(l, refX);
    const varies = l.some(([, y]) => Math.abs(y - refVal) > 1e-3);
    const refLabel = isSpeed ? `${AERO_REF_SPEED_KMH} km/h` : '0°';
    let folded = false;
    if (Number.isFinite(refVal) && Math.abs(refVal - flat) > 1e-3) {
      if (isBal) {
        speedBalOffset += refVal;
        folded = true;
      } else if (refVal > 0) {
        if (k.endsWith('_CL')) speedClMult *= refVal;
        else speedCdMult *= refVal;
        folded = true;
      }
    }
    const fmtVal = isBal ? `${refVal >= 0 ? '+' : ''}${Number(refVal.toPrecision(4))}` : `×${Number(refVal.toPrecision(4))}`;
    if (folded) speedFolded.push(`${k} (${varies ? `${refLabel} ` : ''}${fmtVal})`);
    if (varies) {
      speed.push(k);
      speedNotes[k] = folded
        ? `a ${isSpeed ? 'speed' : 'steering'}-varying table on the map: its ${refLabel} operating point (${fmtVal}) is folded into the map, while dynamic variation with ${isSpeed ? 'speed' : 'steering lock'} is not modelled`
        : `a ${isSpeed ? 'speed' : 'steering'}-varying table on the map (flat at ${refLabel}): dynamic variation with ${isSpeed ? 'speed' : 'steering lock'} is not modelled`;
    }
  }
  const balance = onGrid(table('MAP_BALANCE_RH'), 0.5, n('BALANCE_OFFSET', 0) + speedBalOffset).map((r) => r.map((v) => Math.min(1, Math.max(0, v))));
  const clA = n('CL_MULT', 1) * speedClMult;
  const cdA = Math.max(0, n('CD_MULT', 1)) * speedCdMult;
  return {
    section,
    picked,
    clA,
    cdA,
    front,
    rear,
    cl: onGrid(cl, 1),
    cd: onGrid(cd, 1),
    balance,
    yawCl: lut('MAP_YAW_CL', 1),
    yawCd: lut('MAP_YAW_CD', 1),
    yawBalance: lut('MAP_YAW_BALANCE', 0),
    rollCl: lut('MAP_ROLL_CL', 1),
    rollCd: lut('MAP_ROLL_CD', 1),
    rollBalance: lut('MAP_ROLL_BALANCE', 0),
    speed,
    speedNotes,
    speedFolded,
    delays: { front: n('FRONT_FORCE_DELAY', NaN), rear: n('REAR_FORCE_DELAY', NaN), drag: n('DRAG_FORCE_DELAY', NaN) },
  };
}

/** An aero map's CL, CD and front share at ride heights (m) at the pickups */
function aeroMapAt(map: AcAeroMap, frontRh: number, rearRh: number): { cl: number; cd: number; balance: number } {
  const at = (values: number[][]) => table2dAt({ cols: map.front, rows: map.rear, values }, frontRh, rearRh);
  return { cl: at(map.cl), cd: at(map.cd), balance: at(map.balance) };
}

// ---------------------------------------------------------------------------------------------------------------------
// COSMIC extended suspension (`TYPE=COSMIC` / `[COSMIC_*]` / `[SPRING_*]` / `[DAMPER_*]` / `[ARB_*]`)
// ---------------------------------------------------------------------------------------------------------------------

export interface AcCosmicAxle {
  axle: 'FRONT' | 'REAR';
  /** Equivalent corner wheel rate (N/m) when explicitly declared; undefined when omitted so the base's rate stands */
  springRate?: number;
  springFrom?: string;
  /** Progressive spring rate at the wheel (N/m², >= 0) */
  progressiveRate: number;
  progressiveFrom?: string;
  /** Motion ratio used for coilover/shock-axis conversions (1 = already at the wheel) */
  motionRatio: number;
  /** Rod length / static spring preload (m) */
  rodLength: number;
  /** Wheel centre height in body frame (m, negative = below CG) when explicitly declared */
  baseY?: number;
  baseYFrom?: string;
  /** Track width (m, > 0) when explicitly declared */
  track?: number;
  trackFrom?: string;
  /** Unsprung hub mass per corner (kg, > 0) when explicitly declared */
  hubMass?: number;
  hubMassFrom?: string;
  /** Static camber (deg) when explicitly declared */
  staticCamber?: number;
  camberFrom?: string;
  /** Anti-roll bar wheel rate (N/m, >= 0) when explicitly declared */
  arb?: number;
  arbFrom?: string;
  /** Wheel-rate dampers (Ns/m, >= 0) and slow/fast knee thresholds (m/s, > 0) when explicitly declared */
  dampBump?: number;
  dampFastBump?: number;
  dampRebound?: number;
  dampFastRebound?: number;
  dampFastBumpThreshold?: number;
  dampFastReboundThreshold?: number;
  dampFrom?: string;
  /** Bumpstop / packer travel (m) and rate (N/m, > 0) when explicitly declared */
  bumpStopUp?: number;
  bumpStopDn?: number;
  packerRange?: number;
  bumpStopRate?: number;
  bumpStopFrom?: string;
  /** Optional heave (third) element */
  heave?: {
    springRate: number;
    progressiveRate: number;
    rodLength: number;
    packerRange: number;
    bumpStopUp: number;
    bumpStopRate: number;
    dampBump: number;
    dampFastBump: number;
    dampRebound: number;
    dampFastRebound: number;
    dampFastBumpThreshold: number;
    dampFastReboundThreshold: number;
    from: string;
  };
  /** Major COSMIC suspension channels omitted from the file (kept from the base model) */
  omitted: string[];
  /** Notes describing motion-ratio conversions or partial derivations */
  notes: string[];
}

/** Non-suspension COSMIC body/mount springs (driver seat/hip, engine mounts, exhaust, wings, etc.) */
const COSMIC_NON_SUSPENSION =
  /(?:^|[^A-Z0-9])(DRIVER|SEAT|HIP|NECK|HEAD|HELMET|BODY_MOUNT|ENGINE|MOTOR|EXHAUST|STEER_COLUMN|PEDAL|GEARBOX|DIFF_MOUNT|WING|FLAP|CHASSIS_FLEX)(?:$|[^A-Z0-9])/i;

/** Whether `suspensions.ini` defines a COSMIC extended suspension for `axle` */
function isCosmicAxle(mod: ModData, axle: 'FRONT' | 'REAR'): boolean {
  const type = (mod.text('suspensions.ini', axle, 'TYPE') ?? '').trim().toUpperCase();
  if (type === 'COSMIC') return true;
  const sections = mod.sections('suspensions.ini');
  const axlePat = new RegExp(`^(COSMIC_${axle}|SPRING_${axle}|${axle}_SPRING|COILOVER_${axle}|${axle}_COILOVER|DAMPER_${axle}|${axle}_DAMPER|ARB_${axle}|${axle}_ARB)(_\\d+)?$`);
  if (sections.some((s) => axlePat.test(s))) return true;
  const extUse = (mod.text('suspensions.ini', '_EXTENSION', 'USE_COSMIC') ?? mod.text('suspensions.ini', '_EXTENSION', 'COSMIC') ?? '').trim().toUpperCase();
  if (extUse === '1' || extUse === 'TRUE') return true;
  if ((mod.text('suspensions.ini', '_EXTENSION', 'SUSPENSION_TYPE') ?? '').trim().toUpperCase() === 'COSMIC') return true;
  return false;
}

/** Matching COSMIC sections of a given kind (`SPRING`, `DAMPER`, `ARB`, `HEAVE`, `COILOVER`, `BUMPSTOP`, …) for `axle` */
function cosmicSections(mod: ModData, axle: 'FRONT' | 'REAR', kinds: readonly string[]): string[] {
  const other = axle === 'FRONT' ? 'REAR' : 'FRONT';
  const axleRe = axle === 'FRONT' ? /(?:^|[^A-Z0-9])(?:FRONT|[LR]F|F[LR])(?:$|[^A-Z0-9])/ : /(?:^|[^A-Z0-9])(?:REAR|[LR]R|R[LR])(?:$|[^A-Z0-9])/;
  const otherRe = other === 'FRONT' ? /(?:^|[^A-Z0-9])(?:FRONT|[LR]F|F[LR])(?:$|[^A-Z0-9])/ : /(?:^|[^A-Z0-9])(?:REAR|[LR]R|R[LR])(?:$|[^A-Z0-9])/;
  const all = mod.sections('suspensions.ini');
  const out: string[] = [];
  for (const sec of all) {
    const metaTag = [
      sec,
      mod.text('suspensions.ini', sec, 'NAME'),
      mod.text('suspensions.ini', sec, 'BODY_A'),
      mod.text('suspensions.ini', sec, 'BODY_B'),
      mod.text('suspensions.ini', sec, 'TARGET'),
      mod.text('suspensions.ini', sec, 'LOCATION'),
      mod.text('suspensions.ini', sec, 'AXLE'),
      mod.text('suspensions.ini', sec, 'SIDE'),
    ]
      .filter(Boolean)
      .join(' ')
      .toUpperCase();
    // Skip non-suspension springs/dampers (e.g. driver hip/seat springs on karts, engine mounts, aero linkages)
    if (COSMIC_NON_SUSPENSION.test(metaTag)) continue;
    for (const kind of kinds) {
      if (new RegExp(`^(${kind}_${axle}|${axle}_${kind})(_\\d+)?$`).test(sec)) {
        if (!out.includes(sec)) out.push(sec);
      } else if (new RegExp(`^${kind}(_\\d+)?$`).test(sec)) {
        if (axleRe.test(metaTag) && !otherRe.test(metaTag) && !out.includes(sec)) out.push(sec);
      }
    }
  }
  return out;
}

/** Motion ratio declared in a COSMIC section (`MOTION_RATIO`, `INSTALL_RATE`, `INSTALLATION_RATIO`, `MR`, `LEVER_RATIO`), default 1 */
function cosmicMotionRatio(mod: ModData, sec: string): number {
  for (const k of ['MOTION_RATIO', 'INSTALL_RATE', 'INSTALLATION_RATIO', 'MR', 'LEVER_RATIO']) {
    const v = mod.num('suspensions.ini', sec, k);
    if (Number.isFinite(v) && v > 0.1 && v <= 3) return v;
  }
  return 1;
}

/**
 * Reads a COSMIC extended suspension axle (`TYPE=COSMIC` or `[COSMIC_*]` / `[SPRING_*]` / `[DAMPER_*]` / `[ARB_*]`):
 * extracts explicitly stated equivalent wheel rates (applying `MOTION_RATIO²` / `INSTALL_RATE²` when coilover/spring-axis
 * rates are given), progressive rates, dampers, ARB stiffness, bumpstops/packers, heave element, track, hub mass, camber,
 * and static ride height. When a COSMIC file only describes multi-body linkages (`BODY_A`/`BODY_B`/`POS_A`/`POS_B`) and
 * omits explicit wheel-rate parameters, leaves those fields undefined and lists them in `omitted` so the caller keeps the
 * base model's values and warns clearly rather than inventing fallback rates. Returns null for standard non-COSMIC axles.
 */
export function acCosmicAxle(mod: ModData, axle: 'FRONT' | 'REAR'): AcCosmicAxle | null {
  if (!isCosmicAxle(mod, axle)) return null;
  const sus = (s: string, k: string) => mod.num('suspensions.ini', s, k);
  const notes: string[] = [];
  const omitted: string[] = [];
  const cosmicSec = `COSMIC_${axle}`;
  const hasCosmicSec = mod.sections('suspensions.ini').includes(cosmicSec);
  const baseMr = hasCosmicSec ? cosmicMotionRatio(mod, cosmicSec) : cosmicMotionRatio(mod, axle);

  const springSecs = [...(hasCosmicSec ? [cosmicSec] : []), ...cosmicSections(mod, axle, ['SPRING', 'COILOVER']), axle];
  const damperSecs = [...(hasCosmicSec ? [cosmicSec] : []), ...cosmicSections(mod, axle, ['DAMPER', 'COILOVER']), axle];
  const arbSecs = [...(hasCosmicSec ? [cosmicSec] : []), ...cosmicSections(mod, axle, ['ARB']), 'ARB'];
  const stopSecs = [...(hasCosmicSec ? [cosmicSec] : []), ...cosmicSections(mod, axle, ['BUMPSTOP', 'PACKER', 'STOP', 'SPRING', 'COILOVER']), axle];
  const heaveSecs = [...cosmicSections(mod, axle, ['HEAVE', 'THIRD'])];

  const firstFinite = (secs: readonly string[], keys: readonly string[], accept: (v: number) => boolean = Number.isFinite): { value: number; sec: string; key: string } | null => {
    for (const sec of secs) {
      for (const key of keys) {
        const v = sus(sec, key);
        if (Number.isFinite(v) && accept(v)) return { value: v, sec, key };
      }
    }
    return null;
  };
  const mrFor = (sec: string): number => {
    if (sec === axle) return cosmicMotionRatio(mod, sec);
    const local = cosmicMotionRatio(mod, sec);
    return local !== 1 ? local : baseMr;
  };

  // Car mass and weight distribution (used only to calculate static deflection when explicit rates/stops exist)
  const rawMass = mod.num('car.ini', 'BASIC', 'TOTALMASS');
  const mass = Number.isFinite(rawMass) && rawMass > 100 ? rawMass : 1200;
  const rawCgLoc = sus('BASIC', 'CG_LOCATION');
  const cgLoc = Number.isFinite(rawCgLoc) && rawCgLoc > 0.1 && rawCgLoc < 0.9 ? rawCgLoc : 0.48;
  const share = axle === 'FRONT' ? cgLoc : 1 - cgLoc;

  // Hub mass (per corner, > 0) — only when explicitly stated
  const readHub = (ax: 'FRONT' | 'REAR') => {
    const secs = [ax, `COSMIC_${ax}`, ...cosmicSections(mod, ax, ['HUB', 'UPRIGHT'])];
    return firstFinite(secs, ['HUB_MASS', 'UNSPRUNG_MASS', 'MASS'], (v) => v > 0 && v < 0.2 * mass);
  };
  const hubHit = readHub(axle);
  const otherHubHit = readHub(axle === 'FRONT' ? 'REAR' : 'FRONT');
  const hubMass = hubHit ? hubHit.value : undefined;
  const hubMassFrom = hubHit ? `suspensions.ini [${hubHit.sec}] ${hubHit.key} (COSMIC)` : undefined;
  const estHub = hubMass ?? Math.round(Math.min(45, Math.max(15, 0.03 * mass)));
  const estOtherHub = otherHubHit ? otherHubHit.value : estHub;
  const sprungKg = Math.max(100, mass - 2 * estHub - 2 * estOtherHub);
  const staticLoadN = (sprungKg * G * share) / 2;
  const cornerSprungKg = staticLoadN / G;

  // Track width (> 0) — only when explicitly stated
  const trackHit =
    firstFinite([axle, ...(hasCosmicSec ? [cosmicSec] : []), 'BASIC'], ['TRACK', `TRACK_${axle}`], (v) => v > 0.4 && v < 4) ?? null;
  const track = trackHit ? trackHit.value : undefined;
  const trackFrom = trackHit ? `suspensions.ini [${trackHit.sec}] ${trackHit.key} (COSMIC)` : undefined;

  // Static camber (deg) — only when explicitly stated
  const camberHit = firstFinite([axle, ...(hasCosmicSec ? [cosmicSec] : [])], ['STATIC_CAMBER', 'CAMBER'], (v) => Math.abs(v) <= 15);
  const staticCamber = camberHit ? camberHit.value : undefined;
  const camberFrom = camberHit ? `suspensions.ini [${camberHit.sec}] ${camberHit.key} (COSMIC)` : undefined;

  // Optional heave (third) element — only when explicitly stated
  let heave: AcCosmicAxle['heave'];
  const heaveRateHit =
    firstFinite(heaveSecs, ['WHEEL_RATE', 'SPRING_RATE', 'RATE', 'K', 'STIFFNESS'], (v) => v > 0) ??
    (hasCosmicSec ? firstFinite([cosmicSec], ['HEAVE_SPRING_RATE', 'HEAVE_RATE'], (v) => v > 0) : null);
  if (heaveRateHit) {
    const hMr = heaveRateHit.key === 'WHEEL_RATE' ? 1 : cosmicMotionRatio(mod, heaveRateHit.sec);
    const hRate = heaveRateHit.value * hMr * hMr;
    const hProgHit = firstFinite(heaveSecs, ['PROGRESSIVE_SPRING_RATE', 'PROGRESSIVE_RATE', 'K_PROGRESSIVE'], (v) => v >= 0);
    const hProg = hProgHit ? hProgHit.value * hMr ** 3 : 0;
    const hRodHit = firstFinite(heaveSecs, ['ROD_LENGTH', 'PRELOAD_LENGTH']);
    const hRod = hRodHit ? hRodHit.value : 0;
    const hPackHit = firstFinite(heaveSecs, ['PACKER_RANGE', 'PACKER_TRAVEL'], (v) => v >= 0);
    const hUpHit = firstFinite(heaveSecs, ['BUMPSTOP_UP', 'MAX_COMPRESSION', 'BUMP_TRAVEL'], (v) => v >= 0);
    const hStopRateHit = firstFinite(heaveSecs, ['BUMP_STOP_RATE', 'BUMPSTOP_RATE', 'STOP_RATE'], (v) => v > 0);
    const hCrit = 2 * Math.sqrt(Math.max(15_000, hRate) * (2 * cornerSprungKg));
    const hDamp = (keys: readonly string[], def: number) => {
      const hit = firstFinite(heaveSecs, keys, (v) => v >= 0);
      return hit ? hit.value * hMr * hMr : Math.round(def);
    };
    const hThr = (keys: readonly string[], def: number) => {
      const hit = firstFinite(heaveSecs, keys, (v) => v > 0);
      return hit ? hit.value : def;
    };
    heave = {
      springRate: hRate,
      progressiveRate: hProg,
      rodLength: hRod,
      packerRange: hPackHit ? hPackHit.value : (hUpHit ? hUpHit.value : 0.05) + hRod + 0.02,
      bumpStopUp: hUpHit ? hUpHit.value : 0.05,
      bumpStopRate: hStopRateHit ? hStopRateHit.value * hMr * hMr : Math.round(Math.max(80_000, 3 * hRate)),
      dampBump: hDamp(['DAMP_BUMP', 'BUMP', 'SLOW_BUMP'], 0.35 * hCrit),
      dampFastBump: hDamp(['DAMP_FAST_BUMP', 'FAST_BUMP'], 0.2 * hCrit),
      dampRebound: hDamp(['DAMP_REBOUND', 'REBOUND', 'SLOW_REBOUND'], 0.5 * hCrit),
      dampFastRebound: hDamp(['DAMP_FAST_REBOUND', 'FAST_REBOUND'], 0.25 * hCrit),
      dampFastBumpThreshold: hThr(['DAMP_FAST_BUMPTHRESHOLD', 'FAST_BUMP_THRESHOLD'], 0.08),
      dampFastReboundThreshold: hThr(['DAMP_FAST_REBOUNDTHRESHOLD', 'FAST_REBOUND_THRESHOLD'], 0.1),
      from: `suspensions.ini [${heaveRateHit.sec}] ${heaveRateHit.key}${hMr !== 1 ? ` × MR² (${hMr})` : ''} (COSMIC heave)`,
    };
  }

  // Corner spring wheel rate (N/m): WHEEL_RATE directly, else SPRING_RATE/RATE/K/STIFFNESS × MR²
  // Never invent a fallback spring rate when omitted — leave undefined so the base model's rate stands.
  const wheelRateHit = firstFinite(springSecs, ['WHEEL_RATE'], (v) => v >= 0);
  const springRateHit = wheelRateHit ?? firstFinite(springSecs, ['SPRING_RATE', 'RATE', 'K', 'STIFFNESS'], (v) => v >= 0);
  let springRate: number | undefined;
  let springFrom: string | undefined;
  let motionRatio = baseMr;
  if (springRateHit && (springRateHit.value > 0 || (springRateHit.value === 0 && heave))) {
    const mr = springRateHit.key === 'WHEEL_RATE' ? 1 : mrFor(springRateHit.sec);
    motionRatio = mr;
    springRate = springRateHit.value * mr * mr;
    springFrom = `suspensions.ini [${springRateHit.sec}] ${springRateHit.key}${mr !== 1 ? ` × MR² (${mr})` : ''} (COSMIC)`;
    if (mr !== 1) notes.push(`spring wheel rate converted via MR=${mr}`);
  } else {
    omitted.push('spring rate');
  }
  const kEff = springRate !== undefined ? Math.max(15_000, springRate + 0.5 * (heave?.springRate ?? 0)) : undefined;

  // Progressive rate (N/m² at the wheel)
  const progHit = firstFinite(springSecs, ['PROGRESSIVE_SPRING_RATE', 'PROGRESSIVE_RATE', 'K_PROGRESSIVE', 'PROGRESSIVE_K'], (v) => v >= 0);
  const progMr = progHit ? mrFor(progHit.sec) : 1;
  const progressiveRate = progHit ? progHit.value * progMr ** 3 : 0;
  const progressiveFrom = progHit
    ? `suspensions.ini [${progHit.sec}] ${progHit.key}${progMr !== 1 ? ` × MR³ (${progMr})` : ''} (COSMIC)`
    : undefined;

  // Rod length / static spring preload (m)
  const rodHit = firstFinite(springSecs, ['ROD_LENGTH', 'PRELOAD_LENGTH', 'SPRING_PRELOAD']);
  const rodLength = rodHit ? rodHit.value : 0;

  // Static suspension offset from design position (only when spring rate is known)
  const kHeave = heave ? 0.5 * heave.springRate : 0;
  const dStatic =
    springRate !== undefined
      ? (staticLoadN - springRate * rodLength - kHeave * (heave?.rodLength ?? 0)) / Math.max(1, springRate + kHeave)
      : 0;

  // Bumpstop / packer / droop travel (m) and rate (N/m) — only when explicitly stated
  const upHit = firstFinite(stopSecs, ['BUMPSTOP_UP', 'BUMP_TRAVEL', 'UP_TRAVEL', 'MAX_COMPRESSION', 'STROKE'], (v) => v > 0);
  const dnHit = firstFinite(stopSecs, ['BUMPSTOP_DN', 'DROOP_TRAVEL', 'DN_TRAVEL', 'MAX_EXTENSION', 'REBOUND_TRAVEL'], (v) => v !== 0);
  const packerHit = firstFinite(stopSecs, ['PACKER_RANGE', 'PACKER_TRAVEL'], (v) => v >= 0);
  const stopRateHit = firstFinite(stopSecs, ['BUMP_STOP_RATE', 'BUMPSTOP_RATE', 'STOP_RATE', 'PACKER_RATE'], (v) => v > 0);
  let bumpStopUp: number | undefined;
  let bumpStopDn: number | undefined;
  let packerRange: number | undefined;
  let bumpStopRate: number | undefined;
  let bumpStopFrom: string | undefined;
  if (upHit || dnHit || packerHit || stopRateHit) {
    const shockTravelKey = (k: string) => k === 'MAX_COMPRESSION' || k === 'MAX_EXTENSION' || k === 'STROKE';
    const upMr = upHit && shockTravelKey(upHit.key) ? mrFor(upHit.sec) : 1;
    const dnMr = dnHit && shockTravelKey(dnHit.key) ? mrFor(dnHit.sec) : 1;
    bumpStopUp = upHit ? upHit.value / upMr : dStatic + 0.05;
    bumpStopDn = dnHit ? Math.abs(dnHit.value) / dnMr : Math.max(0.05, 0.07 - dStatic);
    if (bumpStopUp - dStatic < 0.002) bumpStopUp = dStatic + 0.04;
    if (bumpStopDn + dStatic < 0.005) bumpStopDn = Math.max(0.05, 0.05 - dStatic);
    packerRange = packerHit && packerHit.value - rodLength - dStatic >= 0 ? packerHit.value : bumpStopUp + rodLength + 0.02;
    const stopRateMr = stopRateHit ? mrFor(stopRateHit.sec) : 1;
    bumpStopRate = stopRateHit ? stopRateHit.value * stopRateMr * stopRateMr : Math.round(Math.max(80_000, 3 * (kEff ?? 40_000)));
    bumpStopFrom = `suspensions.ini [${(upHit ?? dnHit ?? packerHit ?? stopRateHit)!.sec}] COSMIC stops`;
  } else {
    omitted.push('bump stops');
  }

  // Anti-roll bar (N/m at the wheel) — only when explicitly stated
  const arbHit =
    firstFinite(['ARB'], [axle], (v) => v >= 0) ??
    firstFinite(arbSecs.filter((s) => s !== 'ARB'), ['ARB', 'ARB_RATE', 'ARB_STIFFNESS', 'STIFFNESS', 'RATE', 'K', 'SPRING_RATE'], (v) => v >= 0);
  const arbMr = arbHit && arbHit.sec !== 'ARB' ? cosmicMotionRatio(mod, arbHit.sec) : 1;
  const arb = arbHit ? arbHit.value * arbMr * arbMr : undefined;
  const arbFrom = arbHit
    ? `suspensions.ini [${arbHit.sec}] ${arbHit.key}${arbMr !== 1 ? ` × MR² (${arbMr})` : ''} (COSMIC)`
    : undefined;
  if (!arbHit) omitted.push('ARB');

  // Dampers (Ns/m at the wheel) — only when at least one explicit damper channel is declared
  const readDampHit = (keys: readonly string[]) => {
    const hit = firstFinite(damperSecs, keys, (v) => v >= 0);
    if (!hit) return null;
    const mr = mrFor(hit.sec);
    return { val: hit.value * mr * mr, sec: hit.sec };
  };
  const readThr = (keys: readonly string[], def: number) => {
    const hit = firstFinite(damperSecs, keys, (v) => v > 0);
    if (!hit) return def;
    const mr = hit.key.startsWith('DAMP_') ? 1 : mrFor(hit.sec);
    return hit.value / mr;
  };
  const dBumpHit = readDampHit(['DAMP_BUMP', 'BUMP', 'SLOW_BUMP', 'C_BUMP', 'DAMPING_BUMP', 'DAMPING']);
  const dRebHit = readDampHit(['DAMP_REBOUND', 'REBOUND', 'SLOW_REBOUND', 'C_REBOUND', 'DAMPING_REBOUND']);
  const dFastBumpHit = readDampHit(['DAMP_FAST_BUMP', 'FAST_BUMP']);
  const dFastRebHit = readDampHit(['DAMP_FAST_REBOUND', 'FAST_REBOUND']);
  let dampBump: number | undefined;
  let dampRebound: number | undefined;
  let dampFastBump: number | undefined;
  let dampFastRebound: number | undefined;
  let dampFastBumpThreshold: number | undefined;
  let dampFastReboundThreshold: number | undefined;
  let dampFrom: string | undefined;
  const anyDampHit = dBumpHit ?? dRebHit ?? dFastBumpHit ?? dFastRebHit;
  if (anyDampHit) {
    const cCrit = kEff !== undefined ? 2 * Math.sqrt(kEff * cornerSprungKg) : undefined;
    dampBump = dBumpHit?.val ?? (dRebHit ? Math.round(dRebHit.val * 0.7) : cCrit ? Math.round(0.45 * cCrit) : anyDampHit.val);
    dampRebound = dRebHit?.val ?? (dBumpHit ? Math.round(dBumpHit.val * 1.4) : cCrit ? Math.round(0.65 * cCrit) : anyDampHit.val);
    dampFastBump = dFastBumpHit?.val ?? Math.round(dampBump * 0.55);
    dampFastRebound = dFastRebHit?.val ?? Math.round(dampRebound * 0.55);
    dampFastBumpThreshold = readThr(['DAMP_FAST_BUMPTHRESHOLD', 'FAST_BUMP_THRESHOLD', 'BUMP_THRESHOLD'], 0.08);
    dampFastReboundThreshold = readThr(['DAMP_FAST_REBOUNDTHRESHOLD', 'FAST_REBOUND_THRESHOLD', 'REBOUND_THRESHOLD'], 0.1);
    dampFrom = `suspensions.ini [${anyDampHit.sec}] COSMIC dampers`;
  } else {
    omitted.push('dampers');
  }

  // Static ride height / BASEY — only when BASEY, ride height, or CG_HEIGHT is explicitly stated
  const tyreR = (() => {
    const r = mod.num('tyres.ini', axle, 'RADIUS');
    return Number.isFinite(r) && r > 0.15 ? r : 0.32;
  })();
  const tyreDefl = (() => {
    const baseRate = mod.num('tyres.ini', axle, 'RATE');
    const gain = mod.num('tyres.ini', axle, 'PRESSURE_SPRING_GAIN') || 0;
    const pStatic = mod.num('tyres.ini', axle, 'PRESSURE_STATIC');
    const pIdeal = mod.num('tyres.ini', axle, 'PRESSURE_IDEAL') || pStatic;
    const rate = Number.isFinite(baseRate) && baseRate > 10_000 ? baseRate + (Number.isFinite(pStatic) ? gain * (pIdeal - pStatic) : 0) : NaN;
    const cornerN = staticLoadN + estHub * G;
    return Number.isFinite(rate) && rate > 10_000 ? Math.min(0.08, Math.max(0.002, cornerN / rate)) : 0.012;
  })();
  const pickupY = mod.num('car.ini', 'RIDE', `PICKUP_${axle}_HEIGHT`);
  const baseYHit = firstFinite([axle, ...(hasCosmicSec ? [cosmicSec] : [])], ['BASEY']);
  let baseY: number | undefined;
  let baseYFrom: string | undefined;
  if (baseYHit && modBodyHeightM(tyreR, tyreDefl, baseYHit.value, dStatic) > 0.12) {
    baseY = baseYHit.value;
    baseYFrom = `suspensions.ini [${baseYHit.sec}] BASEY (COSMIC)`;
  } else {
    const rhHit = firstFinite([axle, ...(hasCosmicSec ? [cosmicSec] : []), 'BASIC'], ['DESIGN_RIDE_HEIGHT', 'RIDE_HEIGHT', 'STATIC_RIDE_HEIGHT'], (v) => v > 0 && v < 0.8);
    const cgHit = firstFinite([axle, ...(hasCosmicSec ? [cosmicSec] : []), 'COSMIC', 'BASIC'], ['CG_HEIGHT'], (v) => v > 0.15 && v < 1.5);
    if (rhHit) {
      const targetBodyH = Number.isFinite(pickupY) && pickupY < 0 ? Math.max(0.18, rhHit.value - pickupY) : Math.max(0.25, rhHit.value + 0.25);
      baseY = tyreR - tyreDefl - dStatic - targetBodyH;
      baseYFrom = `suspensions.ini [${rhHit.sec}] ${rhHit.key} (COSMIC static ride)`;
    } else if (cgHit) {
      baseY = tyreR - tyreDefl - dStatic - cgHit.value;
      baseYFrom = `suspensions.ini [${cgHit.sec}] ${cgHit.key} (COSMIC CG height)`;
    } else {
      omitted.push('ride height (BASEY)');
    }
  }

  return {
    axle,
    springRate,
    springFrom,
    progressiveRate,
    progressiveFrom,
    motionRatio,
    rodLength,
    baseY,
    baseYFrom,
    track,
    trackFrom,
    hubMass,
    hubMassFrom,
    staticCamber,
    camberFrom,
    arb,
    arbFrom,
    dampBump,
    dampFastBump,
    dampRebound,
    dampFastRebound,
    dampFastBumpThreshold,
    dampFastReboundThreshold,
    dampFrom,
    bumpStopUp,
    bumpStopDn,
    packerRange,
    bumpStopRate,
    bumpStopFrom,
    heave,
    omitted,
    notes,
  };
}

/**
 * Static ride: the CG's height and the body's height at each axle, on the first compound's tyres (mod-physics-import's
 * and the parity suite's rule, so a car's own data gives its config's heights back). Supports COSMIC axles cleanly
 */
function staticRide(mod: ModData) {
  const sus = (s: string, k: string) => mod.num('suspensions.ini', s, k);
  const cosmicF = acCosmicAxle(mod, 'FRONT');
  const cosmicR = acCosmicAxle(mod, 'REAR');
  const c = '';
  const mass = mod.num('car.ini', 'BASIC', 'TOTALMASS');
  const front = sus('BASIC', 'CG_LOCATION');
  const hubF = cosmicF ? (cosmicF.hubMass ?? sus('FRONT', 'HUB_MASS')) : sus('FRONT', 'HUB_MASS');
  const hubR = cosmicR ? (cosmicR.hubMass ?? sus('REAR', 'HUB_MASS')) : sus('REAR', 'HUB_MASS');
  const sprungKg = mass - 2 * hubF - 2 * hubR;
  const axle = (name: 'FRONT' | 'REAR') => {
    const cosmic = name === 'FRONT' ? cosmicF : cosmicR;
    const share = name === 'FRONT' ? front : 1 - front;
    const heave = `HEAVE_${name}`;
    const staticLoadN = (sprungKg * G * share) / 2;
    const stops = modCornerStops({
      staticLoadN,
      springRate: cosmic ? (cosmic.springRate ?? sus(name, 'SPRING_RATE')) : sus(name, 'SPRING_RATE'),
      rodLength: cosmic ? cosmic.rodLength : sus(name, 'ROD_LENGTH'),
      packerRange: cosmic ? (cosmic.packerRange ?? sus(name, 'PACKER_RANGE')) : sus(name, 'PACKER_RANGE'),
      bumpStopUp: cosmic ? (cosmic.bumpStopUp ?? sus(name, 'BUMPSTOP_UP')) : sus(name, 'BUMPSTOP_UP'),
      bumpStopDn: cosmic ? (cosmic.bumpStopDn ?? sus(name, 'BUMPSTOP_DN')) : sus(name, 'BUMPSTOP_DN'),
      heave: cosmic
        ? cosmic.heave
          ? { springRate: cosmic.heave.springRate, rodLength: cosmic.heave.rodLength, packerRange: cosmic.heave.packerRange, bumpStopUp: cosmic.heave.bumpStopUp }
          : undefined
        : Number.isFinite(sus(heave, 'SPRING_RATE'))
          ? { springRate: sus(heave, 'SPRING_RATE'), rodLength: sus(heave, 'ROD_LENGTH'), packerRange: sus(heave, 'PACKER_RANGE'), bumpStopUp: sus(heave, 'BUMPSTOP_UP') }
          : undefined,
    });
    const t = (k: string) => mod.num('tyres.ini', `${name}${c}`, k);
    const rate = t('RATE') + (t('PRESSURE_SPRING_GAIN') || 0) * ((t('PRESSURE_IDEAL') || t('PRESSURE_STATIC')) - t('PRESSURE_STATIC'));
    const hub = name === 'FRONT' ? hubF : hubR;
    const cornerN = staticLoadN + hub * G;
    const radius = t('RADIUS');
    const defl = cornerN / rate;
    const baseY = cosmic ? (cosmic.baseY ?? sus(name, 'BASEY')) : sus(name, 'BASEY');
    const staticOffset = Number.isFinite(stops.staticOffsetM) ? stops.staticOffsetM : 0;
    return { stops, staticLoadN, bodyHeight: modBodyHeightM(radius, defl, baseY, staticOffset), cosmic };
  };
  const f = axle('FRONT');
  const r = axle('REAR');
  const wheelbase = sus('BASIC', 'WHEELBASE');
  return {
    front: f,
    rear: r,
    cgHeight: f.bodyHeight + (r.bodyHeight - f.bodyHeight) * (1 - front),
    /** CG to the front and rear axles (m) */
    a: wheelbase * (1 - front),
    b: wheelbase * front,
    wheelbase,
  };
}

function aeroElements(mod: ModData): AeroElement[] {
  const ride = staticRide(mod);
  const elements = mod
    .sections('aero.ini')
    .filter((s) => /^WING_\d+$/.test(s))
    .map((s) => {
      const n = (k: string) => mod.num('aero.ini', s, k);
      const position = mod.vec('aero.ini', s, 'POSITION');
      const scale = (lut: Lut, k: number): Lut => lut.map(([x, y]) => [x, y * (Number.isFinite(k) ? k : 1)]);
      const cl = scale(mod.lutOf('aero.ini', s, 'LUT_AOA_CL'), n('CL_GAIN'));
      const cd = scale(mod.lutOf('aero.ini', s, 'LUT_AOA_CD'), n('CD_GAIN'));
      const ghCl = mod.lutOf('aero.ini', s, 'LUT_GH_CL');
      const ghCd = mod.lutOf('aero.ini', s, 'LUT_GH_CD');
      const area = n('CHORD') * n('SPAN');
      const angle = n('ANGLE') || 0;
      // The element's height off the road at static ride: the body's height under it, plus its own above the CG
      const z = position[2] ?? 0;
      const share = Math.min(1, Math.max(0, (z + ride.b) / ride.wheelbase));
      const h = ride.rear.bodyHeight + (ride.front.bodyHeight - ride.rear.bodyHeight) * share + (position[1] ?? 0);
      const gh = (lut: Lut) => (lut.length ? lutAt(lut, h) : 1);
      return {
        section: s,
        name: mod.text('aero.ini', s, 'NAME') ?? s,
        area,
        position,
        angle,
        cl,
        cd,
        ghCl,
        ghCd,
        yawClGain: n('YAW_CL_GAIN') || 0,
        clA: cl.length ? area * lutAt(cl, angle) * gh(ghCl) : 0,
        cdA: cd.length ? area * lutAt(cd, angle) * gh(ghCd) : 0,
      } as AeroElement;
    })
    .filter((e) => Number.isFinite(e.area) && e.area > 0);
  // The aero map, as one element at the static ride: placed where its front share puts its downforce
  const map = acAeroMap(mod);
  if (map) {
    const pickupF = mod.num('car.ini', 'RIDE', 'PICKUP_FRONT_HEIGHT');
    const pickupR = mod.num('car.ini', 'RIDE', 'PICKUP_REAR_HEIGHT');
    const frontRhRaw = ride.front.bodyHeight + (pickupF || 0);
    const rearRhRaw = ride.rear.bodyHeight + (pickupR || 0);
    const frontRh = Number.isFinite(frontRhRaw) ? frontRhRaw : 0.5 * (map.front[0] + map.front[map.front.length - 1]);
    const rearRh = Number.isFinite(rearRhRaw) ? rearRhRaw : 0.5 * (map.rear[0] + map.rear[map.rear.length - 1]);
    const at = aeroMapAt(map, frontRh, rearRh);
    const clA = map.clA * at.cl;
    const cdA = map.cdA * at.cd;
    elements.push({
      section: map.section,
      name: `aero map ${mod.text('aero.ini', map.section, 'NAME') ?? map.section}`,
      area: 1,
      position: [0, 0, at.balance * ride.wheelbase - ride.b],
      angle: 0,
      cl: [[0, clA]],
      cd: [[0, cdA]],
      ghCl: [],
      ghCd: [],
      yawClGain: 0,
      clA,
      cdA,
      map,
    });
  }
  return elements;
}

/** A lap's energy at or above this (kJ) is a road hybrid's: no limit the driver meets in a lap */
const UNLIMITED_KJ = 100_000;

/**
 * The motor's torque (`ers.ini [KINETIC] TORQUE_CURVE`, rpm → Nm, its negative points read as 0). Mods use the KERS
 * for other things: a curve that only pulls back (a large negative torque at the limiter's rpm) is a rev or speed
 * limiter, and one that is 0 everywhere a stand-in; neither is a motor (`lut` null, `why` says so). Null with no table
 */
function acMotorTorque(mod: ModData): { lut: Lut | null; why: string } | null {
  const raw = rising(mod.lutOf('ers.ini', 'KINETIC', 'TORQUE_CURVE'));
  if (raw.length < 2) return null;
  if (raw.some(([, nm]) => nm < 0) && !raw.some(([, nm]) => nm > 0)) return { lut: null, why: "its torque table only pulls the engine back (a mod's rev or speed limiter, not a motor)" };
  if (!raw.some(([, nm]) => nm > 0)) return { lut: null, why: 'its torque table is 0 everywhere: no motor' };
  return { lut: raw.map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]), why: '' };
}

/** Where a full-throttle run stands, for an ERS controller's inputs (`ERS_INPUTS`): its gear, road speed and rpm */
interface ErsState {
  gear: number;
  kmh: number;
  rpm: number;
}

/** An ERS controller's inputs on a straight at full throttle: no slip, no brake, no steering, no g sideways */
const ERS_INPUTS: Record<string, (s: ErsState) => number> = {
  GAS: () => 1,
  THROTTLE: () => 1,
  BRAKE: () => 0,
  GEAR: (s) => s.gear,
  SPEED_KMH: (s) => s.kmh,
  SPEEDKMH: (s) => s.kmh,
  SPEED: (s) => s.kmh,
  RPMS: (s) => s.rpm,
  RPM: (s) => s.rpm,
  SLIP: () => 0,
  WHEEL_SLIP: () => 0,
  SLIPRATIO_MAX: () => 0,
  SLIP_RATIO_MAX: () => 0,
  SLIPRATIO_AVG: () => 0,
  SLIP_RATIO_AVG: () => 0,
  SLIPRATIO_AVERAGE: () => 0,
  OVERSTEER_FACTOR: () => 0,
  OVERSTEER: () => 0,
  LATG: () => 0,
  LAT_G: () => 0,
  G_LAT: () => 0,
  STEER: () => 0,
  STEER_ANGLE: () => 0,
  STEERING: () => 0,
  SLIPANGLE_FRONT_AVERAGE: () => 0,
  SLIPANGLE_FRONT_AVG: () => 0,
  SLIPANGLE_FRONT_MAX: () => 0,
  SLIP_ANGLE_FRONT_AVERAGE: () => 0,
  SLIP_ANGLE_FRONT_AVG: () => 0,
  SLIP_ANGLE_FRONT_MAX: () => 0,
  SLIPANGLE_REAR_AVERAGE: () => 0,
  SLIPANGLE_REAR_AVG: () => 0,
  SLIPANGLE_REAR_MAX: () => 0,
  SLIP_ANGLE_REAR_AVERAGE: () => 0,
  SLIP_ANGLE_REAR_AVG: () => 0,
  SLIP_ANGLE_REAR_MAX: () => 0,
  REAR_SPEED_RATIO: () => 1,
};

/** Whether an AC controller input reads the battery / ERS state of charge */
const isChargeInput = (raw: string): boolean => raw === 'ERS_CHARGE' || raw === 'BATTERY' || raw === 'KERS_CHARGE' || raw === 'SOC';
/** Whether an AC controller input reads turbo boost pressure */
const isTurboInput = (raw: string): boolean => raw === 'TURBO' || raw === 'BOOST';

/**
 * The share of a hybrid's motor its delivery controllers let out (AC's `ctrl_ers_<n>.ini` for the rear motor,
 * `ctrl_ers_front_<n>.ini` for the front motors, n the ers.ini [KINETIC] DEFAULT_CONTROLLER the car starts with): each a
 * table of one input added to (ADD) or multiplying (MULT) the share so far, held by its DOWN_LIMIT and UP_LIMIT, read on
 * a straight at full throttle (`ERS_INPUTS`). Undefined without the file, null when a controller reads an input not
 * known here (or only SCRIPT_n inputs)
 */
function acErsControl(mod: ModData, front: boolean): { file: string; at: (s: ErsState) => number } | null | undefined {
  const n = Math.max(0, Math.round(mod.num('ers.ini', 'KINETIC', 'DEFAULT_CONTROLLER') || 0));
  const file = front ? `ctrl_ers_front_${n}.ini` : `ctrl_ers_${n}.ini`;
  if (!mod.has(file)) return undefined;
  const allSteps = mod
    .sections(file)
    .filter((sec) => /^CONTROLLER_\d+$/.test(sec))
    .sort((a, b) => Number(a.slice(11)) - Number(b.slice(11)))
    .map((sec) => ({
      input: (mod.text(file, sec, 'INPUT') ?? '').toUpperCase().trim(),
      add: (mod.text(file, sec, 'COMBINATOR') ?? 'ADD').toUpperCase().trim() !== 'MULT',
      lut: mod.lutOf(file, sec, 'LUT'),
      constVal: mod.num(file, sec, 'CONST_VALUE'),
      lo: Number.isFinite(mod.num(file, sec, 'DOWN_LIMIT')) ? mod.num(file, sec, 'DOWN_LIMIT') : -Infinity,
      hi: Number.isFinite(mod.num(file, sec, 'UP_LIMIT')) ? mod.num(file, sec, 'UP_LIMIT') : Infinity,
    }));
  if (!allSteps.length) return undefined;
  const hasScript = allSteps.some((c) => isScriptInput(c.input));
  if (hasScript && !canBypassScriptSteps(allSteps)) return null;
  const steps = hasScript ? allSteps.filter((c) => !isScriptInput(c.input)) : allSteps;
  const known = (inp: string) => Boolean(ERS_INPUTS[inp]) || inp === 'CONST' || isChargeInput(inp) || isTurboInput(inp);
  if (!steps.length || steps.some((c) => !known(c.input) || (c.input !== 'CONST' && !c.lut.length))) return null;
  const turbos = steps.some((c) => isTurboInput(c.input)) ? acTurbos(mod) : [];
  return {
    file,
    at: (st) => {
      let v = 0;
      for (const c of steps) {
        let x: number;
        if (c.input === 'CONST') x = Number.isFinite(c.constVal) ? c.constVal : 0;
        else if (isChargeInput(c.input)) x = lutAt(c.lut, nominalChargeFor(c.lut));
        else if (isTurboInput(c.input)) x = lutAt(c.lut, turbos.length ? acBoost(turbos, st.rpm) : 0);
        else x = lutAt(c.lut, ERS_INPUTS[c.input](st));
        v = Math.min(c.hi, Math.max(c.lo, c.add ? v + x : v * x));
      }
      return Math.max(0, v);
    },
  };
}

/** The car's gearing and wheels, for a motor's road speed: km/h at an engine rpm in a gear, a wheel rpm's km/h, and back */
interface AcGearing {
  count: number;
  kmh: (rpm: number, gear: number) => number;
  wheelKmh: (wheelRpm: number, front: boolean) => number;
  rpmAt: (kmh: number, gear: number) => number;
}

function acGearing(mod: ModData): AcGearing | null {
  const count = mod.num('drivetrain.ini', 'GEARS', 'COUNT');
  const final = mod.num('drivetrain.ini', 'GEARS', 'FINAL');
  const ratio = (g: number) => mod.num('drivetrain.ini', 'GEARS', `GEAR_${g}`);
  const c = defaultCompound(mod);
  const rear = mod.num('tyres.ini', `REAR${c}`, 'RADIUS');
  const frontR = mod.num('tyres.ini', `FRONT${c}`, 'RADIUS');
  if (!(count >= 1) || !(final > 0) || !(rear > 0) || !(ratio(count) > 0)) return null;
  const g = (gear: number) => Math.min(count, Math.max(1, gear));
  const wheelKmh = (wheelRpm: number, front: boolean) => ((wheelRpm * Math.PI) / 30) * (front && frontR > 0 ? frontR : rear) * 3.6;
  return {
    count,
    wheelKmh,
    kmh: (rpm, gear) => wheelKmh(rpm / (ratio(g(gear)) * final), false),
    rpmAt: (kmh, gear) => ((kmh / 3.6 / rear) * 30 * ratio(g(gear)) * final) / Math.PI,
  };
}

/**
 * A hybrid's motor at the crank (`ers.ini [KINETIC] TORQUE_CURVE`, rpm → Nm), for a base without one to carry in its
 * engine: a road hybrid's (its lap's energy unlimited, MAX_KJ_PER_LAP), which helps the engine whenever it pulls, as
 * much as its delivery controller lets it at full throttle in top gear (`acErsControl`; `gearShare`, a gear's share
 * against top gear's, where the controller holds it back in the low gears). Null when there is none, or when its energy
 * is a race car's ration (`why` says so)
 */
function acHybridAssist(mod: ModData): { lut: Lut; why: string; gearShare?: (gear: number, rpm: number) => number } | { lut: null; why: string } | null {
  if (!mod.has('ers.ini')) return null;
  const motor = acMotorTorque(mod);
  if (!motor) return null;
  if (!motor.lut) return { lut: null, why: motor.why };
  const kj = mod.num('ers.ini', 'KINETIC', 'MAX_KJ_PER_LAP');
  if (kj > 0 && kj < UNLIMITED_KJ) return { lut: null, why: `a race hybrid's motor, ${Math.round(kj / 1000)} MJ a lap: the base model has no hybrid to ration it` };
  const why = "ers.ini [KINETIC] TORQUE_CURVE (a road hybrid's motor, its energy unlimited: added to the engine's torque";
  const control = acErsControl(mod, false);
  const gearing = acGearing(mod);
  if (!control || !gearing) return { lut: motor.lut, why: `${why})` };
  const top = gearing.count;
  const share = (gear: number, rpm: number) => control.at({ gear, rpm, kmh: gearing.kmh(rpm, gear) });
  return {
    lut: motor.lut.map(([rpm, nm]): [number, number] => [rpm, nm * share(top, rpm)]),
    why: `${why}, × ${control.file}, its delivery at full throttle in top gear)`,
    gearShare: (gear, rpm) => {
      const t = share(top, rpm);
      return t > 0 ? share(gear, rpm) / t : 1;
    },
  };
}

/**
 * A hybrid's electric front axle (`ers.ini [FRONT_MOTORS] TORQUE_CURVE`, the game's own since its 918 Spyder, and
 * an extension's: the front wheels' rpm → the motors' torque on the axle; the 918's lets go at 2029 rpm, its real
 * front axle's 265 km/h), × its delivery controller at full throttle (`acErsControl`: the 918's also lets go by its road
 * speed), for the simulation's electric axle (`EAxleData`). A road hybrid's only (its lap's energy unlimited,
 * MAX_KJ_PER_LAP), on a car whose engine drives the rear wheels or all four; null when there is none, `lut` null when it
 * can't be carried (`why`)
 */
export function acFrontMotor(mod: ModData): { lut: Lut | null; why: string } | null {
  if (!mod.has('ers.ini') || !mod.sections('ers.ini').includes('FRONT_MOTORS')) return null;
  const raw = rising(mod.lutOf('ers.ini', 'FRONT_MOTORS', 'TORQUE_CURVE'));
  if (raw.length < 2 || !raw.some(([, nm]) => nm > 0)) return { lut: null, why: 'its torque table is missing or 0 everywhere: no motor' };
  const kj = mod.num('ers.ini', 'KINETIC', 'MAX_KJ_PER_LAP');
  if (kj > 0 && kj < UNLIMITED_KJ) return { lut: null, why: `a race hybrid's front motors, ${Math.round(kj / 1000)} MJ a lap: the electric axle has no battery to ration` };
  if ((mod.text('drivetrain.ini', 'TRACTION', 'TYPE') ?? 'RWD').toUpperCase() === 'FWD') return { lut: null, why: 'front motors on a front-wheel-drive car: the electric axle drives the axle the engine does not' };
  const table = raw.map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]);
  const control = acErsControl(mod, true);
  const gearing = acGearing(mod);
  if (control === null) return { lut: table, why: "its delivery controller reads an input not known here: the table at full strength" };
  if (!control || !gearing) return { lut: table, why: '' };
  // The table's points, and the wheel rpm of each road speed the controller's tables change at
  const perRpm = gearing.wheelKmh(1, true);
  const speedPoints = mod
    .sections(control.file)
    .filter((sec) => /^CONTROLLER_\d+$/.test(sec) && /^SPEED_?KMH$/i.test(mod.text(control.file, sec, 'INPUT') ?? ''))
    .flatMap((sec) => mod.lutOf(control.file, sec, 'LUT').map(([kmh]) => kmh / perRpm))
    .filter((r) => r > table[0][0] && r < table[table.length - 1][0]);
  const rpms = [...new Set([...table.map(([r]) => r), ...speedPoints])].sort((a, b) => a - b);
  // Each road speed in the gear a car accelerating flat out is in there: the lowest one under its limiter (a controller
  // by GEAR holds the motors back in some gears: the 9X8's lets go in seventh)
  const top = gearing.count;
  const limiter = acLimiter(mod, acTorqueTable(mod).lut).rpm;
  const gearAt = (kmh: number) => {
    for (let g = 1; g < top; g++) if (!(limiter > 0) || gearing.rpmAt(kmh, g) <= limiter) return g;
    return top;
  };
  const lut = rising(
    rpms.map((rpm): [number, number] => {
      const kmh = rpm * perRpm;
      const gear = gearAt(kmh);
      return [rpm, lutAt(table, rpm) * control.at({ gear, kmh, rpm: gearing.rpmAt(kmh, gear) })];
    }),
  );
  if (!lut.some(([, nm]) => nm > 0)) return { lut: null, why: `its delivery controller (${control.file}) never lets it drive at full throttle: no motor` };
  return { lut, why: `× ${control.file}, its delivery at full throttle in the gear it is in` };
}

/**
 * The electric front axle's peak power (W): its torque × the wheels' speed, at its best point up to the car's top speed
 * (the limiter in top gear), past which its table is never reached
 */
function frontMotorPeakW(mod: ModData, table?: Lut | null): number {
  const lut = table === undefined ? acFrontMotor(mod)?.lut : table;
  if (!lut) return 0;
  const gearing = acGearing(mod);
  const limiter = acLimiter(mod, acTorqueTable(mod).lut).rpm;
  const maxRpm = gearing && limiter > 0 ? gearing.kmh(limiter, gearing.count) / gearing.wheelKmh(1, true) : Infinity;
  const points: (readonly [number, number])[] = [...lut.filter(([rpm]) => rpm <= maxRpm), ...(Number.isFinite(maxRpm) ? [[maxRpm, lutAt(lut, maxRpm)] as const] : [])];
  return Math.max(0, ...points.map(([rpm, nm]) => (nm * rpm * Math.PI) / 30));
}

// ---------------------------------------------------------------------------------------------------------------------
// A hybrid's or an electric car's drive (`ElectricDriveData`): its motors, its battery and its modes, from ers.ini and
// its controllers, on any base but an F1 car's (which runs its rules' ERS: `mapErs`)
// ---------------------------------------------------------------------------------------------------------------------

/** AC's ERS controller inputs, as the simulation's delivery controls read them (`DeliveryInput`) */
const AC_DELIVERY_INPUTS: Record<string, DeliveryInput> = {
  GAS: 'throttle',
  THROTTLE: 'throttle',
  BRAKE: 'brake',
  GEAR: 'gear',
  SPEED_KMH: 'speedKmh',
  SPEEDKMH: 'speedKmh',
  SPEED: 'speedKmh',
  RPMS: 'rpm',
  RPM: 'rpm',
  SLIP: 'slipRatioMax',
  WHEEL_SLIP: 'slipRatioMax',
  SLIPRATIO_MAX: 'slipRatioMax',
  SLIP_RATIO_MAX: 'slipRatioMax',
  SLIPRATIO_AVG: 'slipRatioAvg',
  SLIP_RATIO_AVG: 'slipRatioAvg',
  SLIPRATIO_AVERAGE: 'slipRatioAvg',
  LATG: 'latG',
  LAT_G: 'latG',
  G_LAT: 'latG',
  STEER: 'steer',
  STEER_ANGLE: 'steer',
  STEERING: 'steer',
  OVERSTEER_FACTOR: 'oversteer',
  OVERSTEER: 'oversteer',
  SLIPANGLE_FRONT_MAX: 'frontSlipAngleMax',
  SLIP_ANGLE_FRONT_MAX: 'frontSlipAngleMax',
  SLIPANGLE_FRONT_AVG: 'frontSlipAngleAvg',
  SLIPANGLE_FRONT_AVERAGE: 'frontSlipAngleAvg',
  SLIP_ANGLE_FRONT_AVG: 'frontSlipAngleAvg',
  SLIP_ANGLE_FRONT_AVERAGE: 'frontSlipAngleAvg',
  SLIPANGLE_REAR_MAX: 'rearSlipAngleMax',
  SLIP_ANGLE_REAR_MAX: 'rearSlipAngleMax',
  SLIPANGLE_REAR_AVG: 'rearSlipAngleAvg',
  SLIPANGLE_REAR_AVERAGE: 'rearSlipAngleAvg',
  SLIP_ANGLE_REAR_AVG: 'rearSlipAngleAvg',
  SLIP_ANGLE_REAR_AVERAGE: 'rearSlipAngleAvg',
  REAR_SPEED_RATIO: 'rearSpeedRatio',
};

/** AC's physics step (s): a controller's FILTER sets how far its value moves toward its table's each step */
const AC_STEP_S = 0.003;
/** A filter that never moves (FILTER 1), as a time constant (s) */
const FROZEN_FILTER_S = 1e6;
/** A stage's limits where its DOWN_LIMIT and UP_LIMIT are both 0: none */
const NO_LIMIT = 1e6;

/** A motor that delivers its whole table on the throttle: where the data has no controller for it */
const FULL_ON_THROTTLE: DeliveryStage[] = [{ input: 'throttle', combine: 'add', lut: [[0, 0], [1, 1]], min: 0, max: 1 }];

/** A delivery controller with no stages: the game's output is then 0 */
const NO_DELIVERY: DeliveryStage[] = [{ input: 'none', combine: 'add', lut: [[0, 0], [1, 0]], min: -1e6, max: 1e6 }];

/** A mode that spends the battery rather than holding its charge, by its name (a hot lap's, a qualifying run's) */
const SPENDING_MODE = /hot\s*-?\s*lap|quali|attack|\bpush\b|boost/i;

/** What a battery that never runs flat holds (J): a car whose data gives its motors no DISCHARGE_TIME */
const UNLIMITED_BATTERY_J = 1e12;

/**
 * An AC ERS controller file (`ctrl_ers_<n>.ini`, `ctrl_ers_front_<n>.ini`) as a delivery control (`DeliveryControl`),
 * read as the game reads it: CONTROLLER_0, CONTROLLER_1… up to the first missing, each INPUT's table (LUT) added to
 * (ADD) or multiplying (MULT) the value so far (any other COMBINATOR zeroes it), held by DOWN_LIMIT and UP_LIMIT (a
 * missing one 0; both 0, not held), its FILTER moving its value (1 − FILTER) × 4/3 of the way to its table's each 3 ms
 * step, as a time constant. INPUT=CONST is its CONST_VALUE; ERS_CHARGE/BATTERY is evaluated at nominal full charge (the
 * simulation already stops delivery when empty); TURBO/BOOST maps boost pressure onto throttle on turbo cars; SCRIPT_n
 * stages alongside valid controllers are bypassed so they never zero out the motor, while other unknown inputs read 0
 */
function acDeliveryControl(mod: ModData, file: string): { control: DeliveryStage[]; dropped: string[]; readsZero: string[] } {
  const control: DeliveryStage[] = [];
  const dropped: string[] = [];
  const readsZero: string[] = [];
  const secs: string[] = [];
  for (let n = 0; mod.sections(file).includes(`CONTROLLER_${n}`); n++) secs.push(`CONTROLLER_${n}`);
  const parsedMeta = secs.map((sec) => {
    const raw = (mod.text(file, sec, 'INPUT') ?? '').toUpperCase().trim();
    const comb = (mod.text(file, sec, 'COMBINATOR') ?? '').toUpperCase().trim();
    const knownValid = !isScriptInput(raw) && (Boolean(AC_DELIVERY_INPUTS[raw]) || raw === 'CONST' || isChargeInput(raw) || isTurboInput(raw));
    return { input: raw, add: comb === 'ADD', knownValid, comb };
  });
  const canBypassScript = canBypassScriptSteps(
    parsedMeta.filter((s) => isScriptInput(s.input) || (s.knownValid && (s.comb === 'ADD' || s.comb === 'MULT'))),
  );
  let maxTurboBoost: number | null = null;
  for (const sec of secs) {
    if (control.length >= 16) {
      dropped.push(`${sec} (past 16 controllers)`);
      continue;
    }
    const raw = (mod.text(file, sec, 'INPUT') ?? '').toUpperCase().trim();
    const comb = (mod.text(file, sec, 'COMBINATOR') ?? '').toUpperCase().trim();
    // Script-driven stages alongside valid controllers are bypassed only when a non-script ADD establishes the base
    if (isScriptInput(raw) && canBypassScript) {
      dropped.push(`${sec} (${raw}: script-driven stage bypassed so remaining controllers stay active)`);
      continue;
    }
    let input: DeliveryInput = AC_DELIVERY_INPUTS[raw] ?? 'none';
    let lut: [number, number][];
    if (raw === 'CONST') {
      const c = mod.num(file, sec, 'CONST_VALUE');
      const v = Number.isFinite(c) ? c : 0;
      lut = [[0, v], [1, v]];
      input = 'none';
    } else if (isChargeInput(raw)) {
      const rawLut = rising(mod.lutOf(file, sec, 'LUT'));
      const v = rawLut.length ? lutAt(rawLut, nominalChargeFor(rawLut)) : 1;
      lut = [[0, v], [1, v]];
      input = 'none';
    } else if (isTurboInput(raw)) {
      const rawLut = rising(mod.lutOf(file, sec, 'LUT'));
      if (maxTurboBoost === null) {
        const turbos = acTurbos(mod);
        maxTurboBoost = turbos.length ? Math.max(...turbos.map((t) => t.turbo.maxBoost)) : 0;
      }
      if (maxTurboBoost > 0 && rawLut.length >= 2) {
        lut = rising(rawLut.map(([x, y]) => [x / maxTurboBoost!, y]));
        if (lut.length === 1) lut = [lut[0], [lut[0][0] + 1, lut[0][1]]];
        input = 'throttle';
      } else {
        const v = rawLut.length ? lutAt(rawLut, 0) : 0;
        lut = [[0, v], [1, v]];
        input = 'none';
      }
    } else {
      lut = rising(mod.lutOf(file, sec, 'LUT'));
      // An empty table is 0 everywhere, a one-point table that point's value
      if (lut.length === 0) lut = [[0, 0], [1, 0]];
      else if (lut.length === 1) lut = [lut[0], [lut[0][0] + 1, lut[0][1]]];
      if (!AC_DELIVERY_INPUTS[raw]) readsZero.push(`${sec} (${raw || 'no input'})`);
    }
    const lo = mod.num(file, sec, 'DOWN_LIMIT');
    const hi = mod.num(file, sec, 'UP_LIMIT');
    const down = Number.isFinite(lo) ? lo : 0;
    const up = Number.isFinite(hi) ? hi : 0;
    const held = down !== 0 || up !== 0;
    const fl = mod.num(file, sec, 'FILTER');
    const a = Math.min(1, Math.max(0, (1 - (Number.isFinite(fl) ? fl : 0)) * (4 / 3)));
    const filterS = a >= 1 ? undefined : a <= 0 ? FROZEN_FILTER_S : Number((-AC_STEP_S / Math.log(1 - a)).toPrecision(4));
    // Any other combinator zeroes the value so far: a table of 0 multiplying it
    const zeroes = comb !== 'ADD' && comb !== 'MULT';
    if (zeroes) dropped.push(`${sec} (COMBINATOR ${comb || 'missing'}: it zeroes the delivery so far, as in the game)`);
    control.push({
      input: zeroes ? 'none' : input,
      combine: comb === 'ADD' ? 'add' : 'mult',
      lut: zeroes ? [[0, 0], [1, 0]] : lut.slice(0, 64),
      min: held ? down : -NO_LIMIT,
      max: held ? Math.max(down, up) : NO_LIMIT,
      ...(filterS !== undefined ? { filterS } : {}),
    });
  }
  return { control, dropped, readsZero };
}

export interface AcElectricDrive {
  /** The drive, null with no motor that can drive the car (`skips` says why) */
  drive: ElectricDriveData | null;
  /** The motor at the gearbox (ers.ini [KINETIC] TORQUE_CURVE, rpm → Nm, 0 or more) and its peak power (W) */
  crank: Lut | null;
  crankPeakW: number;
  /** Its drag off the throttle (COAST_CURVE, rpm → Nm, 0 or more), empty without one */
  coast: Lut;
  /** The motors on the front axle ([FRONT_MOTORS] TORQUE_CURVE, the wheels' rpm → Nm on the axle) and their peak (W) */
  axle: Lut | null;
  axlePeakW: number;
  /** What the battery holds (J), and how that was read */
  batteryJ: number;
  battery: string;
  /** The modes, as the converter's notes say them */
  modes: string;
  /** What is left out, and why: [what, why] */
  skips: [string, string][];
  /** From kers.ini (a KERS at the crank: `acKersDrive`), not ers.ini */
  kers?: boolean;
}

/**
 * A hybrid's or an electric car's drive (`ElectricDriveData`) from its ers.ini and its controllers:
 * - the motor at the gearbox, [KINETIC] TORQUE_CURVE (a KERS that only pulls back is a mod's limiter: `acMotorTorque`),
 *   and the motors on the front axle, [FRONT_MOTORS] TORQUE_CURVE (not on a front-wheel-drive car);
 * - an electric car where the engine's table makes no power and the motor at the gearbox drives it;
 * - the battery: each motor's DISCHARGE_TIME is how long it empties it at its peak power, so the battery holds that
 *   energy (the mean of the two where both have one), and never runs flat where neither has;
 * - the modes: each `ctrl_ers_<n>.ini` (the motor at the gearbox) and `ctrl_ers_front_<n>.ini` (the front's) a mode, its
 *   name the HEADER's, the car starting in DEFAULT_CONTROLLER's; a motor without a controller delivers its table on the
 *   throttle. A road hybrid's (no lap's ration, MAX_KJ_PER_LAP) holds its charge from the engine at part throttle, as
 *   Porsche's Race Hybrid does, at its motor at the gearbox's peak power, but in a mode named for spending it (a hot
 *   lap's); AC itself charges only from braking (CHARGE_K);
 * - a race hybrid's ration, MAX_KJ_PER_LAP, a lap's energy from the battery; its motors take the brakes' work within their
 *   power, a road hybrid's up to 0.5 g of the braking
 */
export function acElectricDrive(mod: ModData): AcElectricDrive | null {
  if (!mod.has('ers.ini')) return null;
  const sections = mod.sections('ers.ini');
  const skips: [string, string][] = [];
  const motor = sections.includes('KINETIC') ? acMotorTorque(mod) : null;
  if (motor && !motor.lut) skips.push(['ers.ini [KINETIC]', motor.why]);
  const crank = motor?.lut ?? null;
  let axle: Lut | null = null;
  if (sections.includes('FRONT_MOTORS')) {
    const raw = rising(mod.lutOf('ers.ini', 'FRONT_MOTORS', 'TORQUE_CURVE'));
    if (raw.length < 2 || !raw.some(([, nm]) => nm > 0)) skips.push(['ers.ini [FRONT_MOTORS]', 'its torque table is missing or 0 everywhere: no motor']);
    else if ((mod.text('drivetrain.ini', 'TRACTION', 'TYPE') ?? 'RWD').toUpperCase() === 'FWD') skips.push(['ers.ini [FRONT_MOTORS]', 'front motors on a front-wheel-drive car: the electric axle drives the axle the engine does not']);
    else axle = raw.map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]);
  }
  const coast = rising(mod.lutOf('ers.ini', 'KINETIC', 'COAST_CURVE')).map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]);
  const crankPeakW = crank ? lutPeakPowerW(crank) : 0;
  const axlePeakW = axle ? lutPeakPowerW(axle) : 0;
  const empty = { crank, crankPeakW, coast, axle, axlePeakW, batteryJ: 0, battery: '', modes: '', skips };
  if (!crank && !axle) return { ...empty, drive: null };
  const torque = acTorqueTable(mod).lut;
  const electricOnly = !!crank && torque.length >= 2 && !engineDrives(torque, acLimiter(mod, torque).rpm);
  const kj = mod.num('ers.ini', 'KINETIC', 'MAX_KJ_PER_LAP');
  const rationed = kj > 0 && kj < UNLIMITED_KJ;

  // The battery: each motor's seconds at its peak power
  const held: { what: string; j: number }[] = [];
  const crankMs = mod.num('ers.ini', 'KINETIC', 'DISCHARGE_TIME');
  const axleMs = mod.num('ers.ini', 'FRONT_MOTORS', 'DISCHARGE_TIME');
  if (crank && crankMs > 0) held.push({ what: `[KINETIC] DISCHARGE_TIME ${crankMs} ms × ${Math.round(crankPeakW / 1000)} kW`, j: (crankMs / 1000) * crankPeakW });
  if (axle && axleMs > 0) held.push({ what: `[FRONT_MOTORS] DISCHARGE_TIME ${axleMs} ms × ${Math.round(axlePeakW / 1000)} kW`, j: (axleMs / 1000) * axlePeakW });
  const batteryJ = held.length ? held.reduce((a, b) => a + b.j, 0) / held.length : UNLIMITED_BATTERY_J;
  const battery = held.length
    ? `ers.ini ${held.map((x) => x.what).join(' and ')}: ${(batteryJ / 3.6e6).toFixed(2)} kWh${held.length > 1 ? ' (the mean of the two)' : ''}`
    : 'ers.ini (no DISCHARGE_TIME: a battery that never runs flat)';

  // The battery as the game keeps it, where its motors say how long they empty it in: drawn down by their delivery,
  // filled by braking and the engine's overrun (CHARGE_K), the MGU-H's boost ([HEAT] CHARGE_K) on a turbo engine
  const accounting = acDriveAccounting(mod, !!axle, skips);
  // The modes: one for each ctrl_ers_<n>.ini, as the game reads them (up to the first missing), each with the front's
  // of the same number. Kept as the game keeps it, a car whose [KINETIC] table is 0 still draws on the battery by its
  // controller (the game's front-motor-only hybrids do); otherwise such a car's modes are its front controllers'
  const crankDemand = !!crank || !!accounting;
  const lead = crankDemand ? 'ctrl_ers_' : 'ctrl_ers_front_';
  const numbers: number[] = [];
  for (let n = 0; n < 8 && mod.has(`${lead}${n}.ini`); n++) numbers.push(n);
  const control = (file: string, have: boolean): DeliveryStage[] | undefined => {
    if (!have) return undefined;
    if (!mod.has(file)) {
      skips.push([file, 'missing: its motor delivers its table on the throttle']);
      return FULL_ON_THROTTLE;
    }
    const read = acDeliveryControl(mod, file);
    if (read.dropped.length) skips.push([file, read.dropped.join(', ')]);
    if (read.readsZero.length) skips.push([file, `${read.readsZero.join(', ')}: an input the game reads as 0 (an extension script's, or one it doesn't know), read as 0 here too`]);
    if (read.control.length) return read.control;
    // No CONTROLLER_0 (a header line run into it): the game's delivery is 0 in this mode
    skips.push([file, 'no CONTROLLER_0: its motor delivers nothing in this mode, as in the game']);
    return NO_DELIVERY;
  };
  const named = new Map<string, number>();
  const modes: ElectricDriveMode[] = (numbers.length ? numbers : [-1]).map((n) => {
    const crankFile = `ctrl_ers_${n}.ini`;
    const axleFile = `ctrl_ers_front_${n}.ini`;
    const header = n < 0 ? undefined : (mod.text(crankFile, 'HEADER', 'NAME') ?? mod.text(axleFile, 'HEADER', 'NAME'))?.trim();
    const given = header || (n < 0 ? (electricOnly ? 'Electric' : 'Hybrid') : `Mode ${n + 1}`);
    // Two controllers of one name (a mod's copy of one): told apart on the dial by their count
    const seen = (named.get(given.toLowerCase()) ?? 0) + 1;
    named.set(given.toLowerCase(), seen);
    const name = seen > 1 ? `${given.slice(0, 36)} ${seen}` : given.slice(0, 40);
    // (a battery kept as the game keeps it is charged only as the game charges it)
    const charges = !!crank && !rationed && !electricOnly && !accounting && !SPENDING_MODE.test(name);
    const crankControl = control(crankFile, crankDemand);
    const axleControl = control(axleFile, !!axle);
    return {
      name,
      ...(crankControl ? { crank: crankControl } : {}),
      ...(axleControl ? { axle: axleControl } : {}),
      ...(charges ? { engineChargeW: Math.round(crankPeakW) } : {}),
    };
  });
  const first = Math.round(mod.num('ers.ini', 'KINETIC', 'DEFAULT_CONTROLLER') || 0);
  const defaultMode = Math.max(0, numbers.indexOf(first));
  const drive: ElectricDriveData = {
    modes,
    defaultMode,
    ...(rationed ? { deployPerLapJ: kj * 1000 } : {}),
    ...(rationed && !accounting ? { regenMaxG: 2 } : {}),
    ...(electricOnly ? { electricOnly: true } : {}),
    ...(accounting ? { accounting } : {}),
  };
  const modeWords = modes
    .map((md, i) => `${md.name}${i === defaultMode ? ' (the start)' : ''}${md.engineChargeW ? ', holding its charge from the engine' : ''}`)
    .join('; ');
  const files = numbers.length ? `ctrl_ers_<n>.ini / ctrl_ers_front_<n>.ini ${numbers.join(', ')}` : 'no delivery controllers: each motor on the throttle';
  return { ...empty, batteryJ, battery, drive, modes: `${files}: ${modeWords}` };
}

/**
 * A hybrid's battery as Assetto Corsa keeps it (`ElectricDriveAccounting`) from its ers.ini: each motor's DISCHARGE_TIME,
 * CHARGE_K × 0.001 a joule, the recovery at the game's start (5 of 10), BRAKE_REAR_CORRECTION, [HEAT] CHARGE_K on a
 * turbo engine, HAS_BUTTON_OVERRIDE. Null where the motor at the gearbox has no DISCHARGE_TIME (the battery is then the
 * physical model's)
 */
function acDriveAccounting(mod: ModData, axle: boolean, skips: [string, string][]): ElectricDriveAccounting | null {
  const crankMs = mod.num('ers.ini', 'KINETIC', 'DISCHARGE_TIME');
  const axleMs = mod.num('ers.ini', 'FRONT_MOTORS', 'DISCHARGE_TIME');
  // A front-motor-only car's too: the game reads [KINETIC] whatever its table
  if (!(crankMs > 0)) return null;
  if (axle && !(axleMs > 0)) skips.push(['ers.ini [FRONT_MOTORS] DISCHARGE_TIME', 'missing: the front motors draw nothing on the battery (the game would empty it the moment they drove)']);
  const k = mod.num('ers.ini', 'KINETIC', 'CHARGE_K');
  const brc = mod.num('ers.ini', 'KINETIC', 'BRAKE_REAR_CORRECTION');
  const sections = mod.sections('ers.ini');
  const heatK = sections.includes('HEAT') ? mod.num('ers.ini', 'HEAT', 'CHARGE_K') : 0;
  const turbo = acTurbos(mod).length > 0;
  if (heatK > 0 && !turbo) skips.push(['ers.ini [HEAT] CHARGE_K', 'no turbo to charge from: none, as in the game']);
  if (sections.includes('HEAT') && mod.num('ers.ini', 'HEAT', 'TORQUE_PERC') > 0) {
    skips.push(['ers.ini [HEAT] TORQUE_PERC', "the MGU-H's motor mode: the car runs its battery mode, the game's start, which charges from the boost"]);
  }
  if (sections.includes('COCKPIT_CONTROLS') ? mod.num('ers.ini', 'COCKPIT_CONTROLS', 'RECOVERY') > 0 : true) {
    skips.push(['ers.ini [COCKPIT_CONTROLS] RECOVERY', "the recovery level is fixed here at the game's start, 5 of 10"]);
  }
  return {
    crankDischargeS: crankMs / 1000,
    ...(axle && axleMs > 0 ? { axleDischargeS: axleMs / 1000 } : {}),
    chargePerJ: Math.max(0, Number.isFinite(k) ? k : 0) * 0.001,
    recovery: AC_RECOVERY_START,
    ...(brc > 0 ? { brakeRearCorrectionNm: brc } : {}),
    ...(heatK > 0 && turbo ? { heatChargePerS: heatK } : {}),
    ...(mod.num('ers.ini', 'KINETIC', 'HAS_BUTTON_OVERRIDE') > 0 ? { buttonOverride: true } : {}),
  };
}

/** The game's recovery level at the start (5 of 10) */
const AC_RECOVERY_START = 0.5;

/**
 * A car's own hybrid or electric drive, where it has one: from ers.ini on any base but an F1 car's (which runs its
 * rules' ERS: `mapErs`), from kers.ini on any base (no base runs a KERS of its own)
 */
function carDrive(mod: ModData, base: CarSimProfile): AcElectricDrive | null {
  if (mod.has('ers.ini')) return ownDriveBase(base) ? acElectricDrive(mod) : null;
  return mod.has('kers.ini') ? acKersDrive(mod) : null;
}

/**
 * A KERS (`kers.ini [KERS]`, the game's before its ERS: the 2009–2013 F1 cars', the LaFerrari's) as the car's own drive
 * (`ElectricDriveData`), its battery kept as the game keeps it (`ElectricDriveAccounting`):
 * - its motor at the crank, TORQUE_CURVE (ATTACH=ENGINE; a motor at the wheels, ATTACH=WHEELS, isn't carried);
 * - one mode, KERS: its CONTROLLER's delivery (section 5's controllers) cut on the brake pedal past 0.01, or, with none,
 *   nothing but the push button's (held: all of it; the AI holds it away from the corners, not in the top two gears);
 *   from VERSION 3, HAS_BUTTON_OVERRIDE lets the button override a controller;
 * - DISCHARGE_TIME the time full delivery empties it in; filled only by braking, CHARGE_K a second a radian of the
 *   wheels' turning at BRAKE_LEVEL of the brakes' MAX_TORQUE, in proportion to the brakes' torque: CHARGE_K ÷
 *   (MAX_TORQUE × BRAKE_LEVEL) a joule of half the four brakes' work;
 * - from VERSION 3, MAX_KJ_PER_LAP a lap's ration (0: none)
 */
function acKersDrive(mod: ModData): AcElectricDrive | null {
  const f = 'kers.ini';
  const num = (key: string) => mod.num(f, 'KERS', key);
  const skips: [string, string][] = [];
  const version = mod.num(f, 'HEADER', 'VERSION') || 0;
  const raw = rising(mod.lutOf(f, 'KERS', 'TORQUE_CURVE'));
  const crank = raw.length >= 2 && raw.some(([, nm]) => nm > 0) ? raw.map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]) : null;
  const empty = { crank, crankPeakW: crank ? lutPeakPowerW(crank) : 0, coast: [] as Lut, axle: null, axlePeakW: 0, batteryJ: 0, battery: '', modes: '', skips, kers: true };
  if (!crank) {
    skips.push([`${f} [KERS] TORQUE_CURVE`, 'its torque table is missing or 0 everywhere: no KERS']);
    return { ...empty, drive: null };
  }
  if ((mod.text(f, 'KERS', 'ATTACH') ?? '').trim() === 'WHEELS') {
    skips.push([`${f} [KERS] ATTACH`, 'a KERS at the driven wheels: not carried (only one at the crank is)']);
    return { ...empty, drive: null };
  }
  const dischargeMs = num('DISCHARGE_TIME');
  if (!(dischargeMs > 0)) {
    skips.push([`${f} [KERS] DISCHARGE_TIME`, 'missing or 0: the game would empty the battery at once, so no KERS']);
    return { ...empty, drive: null };
  }
  // The delivery: the controller's, cut on the brakes, or the push button's alone
  const ctrlFile = (mod.text(f, 'KERS', 'CONTROLLER') ?? '').trim();
  let crankControl: DeliveryStage[];
  if (!ctrlFile) crankControl = NO_DELIVERY;
  else if (!mod.has(ctrlFile)) {
    skips.push([`${f} [KERS] CONTROLLER`, `${ctrlFile} is missing: the game's delivery is 0 (the push button aside)`]);
    crankControl = NO_DELIVERY;
  } else {
    const read = acDeliveryControl(mod, ctrlFile);
    if (read.dropped.length) skips.push([ctrlFile, read.dropped.join(', ')]);
    if (read.readsZero.length) skips.push([ctrlFile, `${read.readsZero.join(', ')}: an input the game reads as 0, read as 0 here too`]);
    crankControl = [...(read.control.length ? read.control.slice(0, 15) : NO_DELIVERY), KERS_BRAKE_CUT];
  }
  const override = num('HAS_BUTTON_OVERRIDE');
  const button = !ctrlFile || (version >= 3 && Number.isFinite(override) && override !== 0);
  const maxTorque = mod.num('brakes.ini', 'DATA', 'MAX_TORQUE');
  const level = num('BRAKE_LEVEL');
  const k = num('CHARGE_K');
  const chargePerJ = maxTorque > 0 && level > 0 && k > 0 ? k / (maxTorque * level) : 0;
  if (!(chargePerJ > 0)) skips.push([`${f} [KERS] CHARGE_K`, `no charging (CHARGE_K ${k || 0}, BRAKE_LEVEL ${level || 0}, brakes.ini MAX_TORQUE ${maxTorque || 0})`]);
  const kj = version >= 3 ? num('MAX_KJ_PER_LAP') : 0;
  const accounting: ElectricDriveAccounting = {
    crankDischargeS: dischargeMs / 1000,
    chargePerJ,
    recovery: 1,
    brakeChargeOnly: true,
    ...(button ? { buttonOverride: true, aiButton: true } : {}),
  };
  const drive: ElectricDriveData = { modes: [{ name: 'KERS', crank: crankControl }], defaultMode: 0, ...(kj > 0 ? { deployPerLapJ: kj * 1000 } : {}), accounting };
  const batteryJ = (dischargeMs / 1000) * empty.crankPeakW;
  return {
    ...empty,
    drive,
    batteryJ,
    battery: `${f} [KERS] DISCHARGE_TIME ${dischargeMs} ms × ${Math.round(empty.crankPeakW / 1000)} kW: ${(batteryJ / 1000).toFixed(0)} kJ`,
    modes: ctrlFile
      ? `${ctrlFile}: its delivery, cut on the brake pedal${button ? ', the push button full delivery (HAS_BUTTON_OVERRIDE)' : ''}`
      : 'no CONTROLLER: the push button alone (the AI presses it away from the corners)',
  };
}

/** A KERS controller's cut on the brakes: none of its delivery with the brake pedal past 0.01 (`acKersDrive`) */
const KERS_BRAKE_CUT: DeliveryStage = { input: 'brake', combine: 'mult', lut: [[0, 1], [0.01, 1], [0.0101, 0]], min: -1e6, max: 1e6 };

/** A base whose hybrid the car's own drive runs (`ElectricDriveData`): any but an F1 car's, which runs its rules' ERS */
const ownDriveBase = (base: CarSimProfile): boolean => !base.hasErs || !!base.config.hybridDials;

/** What a motor table with nothing in it is, for a motor the car hasn't got */
const NO_MOTOR: [number, number][] = [
  [0, 0],
  [10000, 0],
];

/**
 * A hybrid's or an electric car's drive on the base (`acElectricDrive`): the motor at the gearbox in the base's ERS
 * (`config.ers`: its torque, its coast drag, the battery's size), the front motors as the electric axle (`config.eAxle`),
 * the modes and the ration in `config.electricDrive`. A prototype base's own motor goes where the car has none
 */
function mapElectricDrive(mod: ModData, m: Mapper, ed: AcElectricDrive): void {
  for (const [what, why] of ed.skips) m.skip(what, why);
  const drive = ed.drive;
  if (!drive) return;
  if (ed.kers && ed.crank) {
    const acct = drive.accounting!;
    m.set('config.ers.torqueLut', ed.crank, 'kers.ini [KERS] TORQUE_CURVE (the KERS at the crank)');
    m.set('config.ers.ERS_MAX_DEPLOY', ed.crankPeakW, 'kers.ini [KERS] TORQUE_CURVE (its peak power)');
    m.set('config.ers.coastLut', NO_MOTOR, 'kers.ini (a KERS has no drag off the throttle)');
    m.set('config.ers.ERS_MAX_CHARGE', ed.batteryJ, `${ed.battery} (its size for the HUD: the game keeps it as a share of full)`);
    const ration = drive.deployPerLapJ ? `, ${Math.round(drive.deployPerLapJ / 1000)} kJ a lap (MAX_KJ_PER_LAP)` : ", no lap's ration";
    m.set(
      'config.electricDrive',
      drive,
      `kers.ini, ${ed.modes} (a KERS at the crank${ration}; emptied in ${acct.crankDischargeS} s by full delivery (DISCHARGE_TIME), filled only by braking at ${acct.chargePerJ.toExponential(3)} of full a joule of half the brakes' work (CHARGE_K ÷ (MAX_TORQUE × BRAKE_LEVEL)))`,
    );
    return;
  }
  if (ed.crank) {
    m.set('config.ers.torqueLut', ed.crank, 'ers.ini [KINETIC] TORQUE_CURVE (the motor at the gearbox)');
    m.set('config.ers.ERS_MAX_DEPLOY', ed.crankPeakW, 'ers.ini [KINETIC] TORQUE_CURVE (its peak power)');
  } else {
    m.set('config.ers.torqueLut', NO_MOTOR, 'ers.ini (no [KINETIC] motor: none at the gearbox)');
    m.set('config.ers.ERS_MAX_DEPLOY', 0, 'ers.ini (no [KINETIC] motor: none at the gearbox)');
  }
  if (ed.crank && ed.coast.length >= 2) {
    m.set('config.ers.coastLut', ed.coast, `ers.ini [KINETIC] COAST_CURVE (its drag off the throttle${drive.accounting ? ', × the recovery, short of a full battery' : ', charging the battery'})`);
    m.set('config.ers.maxHarvestW', lutPeakPowerW(ed.coast), 'ers.ini [KINETIC] COAST_CURVE (its peak power)');
  } else {
    m.set('config.ers.coastLut', NO_MOTOR, 'ers.ini (no [KINETIC] COAST_CURVE: no drag off the throttle)');
  }
  m.set('config.ers.ERS_MAX_CHARGE', ed.batteryJ, `${ed.battery}: the battery every motor draws on${drive.accounting ? " (its size for the HUD: the game keeps it as a share of full)" : ''}`);
  if (ed.axle) {
    // Its torque vectoring: 0 none, 1 all of the axle's torque to the outside wheel at the most
    const bias = mod.num('ers.ini', 'FRONT_MOTORS', 'FRONT_TORQUE_VECTORING_BIAS');
    const vectoring = bias > 0 ? Math.min(1, bias) : 0;
    m.set(
      'config.eAxle',
      { torqueLut: ed.axle, ...(vectoring > 0 ? { vectoring } : {}) },
      `ers.ini [FRONT_MOTORS] TORQUE_CURVE (the front wheels' rpm → the motors' torque on the axle)${vectoring > 0 ? ` and FRONT_TORQUE_VECTORING_BIAS ${vectoring} (its torque vectoring)` : ''}`,
    );
  }
  const acct = drive.accounting;
  const ration = drive.deployPerLapJ
    ? `, ${Math.round(drive.deployPerLapJ / 1000)} kJ a lap from the battery (MAX_KJ_PER_LAP)${acct ? '' : ", the motors taking the brakes' work within their power"}`
    : `, no lap's ration${acct ? '' : ", the motors taking the brakes' work up to 0.5 g"}`;
  const kept = acct
    ? `; the battery kept as the game keeps it: emptied in ${acct.crankDischargeS} s by full delivery at the gearbox (DISCHARGE_TIME)${acct.axleDischargeS ? `, ${acct.axleDischargeS} s on the front axle` : ''}, filled by braking and the engine's overrun at ${acct.chargePerJ.toExponential(3)} of full a joule × recovery ${acct.recovery} (CHARGE_K)${acct.heatChargePerS ? `, ${acct.heatChargePerS} a second at full boost ([HEAT] CHARGE_K)` : ''}${acct.brakeRearCorrectionNm ? `, the rear brakes ${acct.brakeRearCorrectionNm} Nm a unit of gearing lighter × recovery (BRAKE_REAR_CORRECTION)` : ''}${acct.buttonOverride ? ', the push button full delivery (HAS_BUTTON_OVERRIDE)' : ''}`
    : '';
  const kind = drive.electricOnly ? 'an electric car: its motor drives it alone' : ed.crank && ed.axle ? 'a hybrid with motors at the gearbox and on the front axle' : ed.axle ? 'a hybrid with motors on the front axle' : 'a hybrid with a motor at the gearbox';
  m.set('config.electricDrive', drive, `ers.ini, ${ed.modes} (${kind}${ration}${kept})`);
  if (!acct && mod.num('ers.ini', 'KINETIC', 'CHARGE_K') > 0) m.skip('ers.ini [KINETIC] CHARGE_K', "the charge rate: with no DISCHARGE_TIME the motors charge the battery under braking within their power, off the throttle by their coast drag, and from the engine in a mode that holds the charge");
  if (!acct && mod.sections('ers.ini').includes('HEAT')) m.skip('ers.ini [HEAT]', "the MGU-H: with no DISCHARGE_TIME the battery is the physical model's, which has none");
}

export function acCarFacts(mod: ModData, ui: UiCar): AcCarFacts {
  const turbos = acTurbos(mod);
  const torque = acTorqueTable(mod).lut;
  const limiter = acLimiter(mod, torque).rpm || Infinity;
  const motor = acHybridAssist(mod)?.lut;
  let peakKw = 0;
  for (const [rpm, nm] of torque) if (rpm > 0 && rpm <= limiter) peakKw = Math.max(peakKw, ((nm * (1 + acBoost(turbos, rpm)) + (motor ? lutAt(motor, rpm) : 0)) * rpm * Math.PI) / 30 / 1000 / 0.9);
  peakKw += frontMotorPeakW(mod) / 1000;
  const traction = (mod.text('drivetrain.ini', 'TRACTION', 'TYPE') ?? 'RWD').toUpperCase();
  return {
    name: ui.name ?? '',
    className: ui.class ?? '',
    tags: ui.tags.map((t) => t.toLowerCase()),
    year: ui.year,
    traction: (['RWD', 'FWD', 'AWD', 'AWD2'].includes(traction) ? traction : 'RWD') as Traction,
    massKg: mod.num('car.ini', 'BASIC', 'TOTALMASS'),
    peakKw,
    turbo: turbos.length > 0,
    clA: aeroElements(mod).reduce((s, e) => s + e.clA, 0),
  };
}

/** A number in a ui_car.json spec ("1,050 kg", "510bhp", "3.4 s"), or undefined */
function specNumber(s: string | undefined): number | undefined {
  const m = s && /(\d[\d.,]*)/.exec(s.replace(/(\d),(\d{3})\b/g, '$1$2'));
  const v = m ? Number(m[1].replace(',', '.')) : NaN;
  return Number.isFinite(v) && v > 0 ? v : undefined;
}

/**
 * The car in a few numbers from its ui_car.json alone: the facts the base model is chosen by, for a car whose data
 * can't be read (`ModData.locked`). Its power and weight as its specs give them (bhp, PS/CV or kW; kg or lb), its
 * driven wheels and turbo as its tags and description say ("awd", "4wd", "fwd", "turbo"), and no downforce
 */
export function uiCarFacts(ui: UiCar): AcCarFacts {
  const tags = ui.tags.map((t) => t.toLowerCase());
  const said = `${tags.join(' ')} ${ui.name ?? ''} ${ui.description ?? ''}`.toLowerCase();
  const power = ui.specs.bhp ?? '';
  const v = specNumber(power);
  const peakKw = v === undefined ? 0 : /kw/i.test(power) ? v : /ps|cv/i.test(power) ? v * 0.7355 : v * 0.7457;
  const weight = ui.specs.weight ?? '';
  const w = specNumber(weight);
  const traction: Traction = /\b(awd|4wd|4x4|all.?wheel.?drive|quattro|4motion|xdrive)\b/.test(said) ? 'AWD' : /\b(fwd|front.?wheel.?drive)\b/.test(said) ? 'FWD' : 'RWD';
  return {
    name: ui.name ?? '',
    className: ui.class ?? '',
    tags,
    year: ui.year,
    traction,
    massKg: w === undefined ? 1200 : /lb/i.test(weight) ? w * 0.4536 : w,
    peakKw,
    turbo: /\b(turbo|biturbo|twin.?turbo)\b/.test(said),
    clA: 0,
  };
}

// ---------------------------------------------------------------------------------------------------------------------
// The base model
// ---------------------------------------------------------------------------------------------------------------------

/** The vehicle models a car can be based on: every one with a profile the patch can change */
export const BASE_MODELS = (Object.keys(VEHICLE_MODELS) as VehicleModelId[]).filter((id) => VEHICLE_MODELS[id].simProfile);

const OPEN_WHEEL = /\bformula\b|\bf[1-4]\b|open.?wheel|single.?seater|\bindy|monoposto|\bfsae\b|\bf3000\b|\bfa1\b/;
const PROTOTYPE = /\blmp\d?\b|\blmdh\b|\blmh\b|hypercar|prototype|group ?c\b|\bgtp\b|can.?am|\bdpi\b|sports.?racer|\bp[1-4]\b/;
const MODERN_GT = /\bgt3\b|\bgt-3\b|\bgtd\b|\bgte\b|\bgtlm\b|\bgt2\b|\bgt4\b|lmgt3|\bgt300\b|\bgt500\b|super ?gt|\bdtm\b|\bgt1\b|\bjgtc\b/;
const CLASSIC = /vintage|classic|historic|retro|group ?[245b]\b|\bdrm\b|\bimsa\b|touring|\bjtcc\b|\bbtcc\b|\bdtm\b/;
const ROAD = /\bstreet\b|\broad\b|\bstock\b|\bhatch|\bsaloon\b|\bsedan\b|\bcoupe\b|\bdaily\b/;
const RACE = /\brace\b|\bracing\b|\brace ?car\b|\bcup\b|\bmotorsport\b/;
/** A GT in a car's name or tags (GT, GTR, GTS, GT1…): an "F1" beside it is a road car's name (a McLaren F1 GTR), not a formula */
const GT_WORD = /\bgt[a-z0-9]{0,2}\b/;
/** What makes a street car's tags a racer's: a race class (a road "hypercar" is no prototype) */
const RACER_TAG = new RegExp([RACE, OPEN_WHEEL, MODERN_GT, PROTOTYPE].map((r) => r.source.replace('hypercar|', '')).join('|'));

/** Power to weight (W/kg) */
const ptw = (id: VehicleModelId): number => {
  const c = VEHICLE_MODELS[id].simProfile!.config;
  return (Math.max(...c.engine.powerCurve.map(([, kw]) => kw)) * 1000) / c.chassis.totalMassKg;
};

/**
 * The base model for a car, and why. The drivetrain first, as no other base can carry it: a four-wheel-drive car on the
 * R32 (the one base with a centre coupling), a front-driven one on the Liana or the Scirocco, by power (the bases that
 * can drive their front wheels). Then a street car (AC's class "street") whose tags name no race class is a road car,
 * whatever its name says (a McLaren F1, a 911 GT3 RS, a road "hypercar"): on the Liana or the Scirocco, by power. Then
 * open-wheelers on the 2026 F1 car (by class or tags; by name only when they name no GT or prototype: a McLaren F1 GTR
 * is a GT); prototypes on
 * the LMDh or the 496R, whichever's power to weight is nearer; a modern GT (GT3, GTE, GT1…) on the AMG GT3, a 1990s
 * one (JGTC, GT500 before 2000) on the R33 JGTC; classic racers on the 934 (turbo) or the M1 (atmospheric); road cars
 * on the Liana or the Scirocco, by power; any other race car on the GT3, or the 496R when it makes real downforce for
 * its weight
 */
export function chooseBaseModel(f: AcCarFacts): { base: VehicleModelId; why: string } {
  const classTags = [f.className, ...f.tags].join(' ').toLowerCase();
  const words = [f.className, ...f.tags, f.name].join(' ').toLowerCase();
  const nearer = (a: VehicleModelId, b: VehicleModelId) => {
    const own = (f.peakKw * 1000) / f.massKg;
    return Math.abs(ptw(a) - own) <= Math.abs(ptw(b) - own) ? a : b;
  };
  const roadBase = (): VehicleModelId => (f.peakKw < 95 ? 'liana' : 'vw-scirocco-gtx');
  const awd = f.traction === 'AWD' || f.traction === 'AWD2';
  const classic = CLASSIC.test(words) || (f.year !== undefined && f.year < 2000);
  if (awd) return { base: 'nissan-r32-jtcc', why: `four-wheel drive (${f.traction}): the R32 is the one base with a centre coupling` };
  // The front-driven bases are the two with the switch for it: any other drives its rear wheels
  if (f.traction === 'FWD') return { base: roadBase(), why: `front-wheel drive, ${Math.round(f.peakKw)} kW: the front-driven bases are the Liana and the Scirocco` };
  if (f.className === 'street' && !RACER_TAG.test(f.tags.join(' ').toLowerCase())) {
    return { base: roadBase(), why: `a street car of ${Math.round(f.peakKw)} kW (its class), its tags naming no race class` };
  }
  // A car made for a server's AI traffic is a road car whatever its year or name (its engine is often a stand-in)
  if (/\btraffic\b/.test(classTags)) return { base: roadBase(), why: 'a traffic car (its class or tags): a road car' };
  // A prototype's class or tags name it before a "singleseater" tag does: modders tag one-seat prototypes (an LMP2, a
  // Can-Am car, a Radical) as single seaters for their cockpit, not their open wheels
  const prototypeTag = PROTOTYPE.test(classTags);
  if (!prototypeTag && (OPEN_WHEEL.test(classTags) || (OPEN_WHEEL.test(words) && !MODERN_GT.test(classTags) && !GT_WORD.test(words)))) {
    return { base: 'f12026-car', why: 'an open-wheeler (its class, tags or name)' };
  }
  if (PROTOTYPE.test(words)) {
    const base = nearer('lc-lmdh', 'mtr-496r');
    return { base, why: `a prototype (its class, tags or name), nearer the ${base === 'lc-lmdh' ? 'LMDh' : '496R'} in power to weight` };
  }
  if (MODERN_GT.test(words)) {
    if ((f.year !== undefined && f.year < 2000) || /\bjgtc\b|vintage|classic|historic/.test(words)) return { base: 'nissan-r33-jgtc', why: 'a 1990s GT racer (JGTC, GT500, GT1 before 2000)' };
    return { base: 'amg-gt3', why: 'a modern GT racer (GT3, GTE, GT2, GT4, GT500, DTM)' };
  }
  const race = RACE.test(words) || f.clA > 0.4;
  if (classic && (race || !ROAD.test(words))) {
    if (f.turbo) return { base: 'porsche-934-rsr', why: 'a classic racer with a turbo' };
    return { base: 'bmw-m1-procar', why: 'an atmospheric classic racer' };
  }
  if (!race || ROAD.test(words)) return { base: roadBase(), why: `a road car of ${Math.round(f.peakKw)} kW` };
  if (f.clA / Math.max(1, f.massKg) > 0.0015) return { base: 'mtr-496r', why: 'a modern race car with real downforce for its weight' };
  return { base: 'amg-gt3', why: 'a modern race car' };
}

/** A top-class prototype's words: a Le Mans Hypercar, an LMDh, a GTP, or a "hypercar" racing as one */
const HYPERCAR = /hypercar|\blmh\b|\blmdh\b|\bgtp\b/;
/**
 * The Hypercar class's id (vehicle-class.ts); a game without the class puts a hypercar with the prototypes. A string,
 * not a `VehicleClassId`, so this reads the same with or without the class
 */
const HYPERCAR_CLASS: string = 'hypercar';
/** Formula Student / FSAE single-seaters, which the game races as a class of their own */
const FORMULA_STUDENT = /\bfsae\b|formula ?student|\bfs ?(?:car|team)\b/;

/**
 * The class a car joins in the game's menus: its own kind, read from its class, tags and name as `chooseBaseModel`
 * reads them, not its base's. A GT is a GT whichever base its physics drives on (the M1, where a GT's own physics
 * didn't drive on the AMG), a street car is a road car though its four driven wheels put it on the R32, an LMP2 stays a
 * prototype on the LC-LMDH's base, and a Le Mans Hypercar or an LMDh joins the Hypercar class.
 * A car whose kind its words don't say takes its base's class. In an online room a mod car with physics of its own
 * races as its base, so this is the class the menus and the lobby's list show it under
 */
export function chooseCarClass(f: AcCarFacts, base: VehicleModelId): { classId: VehicleClassId; why: string } {
  const classTags = [f.className, ...f.tags].join(' ').toLowerCase();
  const words = [f.className, ...f.tags, f.name].join(' ').toLowerCase();
  const baseClass = VEHICLE_CLASS_OF[base];
  if ((f.className === 'street' && !RACER_TAG.test(f.tags.join(' ').toLowerCase())) || /\btraffic\b/.test(classTags)) {
    return { classId: 'road', why: 'a street car (its class or tags)' };
  }
  const prototypeTag = PROTOTYPE.test(classTags);
  if (!prototypeTag && (OPEN_WHEEL.test(classTags) || (OPEN_WHEEL.test(words) && !MODERN_GT.test(classTags) && !GT_WORD.test(words)))) {
    return FORMULA_STUDENT.test(words) ? { classId: 'fs', why: 'a Formula Student car (its class, tags or name)' } : { classId: 'f1', why: 'an open-wheeler (its class, tags or name)' };
  }
  if (PROTOTYPE.test(words)) {
    if (HYPERCAR.test(words) && isVehicleClassId(HYPERCAR_CLASS)) return { classId: HYPERCAR_CLASS, why: 'a Hypercar, LMDh or GTP (its class, tags or name)' };
    return { classId: 'proto', why: 'a prototype (its class, tags or name)' };
  }
  if (MODERN_GT.test(words)) {
    const classic = (f.year !== undefined && f.year < 2000) || /\bjgtc\b|vintage|classic|historic/.test(words);
    return classic ? { classId: 'classic', why: 'a GT racer from before 2000' } : { classId: 'gt3', why: 'a modern GT racer (GT3, GTE, GT2, GT4, GT500, DTM)' };
  }
  return { classId: baseClass, why: `its base's class (${base})` };
}

// ---------------------------------------------------------------------------------------------------------------------
// The values
// ---------------------------------------------------------------------------------------------------------------------

const HARDPOINT_KEYS = ['WBCAR_TOP_FRONT', 'WBCAR_TOP_REAR', 'WBCAR_BOTTOM_FRONT', 'WBCAR_BOTTOM_REAR', 'WBTYRE_TOP', 'WBTYRE_BOTTOM', 'WBCAR_STEER', 'WBTYRE_STEER'];
const RIGID_STOP_RATE = 500_000;
/** The least a floor clears the road by at static ride (m): pickups under it are raised (`acPhysicsValues`) */
const FLOOR_CLEAR_M = 0.02;
const NO_DAMPER = { slow_bump: 0, fast_bump: 0, slow_rebound: 0, fast_rebound: 0 };
const FLAT: Lut = [
  [0, 1],
  [1, 1],
];

/** AC's YAW_CL_GAIN as the configs' table: CL × (1 + gain · |yaw| in radians) */
const yawTable = (gain: number): Lut => [0, 2, 5, 10, 20, 30].map((deg) => [deg, Math.max(0, 1 + (gain * deg * Math.PI) / 180)]);

/** Maximum bytes read per Lua file when scanning for metadata / declarative constants */
const LUA_SCAN_LIMIT_BYTES = 65_536;

/** Trivial local variable names skipped when extracting declarative constants from Lua scripts */
const LUA_SKIP_NAMES = new Set([
  'i', 'j', 'k', 'n', 'dt', 't', 'x', 'y', 'z', 'v', 'w', 'val', 'res', 'out', 'tmp', 'ret', 'self', 'car', 'sim',
  'state', 'active', 'enabled', 'flag', 'count', 'index', 'timer', 'time', 'dir', 'pos', 'vel', 'acc',
]);

/** Filename or code hints indicating a Lua script interacts with car physics (excluding visual/render/display scripts) */
const LUA_VISUAL_FILENAME =
  /(?:^|\/)(?:script_render|render|display|dash|dashboard|navigator|android_auto|carplay|wiper|wipers|light|lights|camera|mirror|mirrors|audio|sound|rain|paint|interior|cockpit|hud|screen|radio|clock|odometer|livery|skin|driver)[^/]*\.lua$/i;
const LUA_PHYSICS_FILENAME =
  /(?:^|\/)(?:script\.lua$|.*(?:phys|engine|turbo|boost|ers|kers|aero|drs|susp|brake|tyre|tire|diff|awd|gear|clutch|tc|abs|ecu|power|hybrid|anti.?lag).*\.lua$)/i;
const LUA_PHYSICS_API =
  /\b(?:ac\.addForce|ac\.addTorque|ac\.setCar|ac\.overrideCarControls|physics\.|setTurbo|setBoost|setMgu|setErs|setBrake|setAero|setWing|setSuspension|setTyre|ext_physics)\b/i;

const LUA_SUBSYSTEMS: readonly [string, RegExp][] = [
  ['boost / anti-lag', /\b(?:turbo|boost|wastegate|anti.?lag|baseBoost)\b/i],
  ['ERS / hybrid', /\b(?:ers|kers|mgu|battery|hybrid|discharge|regen)\b/i],
  ['active aero / DRS', /\b(?:aero|drs|wing|flap|downforce|drag)\b/i],
  ['brakes', /\b(?:brake|bbw|migration|bias|caliper)\b/i],
  ['suspension', /\b(?:susp|damper|heave|ride.?height|cosmic|arb)\b/i],
  ['drivetrain / diff', /\b(?:diff|clutch|gear|shift|awd|torque.?vector)\b/i],
  ['electronics', /\b(?:traction|tc|abs|esc|launch|pit.?limit)\b/i],
  ['tyres', /\b(?:tyre|tire|compound|tread|wet|rain)\b/i],
];

export interface AcPhysicsScriptInfo {
  /** Relative paths of all detected Lua scripts (e.g. `data/script.lua`, `extension/physics.lua`) */
  files: string[];
  /** Subset that are `data/*.lua` or reference physics APIs/filenames */
  physicsFiles: string[];
  /** Simple top-level declarative constants extracted via static regex scan (never executed) */
  constants: Record<string, number | boolean | string>;
  /** Physics subsystems referenced across detected physics scripts */
  subsystems: string[];
}

/** Extracts simple top-level declarative constants from Lua source text without executing any code */
function scanLuaConstants(text: string, out: Record<string, number | boolean | string>): void {
  // Strip Lua block comments (--[[ ... ]]) and single-line comments (-- ...)
  const cleaned = text.replace(/--\[\[[\s\S]*?\]\]/g, '').replace(/--[^\r\n]*/g, '');
  const re =
    /^[ \t]*(?:local[ \t]+)?([A-Za-z_][A-Za-z0-9_]{1,40})[ \t]*=[ \t]*([+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?(?:\s*\/\s*[+-]?(?:\d+\.?\d*|\.\d+))?|true|false|"[^"\r\n]{0,40}"|'[^'\r\n]{0,40}')[ \t]*;?$/gm;
  let m: RegExpExecArray | null;
  while ((m = re.exec(cleaned)) !== null) {
    if (Object.keys(out).length >= 24) break;
    const name = m[1];
    if (LUA_SKIP_NAMES.has(name.toLowerCase()) || Object.hasOwn(out, name)) continue;
    const raw = m[2].trim();
    if (raw === 'true' || raw === 'false') {
      out[name] = raw === 'true';
    } else if ((raw.startsWith('"') && raw.endsWith('"')) || (raw.startsWith("'") && raw.endsWith("'"))) {
      out[name] = raw.slice(1, -1);
    } else if (raw.includes('/')) {
      const [num, den] = raw.split('/').map((s) => Number(s.trim()));
      if (Number.isFinite(num) && Number.isFinite(den) && den !== 0) out[name] = Number((num / den).toPrecision(6));
    } else {
      const v = Number(raw);
      if (Number.isFinite(v)) out[name] = v;
    }
  }
}

/**
 * Safely detects `data/script.lua` (unpacked or inside `data.acd`) and `extension/*.lua` physics scripts for a car
 * directory, scanning for referenced physics subsystems and simple declarative constants without executing any Lua
 */
export function detectAcPhysicsScripts(dir: string, mod: ModData): AcPhysicsScriptInfo {
  const files: string[] = [];
  const physicsFiles: string[] = [];
  const constants: Record<string, number | boolean | string> = {};
  const subsystems = new Set<string>();
  const seen = new Set<string>();

  const inspect = (relPath: string, text: string, alwaysPhysics: boolean) => {
    const norm = relPath.replace(/\\/g, '/');
    if (seen.has(norm)) return;
    seen.add(norm);
    files.push(norm);
    const hasPhysApi = LUA_PHYSICS_API.test(text);
    const isVisualOnly = !alwaysPhysics && LUA_VISUAL_FILENAME.test(norm) && !hasPhysApi;
    const isPhys = !isVisualOnly && (alwaysPhysics || LUA_PHYSICS_FILENAME.test(norm) || hasPhysApi);
    if (!isPhys) return;
    physicsFiles.push(norm);
    scanLuaConstants(text, constants);
    for (const [label, pat] of LUA_SUBSYSTEMS) if (pat.test(text)) subsystems.add(label);
  };

  const readBounded = (fullPath: string): string | null => {
    try {
      const st = statSync(fullPath);
      if (!st.isFile()) return null;
      return readFileSync(fullPath, 'utf8').slice(0, LUA_SCAN_LIMIT_BYTES);
    } catch {
      return null;
    }
  };

  // 1. Packed script.lua inside data.acd (if present)
  const packedLua = mod.fileText('script.lua');
  if (packedLua !== undefined) inspect('data/script.lua', packedLua.slice(0, LUA_SCAN_LIMIT_BYTES), true);

  // 2. Unpacked data/*.lua on disk
  const absDir = resolve(dir);
  const isDataDir = basename(absDir).toLowerCase() === 'data';
  const carRoot = isDataDir ? dirname(absDir) : absDir;
  const dataDir = isDataDir ? absDir : existsSync(join(absDir, 'data')) ? join(absDir, 'data') : absDir;
  try {
    if (existsSync(dataDir) && statSync(dataDir).isDirectory()) {
      for (const entry of readdirSync(dataDir).sort()) {
        if (!/\.lua$/i.test(entry)) continue;
        const text = readBounded(join(dataDir, entry));
        if (text !== null) inspect(`data/${entry}`, text, true);
      }
    }
  } catch {
    // Directory unreadable: ignore cleanly
  }

  // 3. extension/*.lua (and one level of subdirectories under extension/)
  const extDir = join(carRoot, 'extension');
  try {
    if (existsSync(extDir) && statSync(extDir).isDirectory()) {
      let scanned = 0;
      const scanExtDir = (d: string, prefix: string, depth: number) => {
        for (const entry of readdirSync(d).sort()) {
          if (scanned >= 32 || entry.startsWith('.')) continue;
          const full = join(d, entry);
          let st;
          try {
            st = statSync(full);
          } catch {
            continue;
          }
          if (st.isFile() && /\.lua$/i.test(entry)) {
            scanned++;
            const text = readBounded(full);
            if (text !== null) inspect(`${prefix}/${entry}`, text, false);
          } else if (st.isDirectory() && depth < 1) {
            scanExtDir(full, `${prefix}/${entry}`, depth + 1);
          }
        }
      };
      scanExtDir(extDir, 'extension', 0);
    }
  } catch {
    // Extension folder unreadable: ignore cleanly
  }

  return { files, physicsFiles, constants, subsystems: [...subsystems] };
}

/** Every value of the base's profile the car's data states, converted, against the base (`Mapper`) */
export function acPhysicsValues(mod: ModData, base: CarSimProfile): Mapper {
  const m = new Mapper(base);
  const car = (s: string, k: string) => mod.num('car.ini', s, k);
  const sus = (s: string, k: string) => mod.num('suspensions.ini', s, k);
  const eng = (s: string, k: string) => mod.num('engine.ini', s, k);
  const drv = (s: string, k: string) => mod.num('drivetrain.ini', s, k);
  const brk = (s: string, k: string) => mod.num('brakes.ini', s, k);
  const bc = base.config;
  const ride = staticRide(mod);
  const compound = defaultCompound(mod);
  const cosmicF = ride.front.cosmic;
  const cosmicR = ride.rear.cosmic;
  const anyCosmic = !!(cosmicF || cosmicR);

  // ---- chassis
  const mass = car('BASIC', 'TOTALMASS');
  const [bw, bh, bl] = mod.vec('car.ini', 'BASIC', 'INERTIA');
  const box = (a: number, b: number) => (mass / 12) * (a * a + b * b);
  m.set('config.chassis.totalMassKg', mass, 'car.ini [BASIC] TOTALMASS');
  m.set('config.chassis.inertia.pitch', box(bh, bl), 'car.ini [BASIC] INERTIA (height, length)');
  m.set('config.chassis.inertia.roll', box(bw, bh), 'car.ini [BASIC] INERTIA (width, height)');
  m.set('config.chassis.inertia.yaw', box(bw, bl), 'car.ini [BASIC] INERTIA (width, length)');
  m.set('config.chassis.wheelbase', sus('BASIC', 'WHEELBASE'), 'suspensions.ini [BASIC] WHEELBASE');
  m.set('config.chassis.frontWeightFraction', sus('BASIC', 'CG_LOCATION'), 'suspensions.ini [BASIC] CG_LOCATION');
  m.set('config.chassis.trackWidthFront', cosmicF?.track ?? sus('FRONT', 'TRACK'), cosmicF?.trackFrom ?? 'suspensions.ini [FRONT] TRACK');
  m.set('config.chassis.trackWidthRear', cosmicR?.track ?? sus('REAR', 'TRACK'), cosmicR?.trackFrom ?? 'suspensions.ini [REAR] TRACK');
  m.set('config.chassis.unsprungMassFront', cosmicF?.hubMass ?? sus('FRONT', 'HUB_MASS'), cosmicF?.hubMassFrom ?? 'suspensions.ini [FRONT] HUB_MASS');
  m.set('config.chassis.unsprungMassRear', cosmicR?.hubMass ?? sus('REAR', 'HUB_MASS'), cosmicR?.hubMassFrom ?? 'suspensions.ini [REAR] HUB_MASS');
  m.set(
    'config.chassis.cgHeight',
    ride.cgHeight,
    anyCosmic
      ? `${cosmicF?.baseYFrom ?? 'suspensions.ini [FRONT] BASEY'} / ${cosmicR?.baseYFrom ?? 'suspensions.ini [REAR] BASEY'} (COSMIC static ride)`
      : 'suspensions.ini BASEY, ROD_LENGTH, SPRING_RATE + tyres.ini RADIUS, RATE (static ride)',
  );
  const tank = mod.vec('car.ini', 'FUELTANK', 'POSITION');
  if (tank.length === 3 && tank.every(Number.isFinite)) {
    m.set('config.chassis.fuelTank.y', tank[1], 'car.ini [FUELTANK] POSITION y');
    m.set('config.chassis.fuelTank.z', tank[2], 'car.ini [FUELTANK] POSITION z');
  }
  m.set('config.chassis.wheelInertiaFront', mod.num('tyres.ini', `FRONT${compound}`, 'ANGULAR_INERTIA'), 'tyres.ini [FRONT] ANGULAR_INERTIA');
  m.set('config.chassis.wheelInertiaRear', mod.num('tyres.ini', `REAR${compound}`, 'ANGULAR_INERTIA'), 'tyres.ini [REAR] ANGULAR_INERTIA');
  // A negative ratio is AC's way of turning the wheel the other way round for a steering arm behind the axle: this
  // simulation's suspension solver steers each geometry the way the rack asks, so the size alone is the car's
  const rawRatio = car('CONTROLS', 'STEER_RATIO');
  const steerRatio = Math.abs(rawRatio);
  const ratioFrom = `car.ini [CONTROLS] STEER_RATIO${rawRatio < 0 ? ' (its size: AC reads the sign as the steering arm\'s side)' : ''}`;
  m.set('config.chassis.maxRoadWheelDeg', Math.abs(car('CONTROLS', 'STEER_LOCK')) / steerRatio, `car.ini [CONTROLS] STEER_LOCK / ${ratioFrom}`);
  m.set('steerRatio', steerRatio, ratioFrom);
  m.quiet('config.chassis.powerSteering.steeringRatio', steerRatio, ratioFrom);
  m.set('fuelLPerS1000Rpm', car('FUEL', 'CONSUMPTION'), 'car.ini [FUEL] CONSUMPTION');

  // ---- engine: its torque table is torque after the driveline, the turbos' boost on top of it
  const eff = bc.gearbox.efficiency;
  const turbos = acTurbos(mod);
  const table = acTorqueTable(mod);
  let torque = table.lut;
  let lim = acLimiter(mod, torque);
  // The car's own hybrid or electric drive (`acElectricDrive`), on any base but an F1 car's
  const ed = carDrive(mod, base);
  // An electric car made the game's way (a Tesla's): an engine table of 0, its motor `ers.ini [KINETIC]`. The motor drives
  // it from its battery (`config.electricDrive`, no engine running); its torque stands in the engine's table, for the
  // car's rev range and its plan
  let electric: string | null = null;
  if (ed?.drive?.electricOnly && torque.length >= 2) {
    const motor = ed.crank;
    if (motor) {
      const both = [...new Set([...torque.map(([r]) => r), ...motor.map(([r]) => r)])].sort((a, b) => a - b).map((rpm): [number, number] => [rpm, Math.max(0, lutAt(torque, rpm)) + lutAt(motor, rpm)]);
      const bothLim = acLimiter(mod, both);
      if (engineDrives(both, bothLim.rpm)) {
        torque = both;
        lim = bothLim;
        electric = "ers.ini [KINETIC] TORQUE_CURVE (an electric car: its engine table makes no power; its motor drives it, from its battery, and stands in the engine's table for its rev range)";
      }
    }
  }
  const baseTurbo = bc.engine.turbo;
  // An engine whose table dies far short of its limiter can't move the car (a traffic car for a server's AI script):
  // the base's engine stands in, idle to limiter and turbo, and the rest of the car is its own
  const ownEngine = engineDrives(torque, lim.rpm);
  const limiter = ownEngine ? lim.rpm : bc.gearbox.gears.redline_rpm;
  if (torque.length < 2) {
    m.skip(table.name, "missing or empty: the base's engine stands in");
    m.warn("Its data has no engine torque table, so it uses its base model's engine; the rest of its physics is its own.");
  } else if (!ownEngine) {
    const dies = Math.round(pullsToRpm(torque, lim.rpm) / 100) * 100;
    m.skip(`engine.ini, ${table.name}`, `its engine makes no torque past ${dies} rpm of its ${lim.rpm} rpm limiter: the base's engine stands in`);
    m.warn(`Its engine data makes no power above ${dies} rpm though it revs to ${lim.rpm}, so it couldn't drive itself (it is probably a traffic car for a server's AI). It uses its base model's engine instead; the rest of its physics is its own.`);
  } else {
    const curve = torque.map(([rpm]) => [rpm, ((lutAt(torque, rpm) * (1 + (electric ? 0 : acBoost(turbos, rpm)))) / eff) * ((rpm * Math.PI) / 30) / 1000]);
    m.set('config.engine.powerCurve', curve, `${table.name} (torque ÷ the base's driveline efficiency ${eff}${turbos.length ? ', × the full boost' : ''})${electric ? ` + ${electric}` : ''}`);
    // A cap on the power at the driven shafts is the base's class's balance of performance (the GT3's, the LMDh's), not
    // the car's: lifted flat to twice the car's peak, so it never binds, and the same at every road speed
    const cap = bc.engine.outputPowerCap;
    if (cap) {
      // The engine's peak and the motor's at the gearbox, which the cap would hold too
      const over = Math.ceil(2 * (Math.max(...curve.map(([, kw]) => kw)) + (ed?.drive && !electric ? ed.crankPeakW / 1000 : 0)));
      const end = Math.max(torque[torque.length - 1][0], limiter, ...cap.curve.map(([rpm]) => rpm));
      m.set('config.engine.outputPowerCap.curve', [[0, over], [end, over]], `${table.name} (the base's power cap lifted over the car's peak: the base class's, not the car's)`);
      if (cap.vsSpeedKmh) m.set('config.engine.outputPowerCap.vsSpeedKmh', [[0, 1], [400, 1]], `${table.name} (the base's power cap the same at every speed)`);
    }
  }
  // AC idles an engine at MINIMUM; 0 there (some conversions) would leave this simulation's engine stalled, so it idles
  // at a quarter of its limiter, at most 1000 rpm
  const minimum = eng('ENGINE_DATA', 'MINIMUM');
  const idle = ownEngine ? (minimum > 0 ? minimum : Math.min(1000, Math.round(limiter / 4))) : bc.engine.idleRpm;
  const coastRpm = eng('COAST_REF', 'RPM');
  const coastNm = eng('COAST_REF', 'TORQUE');
  if (!ownEngine) m.quiet('config.engine.idleRpm', idle, "the base's engine");
  else {
    if (coastRpm > idle && coastNm >= 0) {
      const end = Math.max(coastRpm, limiter) * 1.05;
      m.set('config.engine.coastCurve', [[0, 0], [idle, 0], [coastRpm, coastNm], ...(end > coastRpm ? [[end, (coastNm * (end - idle)) / (coastRpm - idle)]] : [])], 'engine.ini [COAST_REF] RPM, TORQUE (a line from nothing at idle)');
    } else m.skip('engine.ini [COAST_REF]', 'no overrun torque reference above idle');
    if (minimum > 0) m.set('config.engine.idleRpm', idle, 'engine.ini [ENGINE_DATA] MINIMUM');
    else m.set('config.engine.idleRpm', idle, `engine.ini [ENGINE_DATA] MINIMUM is ${minimum}, a stalled engine: a quarter of its limiter, at most 1000 rpm`);
  }
  const throttleLutName = mod.text('engine.ini', 'THROTTLE_RESPONSE', 'LUT') ?? (mod.has('throttle.lut') ? 'throttle.lut' : undefined);
  const throttle = rising(mod.lut(throttleLutName));
  if (throttle.length >= 2 && throttle[throttle.length - 1][0] >= 99) m.set('config.engine.throttleResponseCurve', throttle.map(([x, y]) => [x / 100, y / 100]), `${throttleLutName} (pedal → throttle, %)`);
  m.set('config.engine.inertia', eng('ENGINE_DATA', 'INERTIA') + (drv('GEARBOX', 'INERTIA') || 0), 'engine.ini [ENGINE_DATA] INERTIA + drivetrain.ini [GEARBOX] INERTIA');
  if (eng('ENGINE_DATA', 'LIMITER_HZ') > 0) m.set('config.engine.limiterCutS', 1 / eng('ENGINE_DATA', 'LIMITER_HZ'), 'engine.ini [ENGINE_DATA] LIMITER_HZ (one cycle)');
  else m.skip('engine.ini [ENGINE_DATA] LIMITER_HZ', 'not above 0: the limiter cuts as the base\'s does');
  if (Number.isFinite(eng('ENGINE_DATA', 'ALTITUDE_SENSITIVITY'))) m.set('config.engine.airDensitySensitivity', eng('ENGINE_DATA', 'ALTITUDE_SENSITIVITY'), 'engine.ini [ENGINE_DATA] ALTITUDE_SENSITIVITY');
  // A base without a turbo of its own takes the car's (the simulation's optional turbo): its lag, on the boosted curve
  if (ownEngine && turbos.length && m.has('config.engine.turbo')) {
    const t = turbos[0].turbo;
    const from = `engine.ini [${turbos[0].section}]`;
    m.set('config.engine.turbo.maxBoost', t.maxBoost, turbos[0].control ? `${from} MAX_BOOST, held under ctrl_turbo${turbos[0].section.slice(6)}.ini's most` : `${from} MAX_BOOST, WASTEGATE`);
    m.set('config.engine.turbo.referenceRpm', t.referenceRpm, `${from} REFERENCE_RPM`);
    m.set('config.engine.turbo.gamma', t.gamma, `${from} GAMMA`);
    m.set('config.engine.turbo.spoolUpS', t.spoolUpS, `${from} LAG_UP (1 / ((1 − lag) · ${AC_PHYSICS_HZ}))`);
    m.set('config.engine.turbo.spoolRefRpm', t.spoolRefRpm, `${from} REFERENCE_RPM`);
    m.set('config.engine.turbo.spoolDownS', t.spoolDownS, `${from} LAG_DN`);
    m.set('config.engine.turbo.displayMaxBoostBar', t.displayMaxBoostBar, `${from} DISPLAY_MAX_BOOST`);
    m.quiet('config.engine.turbo.throttleInBoostLaw', true, `${from} (AC's throttle works inside the boost law)`);
    if (turbos.length > 1) {
      const extras = turbos.slice(1, 9);
      m.set(
        'config.engine.extraTurbos',
        extras.map((x) => ({ ...x.turbo, throttleInBoostLaw: true })),
        `engine.ini ${extras.map((x) => `[${x.section}]`).join(', ')}`,
      );
      for (const overflow of turbos.slice(9)) m.skip(`engine.ini [${overflow.section}]`, 'beyond the 8 extra turbocharger slots');
    }
  } else if (ownEngine && baseTurbo) {
    m.set('config.engine.turbo.maxBoost', 0, 'engine.ini (no [TURBO_n]: no boost)');
  }
  if (ownEngine) m.set('turbo', turbos.length > 0, 'engine.ini [TURBO_n] (the HUD\'s boost gauge)');
  // Boost controllers: in the power curve at full throttle, each rpm as boosted in the gear that boosts most; a gear
  // that boosts less (a launch map, a first gear held back) has its share of the torque (`engine.torqueByGear`). One
  // reading another input (the speed, a button) is left out
  const byGear = ownEngine ? acBoostByGear(turbos, limiter) : undefined;
  if (byGear) m.set('config.engine.torqueByGear', byGear, `engine.ini [TURBO_n] + ctrl_turboN.ini (each gear's boost against the most, ${Math.round(limiter / 2)}–${limiter} rpm)`);
  for (const s of mod.sections('engine.ini').filter((x) => /^TURBO_\d+$/.test(x))) {
    const file = `ctrl_turbo${s.slice(6)}.ini`;
    const control = acBoostControl(mod, Number(s.slice(6)));
    if (control && !byGear) m.skip(file, `the boost controller of [${s}]: read once, at full throttle, each rpm as boosted in the gear that boosts most (the same in every gear)`);
    else if (control === null) m.skip(file, `the boost controller of [${s}] reads an input other than the rpm, the gear and the pedal: not modelled, its WASTEGATE stands`);
  }

  // ---- gearbox and clutch
  const count = drv('GEARS', 'COUNT');
  const ratios = Array.from({ length: Number.isFinite(count) ? count : 0 }, (_, i) => drv('GEARS', `GEAR_${i + 1}`));
  m.set('config.gearbox.ratios', ratios, 'drivetrain.ini [GEARS] GEAR_1…GEAR_n');
  m.set('config.gearbox.reverse', Math.abs(drv('GEARS', 'GEAR_R')), 'drivetrain.ini [GEARS] GEAR_R');
  m.set('config.gearbox.finalDrive', drv('GEARS', 'FINAL'), 'drivetrain.ini [GEARS] FINAL');
  const up = drv('GEARBOX', 'CHANGE_UP_TIME');
  const cut = drv('GEARBOX', 'AUTO_CUTOFF_TIME');
  const dn = drv('GEARBOX', 'CHANGE_DN_TIME');
  m.set('config.gearbox.shiftTimeS', Math.max(up || 0, cut || 0) / 1000, 'drivetrain.ini [GEARBOX] CHANGE_UP_TIME, AUTO_CUTOFF_TIME (the longer)');
  if (m.has('config.gearbox.downshiftTimeS')) m.set('config.gearbox.downshiftTimeS', dn / 1000, 'drivetrain.ini [GEARBOX] CHANGE_DN_TIME');
  if (m.has('config.gearbox.upshiftNeutralS')) m.set('config.gearbox.upshiftNeutralS', up / 1000, 'drivetrain.ini [GEARBOX] CHANGE_UP_TIME');
  if (m.has('config.gearbox.upshiftCutS')) m.set('config.gearbox.upshiftCutS', cut / 1000, 'drivetrain.ini [GEARBOX] AUTO_CUTOFF_TIME');
  if (m.has('config.gearbox.downshift')) {
    m.set('config.gearbox.downshift.neutralS', dn / 1000, 'drivetrain.ini [GEARBOX] CHANGE_DN_TIME');
    m.set('config.gearbox.downshift.clutchReleaseS', drv('DOWNSHIFT_PROFILE', 'POINT_1') / 1000, 'drivetrain.ini [DOWNSHIFT_PROFILE] POINT_1');
    m.set('config.gearbox.downshift.clutchHomeS', drv('DOWNSHIFT_PROFILE', 'POINT_2') / 1000, 'drivetrain.ini [DOWNSHIFT_PROFILE] POINT_2');
    m.set('config.gearbox.downshift.blip.level', drv('AUTOBLIP', 'LEVEL'), 'drivetrain.ini [AUTOBLIP] LEVEL');
    m.set('config.gearbox.downshift.blip.riseS', drv('AUTOBLIP', 'POINT_0') / 1000, 'drivetrain.ini [AUTOBLIP] POINT_0');
    if (m.has('config.gearbox.downshift.overRevRpm')) {
      const overrev = drv('DOWNSHIFT_PROTECTION', 'OVERREV');
      const damage = eng('DAMAGE', 'RPM_THRESHOLD');
      if (Number.isFinite(overrev)) m.set('config.gearbox.downshift.overRevRpm', overrev, 'drivetrain.ini [DOWNSHIFT_PROTECTION] OVERREV');
      else if (ownEngine && damage > limiter) m.set('config.gearbox.downshift.overRevRpm', damage - limiter, 'engine.ini [DAMAGE] RPM_THRESHOLD − LIMITER (no down-shift protection)');
    }
  }
  if (ownEngine) m.set('config.gearbox.gears.redline_rpm', limiter, lim.from);
  const autoUp = drv('AUTO_SHIFTER', 'UP');
  const autoDn = drv('AUTO_SHIFTER', 'DOWN');
  const scale = limiter / bc.gearbox.gears.redline_rpm;
  // An UP under half the limiter, or not over DOWN, is a slip of the data (800 rpm on a GT4 Mustang revving to 8250:
  // it climbs to top gear by 25 km/h and bogs there): the base's on this limiter stands in for it
  const upSane = autoUp >= limiter / 2 && !(autoDn >= autoUp);
  if (autoUp > 0 && upSane) m.set('config.gearbox.gears.upshift_rpm', Math.min(autoUp, limiter - 50), 'drivetrain.ini [AUTO_SHIFTER] UP');
  else {
    if (autoUp > 0) m.skip('drivetrain.ini [AUTO_SHIFTER] UP', `${autoUp} rpm, under half the ${limiter} rpm limiter or not over DOWN (${autoDn}): the base's shift point on this limiter`);
    m.quiet('config.gearbox.gears.upshift_rpm', bc.gearbox.gears.upshift_rpm * scale, "the base's, on this limiter");
  }
  if (autoDn > 0) m.set('config.gearbox.gears.downshift_rpm', autoDn, 'drivetrain.ini [AUTO_SHIFTER] DOWN');
  else m.quiet('config.gearbox.gears.downshift_rpm', bc.gearbox.gears.downshift_rpm * scale, "the base's, on this limiter");
  if (bc.gearbox.gears.brake_downshift_rpm) m.quiet('config.gearbox.gears.brake_downshift_rpm', bc.gearbox.gears.brake_downshift_rpm * scale, "the base's, on this limiter");
  if (bc.gearSets?.length) m.quiet('config.gearSets', [{ ratios, reverse: Math.abs(drv('GEARS', 'GEAR_R')), finalDrive: drv('GEARS', 'FINAL') }], 'drivetrain.ini [GEARS] (the one gear set)');
  // The engine's most torque, full boost on, up to its limiter: what a missing clutch carries
  let peakNm = 0;
  for (const [rpm, nm] of ownEngine ? torque : []) {
    const boosted = nm * (1 + acBoost(turbos, rpm));
    if (rpm <= limiter && boosted > peakNm) peakNm = boosted;
  }
  const clutchNm = drv('CLUTCH', 'MAX_TORQUE');
  // 0 is an electric car's way of saying it has no clutch (direct drive): a clutch that never slips stands in for it
  if (clutchNm === 0 && peakNm > 0) m.set('config.clutch.maxTorqueNm', Math.ceil((2 * peakNm) / eff), "drivetrain.ini [CLUTCH] MAX_TORQUE is 0, no clutch: twice the engine's peak torque, so it never slips");
  else m.set('config.clutch.maxTorqueNm', clutchNm, 'drivetrain.ini [CLUTCH] MAX_TORQUE');
  const bite = drv('AUTOCLUTCH', 'MIN_RPM');
  const lock = drv('AUTOCLUTCH', 'MAX_RPM');
  if (bite > 0 && lock > bite) {
    m.set('config.clutch.biteRpm', bite, 'drivetrain.ini [AUTOCLUTCH] MIN_RPM');
    m.set('config.clutch.lockRpm', lock, 'drivetrain.ini [AUTOCLUTCH] MAX_RPM');
  }
  // The launch: in AC a driver holds the revs with the clutch pedal and lets it out; this simulation's auto-clutch does
  // that in first gear at the car's launch rpm (`clutch.launchRpm`), where without one it closes on an engine near its
  // idle and bogs it (1100–1700 rpm on the Kunos cars, 0–100 km/h a fifth slower). The rpm is the car's own: the
  // lowest from its clutch lock + 500 up to its peak torque where the engine turns the driven wheels as hard as their
  // grip holds (`launchRpmFor`, read from the finished profile), not more, or the wheels only spin
  if (ownEngine) m.launchFrom = 'drivetrain.ini [AUTOCLUTCH] MAX_RPM, [GEARS] GEAR_1, FINAL + the torque curve + tyres.ini DX_REF, LS_EXPX, FZ0 + car.ini TOTALMASS + suspensions.ini CG_LOCATION, WHEELBASE (the lowest rpm from the clutch lock + 500 to the peak torque where first gear turns the driven wheels as hard as they grip)';

  // ---- the driven wheels and the differentials
  const traction = (mod.text('drivetrain.ini', 'TRACTION', 'TYPE') ?? 'RWD').toUpperCase();
  if (traction === 'FWD' || traction === 'RWD') {
    if (m.has('config.drivenAxle')) m.set('config.drivenAxle', traction === 'FWD' ? 'front' : 'rear', 'drivetrain.ini [TRACTION] TYPE');
    else if (traction === 'FWD') m.skip('drivetrain.ini [TRACTION] TYPE=FWD', 'the base model drives its rear wheels and has no switch for it');
    if (bc.awd) {
      m.set('config.awd.centre.maxTorqueNm', 0, 'drivetrain.ini [TRACTION] TYPE (two-wheel drive: the centre coupling idle)');
      m.set('config.awd.centre.rampNmPerRadS', 0, 'drivetrain.ini [TRACTION] TYPE');
    }
    m.set('config.differential.settings.power', drv('DIFFERENTIAL', 'POWER'), 'drivetrain.ini [DIFFERENTIAL] POWER');
    m.set('config.differential.settings.coast', drv('DIFFERENTIAL', 'COAST'), 'drivetrain.ini [DIFFERENTIAL] COAST');
    m.set('config.differential.settings.preload', drv('DIFFERENTIAL', 'PRELOAD'), 'drivetrain.ini [DIFFERENTIAL] PRELOAD');
  } else if (traction === 'AWD2' && bc.awd) {
    const a = (k: string) => drv('AWD2', k);
    m.set('config.differential.settings.power', a('REAR_DIFF_POWER'), 'drivetrain.ini [AWD2] REAR_DIFF_POWER');
    m.set('config.differential.settings.coast', a('REAR_DIFF_COAST'), 'drivetrain.ini [AWD2] REAR_DIFF_COAST');
    m.set('config.differential.settings.preload', a('REAR_DIFF_PRELOAD'), 'drivetrain.ini [AWD2] REAR_DIFF_PRELOAD');
    m.set('config.awd.centre.rampNmPerRadS', a('CENTRE_RAMP_TORQUE'), 'drivetrain.ini [AWD2] CENTRE_RAMP_TORQUE');
    // Controllers set the coupling's torque in AC, CENTRE_MAX_TORQUE then standing for nothing (1 Nm on Kunos's GT-R
    // and Porsches): their value in each gear, first gear's where the gear is none (reverse)
    const control = acAwd2Control(mod, count);
    if (control) {
      m.set('config.awd.centre.maxTorqueNm', control[0][1], 'ctrl_awd2.ini (its controllers in first gear: the axles together, 60 km/h, full throttle)');
      if (control.some(([, nm]) => Math.abs(nm - control[0][1]) > 1e-6 * Math.max(1, control[0][1]))) m.set('config.awd.centre.maxTorqueByGear', control, 'ctrl_awd2.ini (its controllers in each gear: the axles together, 60 km/h, full throttle)');
    } else {
      m.set('config.awd.centre.maxTorqueNm', a('CENTRE_MAX_TORQUE'), 'drivetrain.ini [AWD2] CENTRE_MAX_TORQUE');
      if (control === null) m.skip('ctrl_awd2.ini', 'a controller reads an input other than the gear, the axles\' speeds, the road speed, the pedals and the slip angles: not modelled, CENTRE_MAX_TORQUE stands');
    }
    m.set('config.awd.secondaryDiff.power', a('FRONT_DIFF_POWER'), 'drivetrain.ini [AWD2] FRONT_DIFF_POWER');
    m.set('config.awd.secondaryDiff.coast', a('FRONT_DIFF_COAST'), 'drivetrain.ini [AWD2] FRONT_DIFF_COAST');
    m.set('config.awd.secondaryDiff.preload', a('FRONT_DIFF_PRELOAD'), 'drivetrain.ini [AWD2] FRONT_DIFF_PRELOAD');
  } else if (traction === 'AWD' && bc.awd && Number.isFinite(drv('AWD', 'FRONT_SHARE'))) {
    // AC's AWD: a centre differential handing the front FRONT_SHARE % of the torque, locking by CENTRE_DIFF_POWER × the
    // torque + CENTRE_DIFF_PRELOAD to move more to an axle that grips, its rear and front differentials in [AWD] (its
    // [DIFFERENTIAL] unused). The base's coupling drives the front from the rear, one way: it takes the share and the
    // locking as its most torque in each gear, at the engine's peak, and hands it over stiffly (that first-gear torque
    // at 1 rad/s between the axles), as a differential does, rather than waiting on the rear wheels to spin
    const a = (k: string) => drv('AWD', k);
    m.set('config.differential.settings.power', a('REAR_DIFF_POWER'), 'drivetrain.ini [AWD] REAR_DIFF_POWER');
    m.set('config.differential.settings.coast', a('REAR_DIFF_COAST'), 'drivetrain.ini [AWD] REAR_DIFF_COAST');
    m.set('config.differential.settings.preload', a('REAR_DIFF_PRELOAD'), 'drivetrain.ini [AWD] REAR_DIFF_PRELOAD');
    m.set('config.awd.secondaryDiff.power', a('FRONT_DIFF_POWER'), 'drivetrain.ini [AWD] FRONT_DIFF_POWER');
    m.set('config.awd.secondaryDiff.coast', a('FRONT_DIFF_COAST'), 'drivetrain.ini [AWD] FRONT_DIFF_COAST');
    m.set('config.awd.secondaryDiff.preload', a('FRONT_DIFF_PRELOAD'), 'drivetrain.ini [AWD] FRONT_DIFF_PRELOAD');
    const share = Math.min(1, Math.max(0, a('FRONT_SHARE') / 100 + Math.max(0, a('CENTRE_DIFF_POWER') || 0)));
    const final = drv('GEARS', 'FINAL');
    const axleNm = (ratio: number) => share * peakNm * ratio * final + Math.max(0, a('CENTRE_DIFF_PRELOAD') || 0);
    if (ownEngine && peakNm > 0 && final > 0 && ratios.length && ratios.every((r) => r > 0)) {
      const most = ratios.map((r, i) => [i + 1, Math.round(axleNm(r))] as [number, number]);
      const from = 'drivetrain.ini [AWD] FRONT_SHARE, CENTRE_DIFF_POWER, CENTRE_DIFF_PRELOAD × the peak torque through';
      m.set('config.awd.centre.maxTorqueNm', most[0][1], `${from} first gear`);
      if (most.length > 1) m.set('config.awd.centre.maxTorqueByGear', most, `${from} each gear`);
      m.set('config.awd.centre.rampNmPerRadS', Math.max(bc.awd.centre.rampNmPerRadS, most[0][1]), `${from} first gear, at 1 rad/s between the axles (a differential's split, not a coupling's slip)`);
    } else m.skip('drivetrain.ini [AWD] FRONT_SHARE', "without the car's own engine and gears the centre's torque isn't known: the base's coupling stays as it is");
  } else {
    m.skip(`drivetrain.ini [TRACTION] TYPE=${traction}`, bc.awd ? "AWD (a centre differential) isn't modelled: the R32's centre coupling stays as it is" : 'four-wheel drive needs a base with a centre coupling (nissan-r32-jtcc): it drives as the base does');
    m.set('config.differential.settings.power', drv('DIFFERENTIAL', 'POWER'), 'drivetrain.ini [DIFFERENTIAL] POWER');
    m.set('config.differential.settings.coast', drv('DIFFERENTIAL', 'COAST'), 'drivetrain.ini [DIFFERENTIAL] COAST');
    m.set('config.differential.settings.preload', drv('DIFFERENTIAL', 'PRELOAD'), 'drivetrain.ini [DIFFERENTIAL] PRELOAD');
  }
  // AC's POWER and COAST are the share of the torque a differential locks with: a ramp differential of one friction
  // face and 45° ramps. A base built otherwise (the LMDh's six faces and 56°/33° ramps) would lock 4 to 9 times as hard
  const plainRamps = (path: string, from: string) => {
    const d = valueAt(base, path) as { friction_faces?: number; power_ramp_deg?: number; coast_ramp_deg?: number } | undefined;
    if (d?.friction_faces !== undefined && d.friction_faces !== 1) m.set(`${path}.friction_faces`, 1, from);
    for (const k of ['power_ramp_deg', 'coast_ramp_deg'] as const) if (d?.[k] !== undefined && d[k] !== 45) m.set(`${path}.${k}`, 45, from);
  };
  plainRamps('config.differential.settings', 'drivetrain.ini [DIFFERENTIAL] POWER, COAST (lock ratios: one face, 45° ramps)');

  if (traction === 'AWD2' && bc.awd) plainRamps('config.awd.secondaryDiff', 'drivetrain.ini [AWD2] FRONT_DIFF_POWER, FRONT_DIFF_COAST (lock ratios: one face, 45° ramps)');

  // ---- brakes
  const brakes = acBrakes(mod);
  m.set('config.brakes.maxTorqueNm', brakes.maxTorqueNm, brakes.torqueFrom);
  m.set('config.brakes.front_bias', brakes.frontShare, brakes.shareFrom);
  if (brk('DATA', 'HANDBRAKE_TORQUE') > 0) m.set('config.brakes.handbrakeTorqueNm', brk('DATA', 'HANDBRAKE_TORQUE'), 'brakes.ini [DATA] HANDBRAKE_TORQUE');
  if (brk('DATA', 'ADJUST_STEP') > 0) m.set('config.brakes.ebbStep', brk('DATA', 'ADJUST_STEP') / 100, 'brakes.ini [DATA] ADJUST_STEP');
  if (m.has('config.brakes.padMuCurve')) {
    m.set('config.brakes.padMuCurve', brakes.pads.length >= 2 ? brakes.pads : [[0, 1], [1000, 1]], brakes.pads.length >= 2 ? brakes.padsFrom : 'brakes.ini (no [TEMPS_*]: constant brakes)');
  }
  if (bc.brakes.brakeByWire !== false && !m.has('config.brakes.brakeByWire')) m.skip('brakes.ini (hydraulic brakes)', "the base's rear brakes are by wire, blending with its engine braking");
  else m.quiet('config.brakes.brakeByWire', false, 'brakes.ini (hydraulic brakes)');

  // ---- suspension
  for (const AX of ['FRONT', 'REAR'] as const) {
    const ax = AX === 'FRONT' ? 'front' : 'rear';
    const s = (k: string) => sus(AX, k);
    const p = `config.suspensions.${ax}`;
    const d = `config.suspensions.dampers_controller.${ax}`;
    const st = ride[ax].stops;
    const cosmic = ride[ax].cosmic;
    if (cosmic) {
      if (cosmic.staticCamber !== undefined && cosmic.camberFrom) {
        m.set(`${p}.staticCamber`, cosmic.staticCamber, cosmic.camberFrom);
      }
      const cornerRate = cosmic.springRate;
      const heaveRate = cosmic.heave?.springRate ?? NaN;
      if (cornerRate !== undefined && cosmic.springFrom) {
        if (cornerRate > 0) m.set(`${p}.springs.wheel_rate`, cornerRate, cosmic.springFrom);
        else if (heaveRate > 0) m.set(`${p}.springs.wheel_rate`, heaveRate / 100, `${cosmic.springFrom} is 0, the heave spring carrying the axle: a hundredth of its heave rate`);
        if (valueAt(base, `${p}.springs.helper_rate`)) {
          m.set(`${p}.springs.helper_rate`, 0, `suspensions.ini [${AX}] (COSMIC: no helper spring)`);
          m.set(`${p}.springs.helper_range`, 0, `suspensions.ini [${AX}] (COSMIC: no helper spring)`);
        }
        if (cosmic.progressiveRate > 0 && cornerRate > 0) {
          m.set(`${p}.rockerProgressivityPerM`, Math.min(20, cosmic.progressiveRate / (2 * cornerRate)), `${cosmic.progressiveFrom ?? `suspensions.ini [${AX}]`} / (2 × wheel rate) (COSMIC progressive spring)`);
        } else {
          m.set(`${p}.rockerProgressivityPerM`, 0, `suspensions.ini [${AX}] (COSMIC: linear equivalent wheel rate)`);
        }
      }
      if (cosmic.arb !== undefined && cosmic.arbFrom) {
        m.set(`${p}.arb`, cosmic.arb, cosmic.arbFrom);
      }
      if (cosmic.bumpStopRate !== undefined && cosmic.bumpStopFrom && Number.isFinite(st.packerGapM) && Number.isFinite(st.bumpStopGapM)) {
        const packerRate = cosmic.bumpStopRate;
        const together = Math.abs(st.packerGapM - st.bumpStopGapM) < 1e-4;
        const packerFirst = st.packerGapM <= st.bumpStopGapM;
        m.set(`${p}.bumpStop.range`, Math.max(0, Math.min(st.packerGapM, st.bumpStopGapM)), cosmic.bumpStopFrom);
        m.set(`${p}.bumpStop.rate`, together ? 2 * packerRate : packerRate, cosmic.bumpStopFrom);
        m.quiet(`${p}.bumpStop.progression`, 0, `suspensions.ini [${AX}] (COSMIC linear stops)`);
        m.quiet(`${p}.bumpStop.packerGap`, 0, `suspensions.ini [${AX}] (COSMIC: packers as first stop)`);
        if (!together) {
          if (m.has(`${p}.bumpStop.hardStop`)) {
            m.set(`${p}.bumpStop.hardStop.range`, Math.max(0, st.packerGapM, st.bumpStopGapM), `${cosmic.bumpStopFrom} (the farther stop)`);
            m.set(`${p}.bumpStop.hardStop.rate`, packerFirst ? packerRate : packerRate, `${cosmic.bumpStopFrom} (the farther stop)`);
          } else m.skip(`suspensions.ini [${AX}] BUMPSTOP_UP / PACKER_RANGE (the farther stop)`, 'the base model has one stop: the nearer is used');
        }
        if (Number.isFinite(st.droopM)) m.set(`${p}.droopTravel`, Math.max(0.005, st.droopM), cosmic.bumpStopFrom);
      }
      if (cosmic.heave) {
        const ch = cosmic.heave;
        m.set(`${p}.heave.rate`, ch.springRate, ch.from);
        m.set(`${p}.heave.gap`, 0, `${ch.from} (in contact at static ride)`);
        m.set(`${p}.heave.packerGap`, Math.max(0, Math.min(st.heavePackerGapM, st.heaveBumpStopGapM)), `${ch.from} stops`);
        m.set(`${p}.heave.packerRate`, ch.bumpStopRate, `${ch.from} bump stop rate`);
        if (ch.progressiveRate > 0) m.set(`${p}.heave.progressiveRate`, ch.progressiveRate, `${ch.from} progressive rate`);
        m.set(`${d}.heave`, { slow_bump: ch.dampBump, fast_bump: ch.dampFastBump, slow_rebound: ch.dampRebound, fast_rebound: ch.dampFastRebound }, `${ch.from} dampers`);
        if (m.has(`${d}.heaveFastThresholdMs`)) m.set(`${d}.heaveFastThresholdMs`, ch.dampFastBumpThreshold, `${ch.from} fast bump threshold`);
        if (m.has(`${d}.heaveFastReboundThresholdMs`)) m.set(`${d}.heaveFastReboundThresholdMs`, ch.dampFastReboundThreshold, `${ch.from} fast rebound threshold`);
      } else if (cornerRate !== undefined) {
        if (valueAt(base, `${p}.heave.rate`)) {
          m.set(`${p}.heave.rate`, 0, `suspensions.ini [${AX}] (COSMIC: no third spring)`);
          m.set(`${p}.heave.packerRate`, 0, `suspensions.ini [${AX}] (COSMIC: no third spring)`);
        }
        if (!same(valueAt(base, `${d}.heave`), NO_DAMPER)) m.quiet(`${d}.heave`, NO_DAMPER, `suspensions.ini [${AX}] (COSMIC: no heave damper)`);
      }
      for (const mode of ['roll', 'pitch']) if (!same(valueAt(base, `${d}.${mode}`), NO_DAMPER)) m.quiet(`${d}.${mode}`, NO_DAMPER, `suspensions.ini (no ${mode} damper)`);
      if (
        cosmic.dampFrom &&
        cosmic.dampBump !== undefined &&
        cosmic.dampFastBump !== undefined &&
        cosmic.dampRebound !== undefined &&
        cosmic.dampFastRebound !== undefined
      ) {
        m.set(`${d}.base`, { slow_bump: cosmic.dampBump, fast_bump: cosmic.dampFastBump, slow_rebound: cosmic.dampRebound, fast_rebound: cosmic.dampFastRebound }, cosmic.dampFrom);
        if (cosmic.dampFastBumpThreshold !== undefined) m.set(`${d}.fastThresholdMs`, cosmic.dampFastBumpThreshold, cosmic.dampFrom);
        if (cosmic.dampFastReboundThreshold !== undefined && m.has(`${d}.fastReboundThresholdMs`)) m.set(`${d}.fastReboundThresholdMs`, cosmic.dampFastReboundThreshold, cosmic.dampFrom);
      }
      const baseType = valueAt(base, `${p}.type`);
      const noteText = cosmic.notes.length ? ` (${cosmic.notes.join('; ')})` : '';
      if (cosmic.omitted.length) {
        const omitList = cosmic.omitted.join(', ');
        m.skip(
          `suspensions.ini [${AX}] TYPE=COSMIC (${omitList})`,
          `COSMIC multi-body linkage omits explicit ${omitList}: the base model's values stand in`,
        );
        m.warn(
          `Its suspensions.ini uses a COSMIC multi-body linkage for the ${ax} axle whose ${omitList} could not be read as equivalent wheel rates, so the base model's values stand in for those channels.`,
        );
      }
      m.skip(`suspensions.ini [${AX}] TYPE=COSMIC hardpoints`, `COSMIC multi-link geometry stays the base's ${String(baseType).replace('SuspensionType_', '')}${noteText}`);
      continue;
    }
    m.set(`${p}.staticCamber`, s('STATIC_CAMBER'), `suspensions.ini [${AX}] STATIC_CAMBER`);
    // An axle held up by its heave spring alone (corner springs of 0) is one this model can't settle on a corner spring
    // of nothing: the corners get a hundredth of the heave rate, which carries the axle as before
    const cornerRate = s('SPRING_RATE');
    const heaveRate = sus(`HEAVE_${AX}`, 'SPRING_RATE');
    if (!(cornerRate <= 0)) m.set(`${p}.springs.wheel_rate`, cornerRate, `suspensions.ini [${AX}] SPRING_RATE`);
    else if (heaveRate > 0) m.set(`${p}.springs.wheel_rate`, heaveRate / 100, `suspensions.ini [${AX}] SPRING_RATE is ${cornerRate}, the heave spring carrying the axle: a hundredth of HEAVE_${AX} SPRING_RATE, so the corners settle`);
    else m.skip(`suspensions.ini [${AX}] SPRING_RATE`, `${cornerRate}, and no heave spring carries the axle: the base's corner spring stands in`);
    if (valueAt(base, `${p}.springs.helper_rate`)) {
      m.set(`${p}.springs.helper_rate`, 0, `suspensions.ini [${AX}] (no helper spring)`);
      m.set(`${p}.springs.helper_range`, 0, `suspensions.ini [${AX}] (no helper spring)`);
    }
    // AC's rates are at the wheel, its spring's rising by PROGRESSIVE_SPRING_RATE per m of bump; this simulation's
    // rise with the leverage of a rocker (wheel rate × (1 + p·x)²): p = PROGRESSIVE / (2 × SPRING_RATE) gives AC's rate
    // over the travel, to first order (the damper rises with it, as a rocker's does). None: no rocker
    const progressive = s('PROGRESSIVE_SPRING_RATE');
    const rockerType = (mod.text('suspensions.ini', AX, 'TYPE') ?? 'DWB').toUpperCase();
    if (progressive > 0 && cornerRate > 0) m.set(`${p}.rockerProgressivityPerM`, Math.min(20, progressive / (2 * cornerRate)), `suspensions.ini [${AX}] PROGRESSIVE_SPRING_RATE / (2 × SPRING_RATE) (a rocker's rising leverage)`);
    else if (rockerType === 'STRUT' || rockerType === 'DWB') m.set(`${p}.rockerProgressivityPerM`, 0, `suspensions.ini [${AX}] (rates at the wheel: no rocker)`);
    m.set(`${p}.arb`, sus('ARB', AX), `suspensions.ini [ARB] ${AX}`);
    // The packers and bump stop, from static ride: the nearer is the first stop, the farther the second
    const strut = mod.text('suspensions.ini', AX, 'TYPE') === 'STRUT';
    const packerRate = s('BUMP_STOP_RATE');
    const stopRate = strut ? RIGID_STOP_RATE : packerRate;
    const together = Math.abs(st.packerGapM - st.bumpStopGapM) < 1e-4;
    const packerFirst = st.packerGapM <= st.bumpStopGapM;
    m.set(`${p}.bumpStop.range`, Math.max(0, Math.min(st.packerGapM, st.bumpStopGapM)), `suspensions.ini [${AX}] PACKER_RANGE, BUMPSTOP_UP (from static ride)`);
    m.set(`${p}.bumpStop.rate`, together ? packerRate + stopRate : packerFirst ? packerRate : stopRate, `suspensions.ini [${AX}] BUMP_STOP_RATE`);
    m.quiet(`${p}.bumpStop.progression`, 0, `suspensions.ini [${AX}] (linear stops)`);
    m.quiet(`${p}.bumpStop.packerGap`, 0, `suspensions.ini [${AX}] (the packers are the first stop)`);
    if (!together) {
      if (m.has(`${p}.bumpStop.hardStop`)) {
        m.set(`${p}.bumpStop.hardStop.range`, Math.max(0, st.packerGapM, st.bumpStopGapM), `suspensions.ini [${AX}] PACKER_RANGE, BUMPSTOP_UP (the farther, from static ride)`);
        m.set(`${p}.bumpStop.hardStop.rate`, packerFirst ? stopRate : packerRate, `suspensions.ini [${AX}] BUMP_STOP_RATE (the farther stop)`);
      } else m.skip(`suspensions.ini [${AX}] BUMPSTOP_UP / PACKER_RANGE (the farther stop)`, 'the base model has one stop: the nearer is used');
    }
    m.set(`${p}.droopTravel`, Math.max(0.001, st.droopM), `suspensions.ini [${AX}] BUMPSTOP_DN (from static ride)`);
    const heave = `HEAVE_${AX}`;
    const h = (k: string) => sus(heave, k);
    if (Number.isFinite(h('SPRING_RATE'))) {
      m.set(`${p}.heave.rate`, h('SPRING_RATE'), `suspensions.ini [${heave}] SPRING_RATE`);
      m.set(`${p}.heave.gap`, 0, `suspensions.ini [${heave}] (in contact at static ride)`);
      m.set(`${p}.heave.packerGap`, Math.max(0, Math.min(st.heavePackerGapM, st.heaveBumpStopGapM)), `suspensions.ini [${heave}] PACKER_RANGE, BUMPSTOP_UP`);
      m.set(`${p}.heave.packerRate`, st.heavePackerGapM <= st.heaveBumpStopGapM ? h('BUMP_STOP_RATE') : RIGID_STOP_RATE, `suspensions.ini [${heave}] BUMP_STOP_RATE`);
      if (h('PROGRESSIVE_SPRING_RATE')) m.set(`${p}.heave.progressiveRate`, h('PROGRESSIVE_SPRING_RATE'), `suspensions.ini [${heave}] PROGRESSIVE_SPRING_RATE`);
      m.set(`${d}.heave`, { slow_bump: h('DAMP_BUMP'), fast_bump: h('DAMP_FAST_BUMP'), slow_rebound: h('DAMP_REBOUND'), fast_rebound: h('DAMP_FAST_REBOUND') }, `suspensions.ini [${heave}] DAMP_*`);
      if (m.has(`${d}.heaveFastThresholdMs`)) m.set(`${d}.heaveFastThresholdMs`, h('DAMP_FAST_BUMPTHRESHOLD'), `suspensions.ini [${heave}] DAMP_FAST_BUMPTHRESHOLD`);
      if (m.has(`${d}.heaveFastReboundThresholdMs`)) m.set(`${d}.heaveFastReboundThresholdMs`, h('DAMP_FAST_REBOUNDTHRESHOLD'), `suspensions.ini [${heave}] DAMP_FAST_REBOUNDTHRESHOLD`);
    } else {
      if (valueAt(base, `${p}.heave.rate`)) {
        m.set(`${p}.heave.rate`, 0, `suspensions.ini (no [${heave}]: no third spring)`);
        m.set(`${p}.heave.packerRate`, 0, `suspensions.ini (no [${heave}])`);
      }
      if (!same(valueAt(base, `${d}.heave`), NO_DAMPER)) m.quiet(`${d}.heave`, NO_DAMPER, `suspensions.ini (no [${heave}]: no heave damper)`);
    }
    for (const mode of ['roll', 'pitch']) if (!same(valueAt(base, `${d}.${mode}`), NO_DAMPER)) m.quiet(`${d}.${mode}`, NO_DAMPER, `suspensions.ini (no ${mode} damper)`);
    m.set(`${d}.base`, { slow_bump: s('DAMP_BUMP'), fast_bump: s('DAMP_FAST_BUMP'), slow_rebound: s('DAMP_REBOUND'), fast_rebound: s('DAMP_FAST_REBOUND') }, `suspensions.ini [${AX}] DAMP_BUMP, DAMP_FAST_BUMP, DAMP_REBOUND, DAMP_FAST_REBOUND`);
    m.set(`${d}.fastThresholdMs`, s('DAMP_FAST_BUMPTHRESHOLD'), `suspensions.ini [${AX}] DAMP_FAST_BUMPTHRESHOLD`);
    if (m.has(`${d}.fastReboundThresholdMs`)) m.set(`${d}.fastReboundThresholdMs`, s('DAMP_FAST_REBOUNDTHRESHOLD'), `suspensions.ini [${AX}] DAMP_FAST_REBOUNDTHRESHOLD`);
    // The geometry, where the base is the same kind of suspension: a strut's top mount stands in for the upper ball
    // joint, with a 1 m virtual upper arm square to the strut (as the Liana's, Scirocco's and 934's configs build it)
    const type = (mod.text('suspensions.ini', AX, 'TYPE') ?? 'DWB').toUpperCase();
    const baseType = valueAt(base, `${p}.type`);
    const vec = (k: string) => mod.vec('suspensions.ini', AX, k);
    // The game builds every axle's linkage from the same eight points, whatever its kind: a double wishbone on a strut
    // base (a supercar on a road car's) or a strut on a wishbone base takes its own geometry, and its kind with it (the
    // kind alone decides whether a third spring may act)
    const linkage = baseType === 'SuspensionType_DoubleWishbone' || baseType === 'SuspensionType_DoubleWishboneCoilover' || baseType === 'SuspensionType_Strut';
    const kind = type === 'DWB' ? 'SuspensionType_DoubleWishbone' : 'SuspensionType_Strut';
    if (linkage && (type === 'DWB' || type === 'STRUT') && baseType !== kind && !(type === 'DWB' && baseType === 'SuspensionType_DoubleWishboneCoilover')) {
      m.set(`${p}.type`, kind, `suspensions.ini [${AX}] TYPE=${type}`);
    }
    if (type === 'DWB' && linkage) {
      m.set(`${p}.hardpoints`, HARDPOINT_KEYS.map(vec), `suspensions.ini [${AX}] ${HARDPOINT_KEYS.join(', ')}`);
    } else if (type === 'STRUT' && linkage) {
      const top = vec('STRUT_CAR');
      const foot = Number.isFinite(vec('WBTYRE_BOTTOM')[0]) ? vec('WBTYRE_BOTTOM') : vec('STRUT_TYRE');
      const axis = [top[0] - vec('STRUT_TYRE')[0], top[1] - vec('STRUT_TYRE')[1]];
      const len = Math.hypot(axis[0], axis[1]);
      const arm = [axis[1] / len, -axis[0] / len];
      const inboard = (dz: number) => [top[0] + arm[0], top[1] + arm[1], top[2] + dz];
      m.set(`${p}.hardpoints`, [inboard(0.15), inboard(-0.15), vec('WBCAR_BOTTOM_FRONT'), vec('WBCAR_BOTTOM_REAR'), top, foot, vec('WBCAR_STEER'), vec('WBTYRE_STEER')], `suspensions.ini [${AX}] STRUT_CAR, STRUT_TYRE, WBCAR_BOTTOM_*, WBTYRE_BOTTOM, WBCAR_STEER, WBTYRE_STEER (a 1 m virtual upper arm)`);
    } else {
      m.skip(`suspensions.ini [${AX}] TYPE=${type} hardpoints`, `the base's ${ax} suspension is a ${String(baseType).replace('SuspensionType_', '')}: its geometry stays the base's`);
    }
  }
  // Ride-height pickups: the floor's height at each axle, the plank under the body's colliders
  const colliders = mod.sections('colliders.ini').filter((c) => /^COLLIDER_\d+$/.test(c));
  const boxes = colliders.map((c) => ({ c: mod.vec('colliders.ini', c, 'CENTRE'), s: mod.vec('colliders.ini', c, 'SIZE') }));
  // AC reads the pickups for its aero alone, and its body meets the road at its colliders. A base with a plank meets it
  // there too (the colliders' underside, below); one without meets it with its floor at the pickups, so pickups under
  // the road at static ride (a few conversions') would carry the car on its floor: they rise together, by the least
  // that puts the lower FLOOR_CLEAR_M clear of it
  let pickupF = car('RIDE', 'PICKUP_FRONT_HEIGHT');
  let pickupR = car('RIDE', 'PICKUP_REAR_HEIGHT');
  const lowest = Math.min(ride.front.bodyHeight + pickupF, ride.rear.bodyHeight + pickupR);
  if (lowest < 0 && !(colliders.length && m.has('config.aero.plank'))) {
    const lift = FLOOR_CLEAR_M - lowest;
    pickupF += lift;
    pickupR += lift;
    m.skip('car.ini [RIDE] PICKUP_FRONT_HEIGHT, PICKUP_REAR_HEIGHT', `under the road at static ride (AC reads them for its aero alone, the base model for its floor): raised ${(lift * 100).toFixed(1)} cm, to ${FLOOR_CLEAR_M * 100} cm clear of it`);
  }
  if (Number.isFinite(pickupF) && Number.isFinite(pickupR)) {
    m.set('config.aero.front_target_height', ride.front.bodyHeight + pickupF, 'car.ini [RIDE] PICKUP_FRONT_HEIGHT (+ the static ride)');
    m.set('config.aero.rear_target_height', ride.rear.bodyHeight + pickupR, 'car.ini [RIDE] PICKUP_REAR_HEIGHT (+ the static ride)');
    m.set('config.aero.floorOffsetY', 0.5 * (pickupF + pickupR), 'car.ini [RIDE] PICKUP_FRONT_HEIGHT, PICKUP_REAR_HEIGHT');
    if (bc.aero.rhMap) {
      m.set('config.aero.rhMap.frontPickupY', pickupF, 'car.ini [RIDE] PICKUP_FRONT_HEIGHT');
      m.set('config.aero.rhMap.rearPickupY', pickupR, 'car.ini [RIDE] PICKUP_REAR_HEIGHT');
    }
  }
  if (colliders.length && m.has('config.aero.plank')) {
    m.set('config.aero.plank', {
      y: Math.min(...boxes.map((b) => b.c[1] - b.s[1] / 2)),
      frontZ: Math.max(...boxes.map((b) => b.c[2] + b.s[2] / 2)),
      rearZ: Math.min(...boxes.map((b) => b.c[2] - b.s[2] / 2)),
    }, 'colliders.ini [COLLIDER_n] CENTRE, SIZE (the undersides)');
  }

  // ---- tyres
  mapTyres(mod, m, base, compound);

  // ---- aero
  mapAero(mod, m, base, ride);

  // ---- electronics and the garage's ranges
  const el = (s: string, k: string) => mod.num('electronics.ini', s, k);
  const abs = mod.sections('electronics.ini').includes('ABS_V2') ? 'ABS_V2' : 'ABS';
  if (base.electronics) {
    if (el(abs, 'SLIP_RATIO_LIMIT') > 0) m.set('electronics.absDefault', el(abs, 'SLIP_RATIO_LIMIT'), `electronics.ini [${abs}] SLIP_RATIO_LIMIT`);
    if (el(abs, 'RATE_HZ') > 0) m.set('electronics.absRateHz', el(abs, 'RATE_HZ'), `electronics.ini [${abs}] RATE_HZ`);
    if (el('TRACTION_CONTROL', 'SLIP_RATIO_LIMIT') > 0) m.set('electronics.tcDefault', el('TRACTION_CONTROL', 'SLIP_RATIO_LIMIT'), 'electronics.ini [TRACTION_CONTROL] SLIP_RATIO_LIMIT');
    if (el('TRACTION_CONTROL', 'RATE_HZ') > 0) m.set('electronics.tcRateHz', el('TRACTION_CONTROL', 'RATE_HZ'), 'electronics.ini [TRACTION_CONTROL] RATE_HZ');
    if (Number.isFinite(el('TRACTION_CONTROL', 'MIN_SPEED_KMH'))) {
      m.set('electronics.tcMinSpeedKmh', el('TRACTION_CONTROL', 'MIN_SPEED_KMH'), 'electronics.ini [TRACTION_CONTROL] MIN_SPEED_KMH');
      m.set('tcMinSpeedMs', el('TRACTION_CONTROL', 'MIN_SPEED_KMH') / 3.6, 'electronics.ini [TRACTION_CONTROL] MIN_SPEED_KMH');
    }
  }
  // The aids the real car races with, at Pro (the preset that keeps a car's own), as the game's own ports have theirs:
  // - a car whose data has no ABS or no traction control (electronics.ini PRESENT=0, or no section) races without it
  //   there (the 488 GTE's, the 911 RSR's ABS); a player who turns it on in the TC + ABS or Full preset gets the game's
  //   driver-aid calibration for a car without it (F12026CarSim NON_FACTORY_TC / NON_FACTORY_ABS), not the base's
  // - a car that has one gets the level its own tyre's peak slip makes nearest its data's SLIP_RATIO_LIMIT, read once
  //   the tyres are built (`aidValuesFor`), whatever level its base has: the R8 Hypercar's data gives its port's TC 2
  //   and ABS 1. ABS stays off at Pro in a class the game races without it (the open-wheelers)
  const pro = base.assistDials.pro;
  const aidPresent = (sec: string) => el(sec, 'PRESENT') > 0;
  if (!aidPresent(abs)) {
    if (pro.absLevel > 0) m.quiet('assistDials.pro.absLevel', 0, `electronics.ini [${abs}] PRESENT: the real car has no ABS, so it races at Pro without the base's`);
  } else if (base.absAllowed === false) {
    m.skip(`electronics.ini [${abs}] PRESENT`, "the car has ABS, and its base's class races without it: none at Pro");
  } else if (el(abs, 'SLIP_RATIO_LIMIT') > 0) {
    const aids = (m.aids ??= { from: {} });
    aids.absTarget = el(abs, 'SLIP_RATIO_LIMIT');
    aids.from.abs = `electronics.ini [${abs}] PRESENT, SLIP_RATIO_LIMIT ${aids.absTarget}`;
  } else if (pro.absLevel === 0) {
    m.skip(`electronics.ini [${abs}] PRESENT`, 'the car has ABS with no SLIP_RATIO_LIMIT to set its level by: none at Pro');
  }
  if (!aidPresent('TRACTION_CONTROL')) {
    if (pro.tcLevel > 0) m.quiet('assistDials.pro.tcLevel', 0, "electronics.ini [TRACTION_CONTROL] PRESENT: the real car has no traction control, so it races at Pro without the base's");
  } else if (!base.electronics?.tcLevels) {
    if (pro.tcLevel === 0) m.skip('electronics.ini [TRACTION_CONTROL] PRESENT', 'the car has traction control, and its base has no TC levels to give it: none at Pro');
  } else if (el('TRACTION_CONTROL', 'SLIP_RATIO_LIMIT') > 0) {
    const aids = (m.aids ??= { from: {} });
    aids.tcTarget = el('TRACTION_CONTROL', 'SLIP_RATIO_LIMIT');
    aids.from.tc = `electronics.ini [TRACTION_CONTROL] PRESENT, SLIP_RATIO_LIMIT ${aids.tcTarget}`;
  } else if (pro.tcLevel === 0) {
    m.skip('electronics.ini [TRACTION_CONTROL] PRESENT', 'the car has traction control with no SLIP_RATIO_LIMIT to set its level by: none at Pro');
  }
  // The TC switch's loosest position, TC 1 on the game's scale (tcOneShare): the largest slip its curve gives
  const tcCurve = mod.text('electronics.ini', 'TRACTION_CONTROL', 'CURVE');
  if (aidPresent('TRACTION_CONTROL') && tcCurve) {
    const loosest = Math.max(...mod.lut(tcCurve).map(([, slip]) => slip).filter((x) => Number.isFinite(x) && x > 0 && x < 1));
    if (Number.isFinite(loosest)) (m.aids ??= { from: {} }).tcLoosest = loosest;
  }
  const setupRange = (sec: string): [number, number] | null => {
    const lo = mod.num('setup.ini', sec, 'MIN');
    const hi = mod.num('setup.ini', sec, 'MAX');
    return Number.isFinite(lo) && Number.isFinite(hi) && hi > lo ? [lo, hi] : null;
  };
  const psi = setupRange('PRESSURE_LF');
  if (psi) m.set('coldPsiRange', psi, 'setup.ini [PRESSURE_LF] MIN, MAX');
  else {
    const set = mod.num('tyres.ini', `FRONT${compound}`, 'PRESSURE_STATIC');
    if (set > 0) m.set('coldPsiRange', [Math.min(base.coldPsiRange[0], set - 4), Math.max(base.coldPsiRange[1], set + 4)], "tyres.ini PRESSURE_STATIC (the base's range, widened to it)");
  }
  for (const [sec, key, ax] of [['CAMBER_LF', 'frontCamberRange', 'FRONT'], ['CAMBER_LR', 'rearCamberRange', 'REAR']] as const) {
    const r = setupRange(sec);
    const cosmicAx = ax === 'FRONT' ? cosmicF : cosmicR;
    const own = cosmicAx?.staticCamber ?? sus(ax, 'STATIC_CAMBER');
    if (r && own >= r[0] - 1e-9 && own <= r[1] + 1e-9) m.set(key, r, `setup.ini [${sec}] MIN, MAX`);
    else if (Number.isFinite(own)) {
      const [lo, hi] = base[key];
      if (own < lo || own > hi) m.set(key, [Math.min(lo, own), Math.max(hi, own)], `suspensions.ini [${ax}] STATIC_CAMBER (the base's range, widened to it)`);
    }
  }
  if (base.hasErs && !mod.has('ers.ini')) {
    // `hasErs` only hides the HUD's energy: the motor's deploy, its harvests and the modes' own harvests go too, or a
    // car with no hybrid would drive with the base's
    const from = 'no ers.ini: no hybrid';
    m.set('hasErs', false, from);
    for (const k of ['ERS_MAX_DEPLOY', 'maxHarvestW', 'topGearLiftHarvestW'] as const) if (bc.ers[k] > 0) m.set(`config.ers.${k}`, 0, from);
    if (bc.ers.liftHarvestEveryGear) m.set('config.ers.liftHarvestEveryGear.maxAxleTorqueNm', 0, from);
    for (const [name, mode] of Object.entries(bc.performanceModes)) {
      if (mode.topGearClipHarvestW > 0) m.set(`config.performanceModes.${name}.topGearClipHarvestW`, 0, from);
      if (mode.partThrottleHarvestW > 0) m.set(`config.performanceModes.${name}.partThrottleHarvestW`, 0, from);
    }
  }
  if (ed) mapElectricDrive(mod, m, ed);
  else if (base.hasErs && mod.has('ers.ini')) mapErs(mod, m, base);
  // The base's DRS opens its own flaps, not the car's wings: off. A car's own (drs.ini names its wing) isn't carried
  if (base.hasDrs) {
    const drsWings = mod.sections('drs.ini').filter((sec) => /^WING_\d+$/.test(sec) && mod.sections('aero.ini').includes(sec));
    m.set('hasDrs', false, drsWings.length ? 'drs.ini (its DRS isn\'t carried)' : 'drs.ini (no DRS)');
    if (drsWings.length) m.skip(`drs.ini [${drsWings.join(', ')}]`, 'its DRS: not modelled, the flap stays shut (the base\'s DRS would open its own flaps)');
  }
  // Extended Lua physics scripts (`data/script.lua`, `extension/*.lua`): detected statically without executing Lua
  const scripts = detectAcPhysicsScripts(mod.dir, mod);
  if (scripts.physicsFiles.length) {
    const subText = scripts.subsystems.length ? ` (${scripts.subsystems.join(', ')})` : '';
    for (const f of scripts.physicsFiles) {
      m.skip(f, `a custom physics Lua script${subText}: not executed`);
    }
    m.warn(
      `Its data includes physics Lua script${scripts.physicsFiles.length > 1 ? 's' : ''} (${scripts.physicsFiles.join(', ')})${subText}. Custom Lua scripts are not executed, so its INI physics values are used instead.`,
    );
  }
  mapPlanning(mod, m, base, ride);
  return m;
}

/**
 * A hybrid's motor (`ers.ini [KINETIC]`: AC's KERS / MGU-K) on a base that has one: its crank torque and harvest tables,
 * their peak powers, and its energy a lap (MAX_KJ_PER_LAP). A motor of the 2014–2025 Formula 1 kind (120 kW, under
 * 200 kW) runs under the base's 2025 rules, not its 2026 ones (350 kW, Overtake, deploy against road speed), which would
 * give a 2025 car the 2026 car's motor on top of its own engine. The MGU-H ([HEAT]) is not modelled
 */
function mapErs(mod: ModData, m: Mapper, base: CarSimProfile): void {
  const bc = base.config;
  const motor = acMotorTorque(mod);
  const coast = rising(mod.lutOf('ers.ini', 'KINETIC', 'COAST_CURVE')).map(([rpm, nm]): [number, number] => [rpm, Math.max(0, nm)]);
  if (!motor?.lut) {
    m.skip('ers.ini [KINETIC]', `${motor ? motor.why : 'no torque table'}: the base's motor stays as it is`);
    return;
  }
  const torque = motor.lut;
  const power = (lut: Lut) => Math.max(0, ...lut.map(([rpm, nm]) => (nm * rpm * Math.PI) / 30));
  const deployW = power(torque);
  m.set('config.ers.torqueLut', torque, 'ers.ini [KINETIC] TORQUE_CURVE');
  m.set('config.ers.ERS_MAX_DEPLOY', deployW, 'ers.ini [KINETIC] TORQUE_CURVE (its peak power)');
  if (coast.length >= 2) {
    m.set('config.ers.coastLut', coast, 'ers.ini [KINETIC] COAST_CURVE');
    m.set('config.ers.maxHarvestW', power(coast), 'ers.ini [KINETIC] COAST_CURVE (its peak power)');
  }
  const kj = mod.num('ers.ini', 'KINETIC', 'MAX_KJ_PER_LAP');
  if (kj > 0) {
    m.set('config.ers.deployPerLapJ', kj * 1000, 'ers.ini [KINETIC] MAX_KJ_PER_LAP');
    if (bc.ers.harvestPerLapJ > 0) m.set('config.ers.harvestPerLapJ', kj * 1000, 'ers.ini [KINETIC] MAX_KJ_PER_LAP (AC holds the harvest to no other limit)');
  }
  if (bc.ers.deployVsGear) m.set('config.ers.deployVsGear', [[0, 1], [12, 1]], 'ers.ini (the deploy in every gear)');
  if (deployW < 200_000 && bc.ers.regulations === 'f1-2026') {
    m.set('config.ers.regulations', 'f1-2025', `ers.ini [KINETIC] TORQUE_CURVE: a ${Math.round(deployW / 1000)} kW motor, the 2014–2025 kind, under the base's 2025 rules`);
    if (bc.ers.standingStartLockoutKmh) m.set('config.ers.standingStartLockoutKmh', 0, 'ers.ini (no standing-start lockout)');
  }
  if (mod.sections('ers.ini').includes('HEAT')) m.skip('ers.ini [HEAT]', 'the MGU-H (exhaust harvest) is not modelled: the motor runs on what it recovers under braking');
  if (mod.sections('ers.ini').includes('FRONT_MOTORS')) m.skip('ers.ini [FRONT_MOTORS]', "the base's rules have no motor on the front axle");
}

/** The base's dry compounds (by slot, each once) and its wet ones (intermediate / wet) */
function baseCompounds(base: CarSimProfile): { dry: { slot: string; key: string }[]; wet: { slot: 'intermediate' | 'wet'; key: string }[] } {
  const slots = base.config.compoundSlots;
  const dry: { slot: string; key: string }[] = [];
  for (const slot of ['soft', 'medium', 'hard'] as const) if (!dry.some((d) => d.key === slots[slot])) dry.push({ slot, key: slots[slot] });
  const wet: { slot: 'intermediate' | 'wet'; key: string }[] = [];
  for (const slot of ['intermediate', 'wet'] as const) {
    if (!dry.some((d) => d.key === slots[slot]) && !wet.some((w) => w.key === slots[slot])) wet.push({ slot, key: slots[slot] });
  }
  return { dry, wet };
}

interface AcCompound {
  suffix: string;
  name: string;
  rainKind: 'intermediate' | 'wet' | 'rain' | null;
  wetGrip: number;
  treadDepthMm: number;
  treadCover: number;
  waterClearanceMm: number;
  dryMuHint: number;
}

const INTER_COMPOUND_WORD = /\binter(mediate)?s?\b|\bint\b|\(i\)|^i\b|\bi$|\bdamp\b/;
const WET_COMPOUND_WORD = /\b(full\s*)?wet(s)?\b|\brain\b|\bmonsoon\b|\bheavy\s*wet\b|\(w\)|^w\b|\bw$/;

/** The data's compounds by index, with their names and extended rain/wet metadata */
function acCompounds(mod: ModData, extendedTyres: boolean): AcCompound[] {
  const frontSecs = mod.sections('tyres.ini').filter((s) => /^FRONT(_\d+)?$/.test(s));
  const single = frontSecs.length === 1;
  return frontSecs.map((s) => {
    const suffix = s.slice(5);
    const rearSec = `REAR${suffix}`;
    const name = `${mod.text('tyres.ini', s, 'NAME') ?? ''} ${mod.text('tyres.ini', s, 'SHORT_NAME') ?? ''}`.toLowerCase();
    const numOf = (k: string) => {
      const f = mod.num('tyres.ini', s, k);
      if (Number.isFinite(f)) return f;
      const r = mod.num('tyres.ini', rearSec, k);
      if (Number.isFinite(r)) return r;
      return single ? mod.num('tyres.ini', '_EXTENSION', k) : NaN;
    };
    const rainText = (mod.text('tyres.ini', s, 'RAIN_TYRE') ?? mod.text('tyres.ini', rearSec, 'RAIN_TYRE') ?? (single ? mod.text('tyres.ini', '_EXTENSION', 'RAIN_TYRE') : undefined) ?? '').trim().toUpperCase();
    const rainFlag = rainText === 'TRUE' || rainText === 'YES' || numOf('RAIN_TYRE') > 0;
    const wetGrip = numOf('WET_GRIP');
    const rawDepth = numOf('TREAD_DEPTH');
    const treadDepthMm = Number.isFinite(rawDepth) && rawDepth > 0 ? (rawDepth <= 0.1 ? rawDepth * 1000 : rawDepth) : NaN;
    const treadCover = numOf('TREAD_COVER');
    const rawClear = numOf('WATER_CLEARANCE');
    const rawDiss = numOf('WATER_DISSIPATION');
    const waterClearanceMm =
      Number.isFinite(rawClear) && rawClear > 0
        ? rawClear <= 0.1
          ? rawClear * 1000
          : rawClear
        : Number.isFinite(rawDiss) && rawDiss > 0
          ? rawDiss <= 0.1
            ? rawDiss * 1000
            : rawDiss
          : NaN;
    const trimmed = name.trim();
    const hasRainMeta = rainFlag || (Number.isFinite(wetGrip) && wetGrip > 0) || (Number.isFinite(treadDepthMm) && treadDepthMm > 0) || Number.isFinite(waterClearanceMm);
    // Only classify rain/wet compounds when extended tyres are active or explicit extended rain keys are present,
    // keeping standard non-extended AC cars' wet/intermediate slots unchanged
    const rainKind: AcCompound['rainKind'] = !(hasRainMeta || extendedTyres)
      ? null
      : INTER_COMPOUND_WORD.test(trimmed)
        ? 'intermediate'
        : WET_COMPOUND_WORD.test(trimmed)
          ? 'wet'
          : hasRainMeta
            ? 'rain'
            : null;
    const dyRef = mod.num('tyres.ini', s, 'DY_REF');
    const dy0 = mod.num('tyres.ini', s, 'DY0');
    const dryMuHint = Number.isFinite(dyRef) && dyRef > 0 ? dyRef : Number.isFinite(dy0) && dy0 > 0 ? dy0 : 1;
    return { suffix, name, rainKind, wetGrip, treadDepthMm, treadCover, waterClearanceMm, dryMuHint };
  });
}

/** Which of the data's compounds goes in a dry base slot: one named for it, else the data's default */
function compoundFor(slot: string, compounds: AcCompound[], fallback: string): string {
  const dryPool = compounds.filter((c) => c.rainKind === null);
  const pool = dryPool.length ? dryPool : compounds;
  const word = { soft: /\bsoft\b|\(s\)|^s\b|\bs$/, medium: /\bmedium\b|\bmed\b|\(m\)|\bm$/, hard: /\bhard\b|\(h\)|\bh$/ }[slot];
  const hit = word && pool.find((c) => word.test(c.name.trim()));
  if (hit) return hit.suffix;
  if (dryPool.length && !dryPool.some((c) => c.suffix === fallback)) return dryPool[0].suffix;
  return fallback;
}

/** Which of the data's rain/wet compounds goes in a wet base slot (`intermediate` or `wet`), or null when none does */
function wetCompoundFor(slot: 'intermediate' | 'wet', compounds: AcCompound[]): AcCompound | null {
  const named = compounds.find((c) => c.rainKind === slot);
  if (named) return named;
  const unnamed = compounds.filter((c) => c.rainKind === 'rain');
  if (!unnamed.length) return null;
  if (unnamed.length >= 2) {
    const sorted = [...unnamed].sort((a, b) => {
      const da = Number.isFinite(a.treadDepthMm) ? a.treadDepthMm : NaN;
      const db = Number.isFinite(b.treadDepthMm) ? b.treadDepthMm : NaN;
      if (Number.isFinite(da) && Number.isFinite(db) && da !== db) return da - db;
      return b.dryMuHint - a.dryMuHint;
    });
    return slot === 'intermediate' ? sorted[0] : sorted[sorted.length - 1];
  }
  const only = unnamed[0];
  const shallow = Number.isFinite(only.treadDepthMm) && only.treadDepthMm < 4;
  return (slot === 'intermediate' && shallow) || (slot === 'wet' && !shallow) ? only : null;
}

/**
 * The slip ratio of the drive force's peak, from the angle of the lateral force's (FRICTION_LIMIT_ANGLE) and the
 * longitudinal stiffness's multiplier (CX_MULT, version 10's alone): σ / (1 − σ), σ = tan(angle) ÷ CX_MULT. σ is held
 * to 0.005–0.5, so an angle of 45° or more, or a tiny CX_MULT, still gives a peak (≤ 1) rather than none or a negative one
 */
function peakSlip(angleDeg: number, cxMult: number): number {
  const sigma = Math.min(0.5, Math.max(0.005, Math.tan((angleDeg * Math.PI) / 180) / (cxMult || 1)));
  return sigma / (1 - sigma);
}

/**
 * Whether a tyre section states AC's load-sensitive grip law (DX_REF, DY_REF, LS_EXPX, LS_EXPY, FZ0): version 10's, which
 * data of versions 5 and 7 (and some with no version) state too, beside a DX0/DY0 line left at 0 or at nonsense such
 * as 3.3. The game reads the law where it is stated, or those cars would have no grip or three times too much
 */
function statesRefLaw(mod: ModData, section: string): boolean {
  return ['DX_REF', 'DY_REF', 'LS_EXPX', 'LS_EXPY', 'FZ0'].every((k) => mod.num('tyres.ini', section, k) > 0);
}

/** Maps one AC compound (`FRONT<suffix>` / `REAR<suffix>`) onto a base compound slot (`key`) */
function mapOneCompound(
  mod: ModData,
  m: Mapper,
  base: CarSimProfile,
  key: string,
  suffix: string,
  version: number,
  v10: boolean,
  extendedTyres: boolean,
): { frontDy0: number; peakTempC: number } {
  const F = `FRONT${suffix}`;
  const R = `REAR${suffix}`;
  const c = `config.tyreCompounds.${key}`;
  const readNum = (sec: string, k: string) => {
    const v = mod.num('tyres.ini', sec, k);
    return Number.isFinite(v) || !extendedTyres ? v : mod.num('tyres.ini', '_EXTENSION', k);
  };
  const tf = (k: string) => readNum(F, k);
  const tr = (k: string) => readNum(R, k);
  const label = (k: string) => `tyres.ini [${F}/${R}] ${k}`;
  // A value with a front and a rear: the rear's where the base keeps its own, else the front's for both
  const axle = (path: string, front: unknown, rear: unknown, from: string) => {
    if (!m.set(`${c}.${path}`, front, from)) return;
    if (m.has(`${c}.rearOverride.${path}`)) m.set(`${c}.rearOverride.${path}`, rear, `${from} (rear)`);
    else if (finite(rear) && !same(round(front), round(rear))) m.skip(`${from} (rear: ${JSON.stringify(round(rear))})`, "the base model's tyre has one value for both axles: the front's is used");
  };
  for (const [ax, t] of [['front', tf], ['rear', tr]] as const) {
    const g = `${c}.${ax}`;
    m.set(`${g}.width`, t('WIDTH'), `tyres.ini [${ax === 'front' ? F : R}] WIDTH`);
    m.set(`${g}.radius`, t('RADIUS'), `tyres.ini [${ax === 'front' ? F : R}] RADIUS`);
    m.set(`${g}.rimRadius`, t('RIM_RADIUS'), `tyres.ini [${ax === 'front' ? F : R}] RIM_RADIUS`);
    m.quiet(`${g}.verticalRateScale`, 1, 'tyres.ini RATE (the pressure curve is the axle\'s own)');
    if (Number.isFinite(t('RADIUS_ANGULAR_K'))) m.set(`${g}.radiusGrowthPerRadS`, t('RADIUS_ANGULAR_K') / 1000, `tyres.ini [${ax === 'front' ? F : R}] RADIUS_ANGULAR_K (mm per rad/s)`);
  }
  m.quiet(`${c}.modelData.curve`, 'brush', 'tyres.ini (the brush tyre AC uses)');
  axle('modelData.friction_limit_angle', tf('FRICTION_LIMIT_ANGLE'), tr('FRICTION_LIMIT_ANGLE'), label('FRICTION_LIMIT_ANGLE'));
  // Peak grip against load
  // The loads a law is tabled at, with half, once and twice the reference load among them (the power law's fit)
  const loadsFor = (fz0: number) => [...new Set([500, 1000, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 12000, 15000, 20000, fz0 / 2, fz0, 2 * fz0])].filter(Number.isFinite).sort((a, b) => a - b);
  const loadCurve = (t: (k: string) => number, sec: string, axis: 'Y' | 'X'): Lut => {
    const loads = loadsFor(statesRefLaw(mod, sec) ? t('FZ0') : ride0Load(mod, sec.startsWith('FRONT') ? 'FRONT' : 'REAR'));
    const table = mod.lutOf('tyres.ini', sec, `D${axis}_CURVE`);
    if (table.length >= 2) return rising(table);
    if (statesRefLaw(mod, sec)) return loads.map((fz) => [fz, t(`D${axis}_REF`) * Math.pow(fz / t('FZ0'), t(`LS_EXP${axis}`) - 1)]);
    // An older version: a line, μ = D0 + D1 per 2000 N
    return loads.map((fz) => [fz, Math.max(0.5, t(`D${axis}0`) + (t(`D${axis}1`) * fz) / 2000)]);
  };
  // The power law through a table: μ at the reference load, and its exponent from μ at half and double the load
  const powerLaw = (lut: Lut, fz0: number) => {
    const mu0 = lutAt(lut, fz0);
    const exp = 1 + Math.log(lutAt(lut, 2 * fz0) / lutAt(lut, fz0 / 2)) / Math.log(4);
    return { mu0, exp };
  };
  const fz0F = statesRefLaw(mod, F) ? tf('FZ0') : ride0Load(mod, 'FRONT');
  const fz0R = statesRefLaw(mod, R) ? tr('FZ0') : ride0Load(mod, 'REAR');
  let frontDy0 = NaN;
  for (const axis of ['Y', 'X'] as const) {
    const lf = loadCurve(tf, F, axis);
    const lr = loadCurve(tr, R, axis);
    const fromCurve = mod.lutOf('tyres.ini', F, `D${axis}_CURVE`).length ? `D${axis}_CURVE` : statesRefLaw(mod, F) ? `D${axis}_REF, LS_EXP${axis}, FZ0` : `D${axis}0, D${axis}1`;
    // The table where the base reads one; μ at FZ0 and the load exponent either way (the power law through the
    // table: exactly the data's own where it gives a power law)
    if (m.has(`${c}.modelData.d${axis.toLowerCase()}Curve`)) axle(`modelData.d${axis.toLowerCase()}Curve`, lf, lr, label(fromCurve));
    const pf = powerLaw(lf, fz0F);
    const pr = powerLaw(lr, fz0R);
    if (axis === 'Y') frontDy0 = pf.mu0;
    axle(`modelData.D${axis.toLowerCase()}0`, pf.mu0, pr.mu0, label(`${fromCurve} at FZ0`));
    axle(`modelData.lsExp${axis}`, pf.exp, pr.exp, label(`${fromCurve} (a power law through it)`));
  }
  axle('modelData.Fz0', fz0F, fz0R, label(statesRefLaw(mod, F) ? 'FZ0' : 'the static corner load (no FZ0 in this data version)'));
  if (v10) {
    axle('modelData.peakSlipLoadGain', tf('FLEX_GAIN'), tr('FLEX_GAIN'), label('FLEX_GAIN'));
    axle('modelData.peakSlipPressureGain', tf('PRESSURE_FLEX_GAIN'), tr('PRESSURE_FLEX_GAIN'), label('PRESSURE_FLEX_GAIN'));
    axle('modelData.combinedExponent', tf('COMBINED_FACTOR') || 2, tr('COMBINED_FACTOR') || 2, label('COMBINED_FACTOR'));
    axle('modelData.longStiffnessMult', tf('CX_MULT') || 1, tr('CX_MULT') || 1, label('CX_MULT'));
    m.quiet(`${c}.modelData.use_slip_falloff`, true, label('FALLOFF_LEVEL'));
    axle('modelData.falloff_level', tf('FALLOFF_LEVEL'), tr('FALLOFF_LEVEL'), label('FALLOFF_LEVEL'));
    axle('modelData.falloff_slope', tf('FALLOFF_SPEED'), tr('FALLOFF_SPEED'), label('FALLOFF_SPEED'));
    axle('modelData.slip_ratio_limit', peakSlip(tf('FRICTION_LIMIT_ANGLE'), tf('CX_MULT')), peakSlip(tr('FRICTION_LIMIT_ANGLE'), tr('CX_MULT')), label('FRICTION_LIMIT_ANGLE, CX_MULT (the drive force\'s peak slip)'));
    axle('modelData.brakeDxMod', tf('BRAKE_DX_MOD') || 0, tr('BRAKE_DX_MOD') || 0, label('BRAKE_DX_MOD'));
  } else {
    axle('modelData.curveFullness', tf('XMU'), tr('XMU'), label('XMU'));
    m.quiet(`${c}.modelData.use_slip_falloff`, false, 'tyres.ini (no falloff in this data version)');
    m.skip(label('FLEX'), 'the peak angle\'s growth with load in this data version: not carried');
    // What only version 10 states, at what an older tyre has instead (none of it), not the base's own
    const old = (path: string, front: unknown, rear: unknown, why: string) => {
      m.quiet(`${c}.modelData.${path}`, front, label(why));
      m.quiet(`${c}.rearOverride.modelData.${path}`, rear, label(why));
    };
    old('peakSlipLoadGain', 0, 0, `(version ${version}'s tyre model: no FLEX_GAIN term)`);
    old('peakSlipPressureGain', 0, 0, `(version ${version}'s tyre model: no PRESSURE_FLEX_GAIN term)`);
    old('longStiffnessMult', 1, 1, `(version ${version}'s tyre model: no CX_MULT term)`);
    old('brakeDxMod', 0, 0, `(version ${version}'s tyre model: no BRAKE_DX_MOD term)`);
    // Some older data states version 10's terms anyway (a later file's keys under an older header): listed, not read
    for (const k of ['FLEX_GAIN', 'PRESSURE_FLEX_GAIN', 'CX_MULT', 'BRAKE_DX_MOD', 'COMBINED_FACTOR', 'FALLOFF_LEVEL', 'FALLOFF_SPEED']) {
      if (Number.isFinite(tf(k)) || Number.isFinite(tr(k))) m.skip(label(k), `a version 10 term, under a version ${version} header: read as that version's tyre model reads it, without`);
    }
    old('slip_ratio_limit', peakSlip(tf('FRICTION_LIMIT_ANGLE'), 1), peakSlip(tr('FRICTION_LIMIT_ANGLE'), 1), 'FRICTION_LIMIT_ANGLE (the drive force\'s peak slip)');
  }
  axle('modelData.speedSensitivity', tf('SPEED_SENSITIVITY'), tr('SPEED_SENSITIVITY'), label('SPEED_SENSITIVITY'));
  axle('modelData.relaxationLengthX', tf('RELAXATION_LENGTH'), tr('RELAXATION_LENGTH'), label('RELAXATION_LENGTH'));
  axle('modelData.relaxationLengthY', tf('RELAXATION_LENGTH'), tr('RELAXATION_LENGTH'), label('RELAXATION_LENGTH'));
  axle('modelData.rollingResistance', tf('ROLLING_RESISTANCE_0') / 1000, tr('ROLLING_RESISTANCE_0') / 1000, label('ROLLING_RESISTANCE_0 (N per kN)'));
  if (Number.isFinite(tf('ROLLING_RESISTANCE_1'))) axle('modelData.rollingResistanceSpeedSq', tf('ROLLING_RESISTANCE_1') / 1000, tr('ROLLING_RESISTANCE_1') / 1000, label('ROLLING_RESISTANCE_1'));
  if (Number.isFinite(tf('ROLLING_RESISTANCE_SLIP'))) axle('modelData.rollingResistanceSlipGain', tf('ROLLING_RESISTANCE_SLIP') / 1000, tr('ROLLING_RESISTANCE_SLIP') / 1000, label('ROLLING_RESISTANCE_SLIP'));
  axle('modelData.verticalDamping', tf('DAMP'), tr('DAMP'), label('DAMP'));
  // Pressure: the radial rate at the static pressure, growing per psi; never under a tenth of it, however steep the gain
  const springCurve = (t: (k: string) => number): Lut => {
    const st = t('PRESSURE_STATIC');
    const ideal = t('PRESSURE_IDEAL');
    const xs = ideal > st + 0.5 ? [st - 10, st, ideal, ideal + 10] : [st - 10, st, st + 10];
    return xs.map((psi) => [psi, Math.max(0.1 * t('RATE'), t('RATE') + (t('PRESSURE_SPRING_GAIN') || 0) * (psi - st))]);
  };
  axle('pressureData.optimalPsi', tf('PRESSURE_IDEAL'), tr('PRESSURE_IDEAL'), label('PRESSURE_IDEAL'));
  if (m.has(`${c}.pressureData.setPsi`)) axle('pressureData.setPsi', tf('PRESSURE_STATIC'), tr('PRESSURE_STATIC'), label('PRESSURE_STATIC'));
  axle('pressureData.pressureSpringCurve', springCurve(tf), springCurve(tr), label('RATE, PRESSURE_STATIC, PRESSURE_SPRING_GAIN'));
  if (Number.isFinite(tf('PRESSURE_RR_GAIN'))) axle('pressureData.pressureRollingGain', tf('PRESSURE_RR_GAIN'), tr('PRESSURE_RR_GAIN'), label('PRESSURE_RR_GAIN'));
  axle('pressureData.pressureGripLossPerPsi', tf('PRESSURE_D_GAIN'), tr('PRESSURE_D_GAIN'), label('PRESSURE_D_GAIN'));
  axle('camberData.camberGain', tf('CAMBER_GAIN'), tr('CAMBER_GAIN'), label('CAMBER_GAIN'));
  axle('camberData.dcamber0', tf('DCAMBER_0'), tr('DCAMBER_0'), label('DCAMBER_0'));
  axle('camberData.dcamber1', tf('DCAMBER_1'), tr('DCAMBER_1'), label('DCAMBER_1'));
  const camberLut = rising(mod.lutOf('tyres.ini', F, 'DCAMBER_LUT'));
  if (camberLut.length >= 2) m.set(`${c}.camberData.dcamberLut`, camberLut, label('DCAMBER_LUT'));
  const thermalF = `THERMAL_${F}`;
  const thermalR = `THERMAL_${R}`;
  const perf = rising(mod.lutOf('tyres.ini', thermalF, 'PERFORMANCE_CURVE'));
  const perfR = rising(mod.lutOf('tyres.ini', thermalR, 'PERFORMANCE_CURVE'));
  let peakTempC = NaN;
  if (perf.length >= 2) {
    if (perfR.length >= 2 && !same(round(perf), round(perfR))) {
      axle('thermalData.thermalPerformanceCurve', perf, perfR, `tyres.ini [${thermalF}/${thermalR}] PERFORMANCE_CURVE`);
    } else {
      m.set(`${c}.thermalData.thermalPerformanceCurve`, perf, `tyres.ini [${thermalF}] PERFORMANCE_CURVE`);
    }
    const top = Math.max(...perf.map(([, y]) => y));
    const window = perf.filter(([, y]) => y >= 0.99 * top).map(([x]) => x);
    peakTempC = 0.5 * (window[0] + window[window.length - 1]);
    m.set(`${c}.thermalData.optimalTempC`, [window[0], window[window.length - 1] > window[0] ? window[window.length - 1] : window[0] + 10], `tyres.ini [${thermalF}] PERFORMANCE_CURVE (its peak)`);
  } else {
    const optT = mod.num('tyres.ini', thermalF, 'OPTIMAL_TEMPERATURE');
    const optAlt = Number.isFinite(optT) ? optT : mod.num('tyres.ini', thermalF, 'TEMP_OPT');
    if (Number.isFinite(optAlt) && optAlt > 0) {
      peakTempC = optAlt;
      m.set(`${c}.thermalData.optimalTempC`, [Math.max(10, optAlt - 10), optAlt + 10], `tyres.ini [${thermalF}] optimal temperature`);
    }
  }
  const tread = (k: string) => mod.num('tyres.ini', thermalF, k);
  if (Number.isFinite(tread('GRAIN_GAIN'))) {
    m.set(`${c}.thermalData.tread.grainGain`, tread('GRAIN_GAIN'), `tyres.ini [${thermalF}] GRAIN_GAIN`);
    m.set(`${c}.thermalData.tread.grainGamma`, tread('GRAIN_GAMMA'), `tyres.ini [${thermalF}] GRAIN_GAMMA`);
    m.set(`${c}.thermalData.tread.blisterGain`, tread('BLISTER_GAIN'), `tyres.ini [${thermalF}] BLISTER_GAIN`);
    m.set(`${c}.thermalData.tread.blisterGamma`, tread('BLISTER_GAMMA'), `tyres.ini [${thermalF}] BLISTER_GAMMA`);
  }
  // Extended tread surface rolling heat (`SURFACE_ROLLING_K` → `surfaceHysteresis`) — gated to extended tyre files
  // so standard non-extended AC cars retain identical physics parity
  if (extendedTyres) {
    const surfHyst = (thSec: string, tyreSec: string) => {
      const k = mod.num('tyres.ini', thSec, 'SURFACE_ROLLING_K');
      const val = Number.isFinite(k) ? k : mod.num('tyres.ini', tyreSec, 'SURFACE_ROLLING_K');
      if (!(Number.isFinite(val) && val >= 0)) return NaN;
      const baseComp = base.config.tyreCompounds[key as keyof typeof base.config.tyreCompounds];
      const treadJ = baseComp?.thermalData.surfaceHeatCapacity ?? 120;
      const st = mod.num('tyres.ini', thSec, 'SURFACE_TRANSFER');
      const transfer = Number.isFinite(st) && st > 0 ? st : 0.015;
      const r = mod.num('tyres.ini', tyreSec, 'RADIUS');
      return r > 0 ? (treadJ * transfer * val) / (12 * 1000 * r) : NaN;
    };
    const shF = surfHyst(thermalF, F);
    const shR = surfHyst(thermalR, R);
    if (Number.isFinite(shF)) axle('thermalData.surfaceHysteresis', shF, Number.isFinite(shR) ? shR : shF, `tyres.ini [${thermalF}/${thermalR}] SURFACE_ROLLING_K`);
  }
  // Wear: WEAR_CURVE or extended EXT_WEAR table/flag
  const wearRaw = rising(mod.lutOf('tyres.ini', F, 'WEAR_CURVE'));
  const extWearLut = rising(mod.lutOf('tyres.ini', F, 'EXT_WEAR'));
  const extWearGlobalLut = extendedTyres ? rising(mod.lutOf('tyres.ini', '_EXTENSION', 'EXT_WEAR')) : [];
  const wear = extendedTyres && extWearLut.length >= 2 ? extWearLut : wearRaw.length >= 2 ? wearRaw : extWearLut.length >= 2 ? extWearLut : extWearGlobalLut;
  const wearFrom = wear === wearRaw ? label('WEAR_CURVE') : label('EXT_WEAR');
  if (wear.length >= 2) m.set(`${c}.wear.curve`, wear, wearFrom);
  // Load wear on a wear curve: the compound's own, or the base's (a compound with neither wears as the base's tyres)
  const extWearFlag = mod.num('tyres.ini', F, 'EXT_WEAR') === 1 || (extendedTyres && mod.num('tyres.ini', '_EXTENSION', 'EXT_WEAR') === 1);
  const useLoad = mod.num('tyres.ini', 'VIRTUALKM', 'USE_LOAD');
  if (m.has(`${c}.wear.loadScaled`) && (wear.length >= 2 || m.owns(`${c}.wear.curve`))) {
    const loadScaled = useLoad === 1 || (useLoad !== 0 && extWearFlag);
    m.set(`${c}.wear.loadScaled`, loadScaled, useLoad === 1 ? 'tyres.ini [VIRTUALKM] USE_LOAD' : extWearFlag ? label('EXT_WEAR') : 'tyres.ini [VIRTUALKM] USE_LOAD');
  }
  return { frontDy0, peakTempC };
}

function mapTyres(mod: ModData, m: Mapper, base: CarSimProfile, fallback: string): void {
  const { dry, wet } = baseCompounds(base);
  const rawVersion = (mod.text('tyres.ini', 'HEADER', 'VERSION') ?? '').trim();
  const version = mod.num('tyres.ini', 'HEADER', 'VERSION');
  const extendedTyres = /^extended/i.test(rawVersion) || mod.sections('tyres.ini').includes('_EXTENSION');
  const compounds = acCompounds(mod, extendedTyres);
  const v10 = extendedTyres || version >= 10;
  const usedSuffixes = new Set<string>();

  let dryRefMu = NaN;
  let dryRefTempC = NaN;
  for (const { slot, key } of dry) {
    const suffix = compoundFor(slot, compounds, fallback);
    usedSuffixes.add(suffix);
    const mapped = mapOneCompound(mod, m, base, key, suffix, version, v10, extendedTyres);
    if (!Number.isFinite(dryRefMu) && Number.isFinite(mapped.frontDy0)) dryRefMu = mapped.frontDy0;
    if (!Number.isFinite(dryRefTempC) && Number.isFinite(mapped.peakTempC)) dryRefTempC = mapped.peakTempC;
    // Apply extended wet traits on a street/all-season single-compound base if present on the compound itself
    const ac = compounds.find((x) => x.suffix === suffix);
    const c = `config.tyreCompounds.${key}`;
    if (ac && m.owns(`${c}.wetTraits`)) {
      if (Number.isFinite(ac.wetGrip) && ac.wetGrip > 0) m.set(`${c}.wetTraits.wetGrip`, Math.min(1, Math.max(0.2, ac.wetGrip)), `tyres.ini [FRONT${suffix}] WET_GRIP`);
      if (Number.isFinite(ac.treadDepthMm) && ac.treadDepthMm > 0) m.set(`${c}.wetTraits.treadDepthMm`, Math.min(20, Math.max(0.2, ac.treadDepthMm)), `tyres.ini [FRONT${suffix}] TREAD_DEPTH`);
    }
  }

  // Wet / intermediate compounds: map dedicated extended rain compounds when present, else keep the base's wet tyre at
  // the car's sizes
  for (const { slot, key } of wet) {
    const hit = wetCompoundFor(slot, compounds);
    if (hit) {
      usedSuffixes.add(hit.suffix);
      const mapped = mapOneCompound(mod, m, base, key, hit.suffix, version, v10, extendedTyres);
      const c = `config.tyreCompounds.${key}`;
      const existing = valueAt(base, `${c}.wetTraits`) as WetTyreTraits | undefined;
      const baseTraits = existing ?? WET_TYRE_TRAITS[slot];
      const wetGrip = Number.isFinite(hit.wetGrip) && hit.wetGrip > 0 ? Math.min(1, Math.max(0.2, hit.wetGrip)) : baseTraits.wetGrip;
      const treadDepthMm = Number.isFinite(hit.treadDepthMm) && hit.treadDepthMm > 0 ? Math.min(20, Math.max(0.2, hit.treadDepthMm)) : baseTraits.treadDepthMm;
      const clearMm = Number.isFinite(hit.waterClearanceMm)
        ? Math.min(8, Math.max(0.4, hit.waterClearanceMm))
        : Number.isFinite(hit.treadDepthMm) && hit.treadDepthMm > 0
          ? Math.min(
              8,
              Math.max(
                0.4,
                0.48 * hit.treadDepthMm * (Number.isFinite(hit.treadCover) && hit.treadCover > 0 && hit.treadCover <= 1 ? hit.treadCover / 0.3 : 1),
              ),
            )
          : baseTraits.clearMm;
      const dryGrip =
        Number.isFinite(mapped.frontDy0) && Number.isFinite(dryRefMu) && dryRefMu > 0
          ? Math.min(1, Math.max(0.5, mapped.frontDy0 / dryRefMu))
          : baseTraits.dryGrip;
      const tempShiftC =
        Number.isFinite(mapped.peakTempC) && Number.isFinite(dryRefTempC)
          ? Math.min(0, Math.max(-60, mapped.peakTempC - dryRefTempC))
          : baseTraits.tempShiftC;
      const wetFrom = `tyres.ini [FRONT${hit.suffix}/REAR${hit.suffix}] (${slot} rain compound)`;
      if (m.owns(`${c}.wetTraits`)) {
        m.set(`${c}.wetTraits.dryGrip`, dryGrip, `${wetFrom}: dry grip ratio vs slick`);
        m.set(`${c}.wetTraits.wetGrip`, wetGrip, Number.isFinite(hit.wetGrip) ? `tyres.ini [FRONT${hit.suffix}] WET_GRIP` : `${wetFrom}: wet grip`);
        m.set(`${c}.wetTraits.clearMm`, clearMm, Number.isFinite(hit.treadDepthMm) || Number.isFinite(hit.waterClearanceMm) ? `tyres.ini [FRONT${hit.suffix}] TREAD_DEPTH / water clearance` : `${wetFrom}: water clearance`);
        if (treadDepthMm !== undefined) m.set(`${c}.wetTraits.treadDepthMm`, treadDepthMm, Number.isFinite(hit.treadDepthMm) ? `tyres.ini [FRONT${hit.suffix}] TREAD_DEPTH` : `${wetFrom}: tread depth`);
        m.set(`${c}.wetTraits.tempShiftC`, tempShiftC, `${wetFrom}: thermal window vs slick`);
      } else {
        m.set(
          `${c}.wetTraits`,
          { ...baseTraits, dryGrip, wetGrip, clearMm, ...(treadDepthMm !== undefined ? { treadDepthMm } : {}), tempShiftC },
          wetFrom,
        );
      }
      continue;
    }
    for (const [ax, sec] of [['front', `FRONT${fallback}`], ['rear', `REAR${fallback}`]] as const) {
      for (const [k, path] of [['WIDTH', 'width'], ['RADIUS', 'radius'], ['RIM_RADIUS', 'rimRadius']] as const) {
        m.quiet(`config.tyreCompounds.${key}.${ax}.${path}`, mod.num('tyres.ini', sec, k), `tyres.ini [${sec}] ${k} (the base's wet tyre, at the car's size)`);
      }
    }
  }
  for (const c of compounds) if (!usedSuffixes.has(c.suffix)) m.skip(`tyres.ini [FRONT${c.suffix}/REAR${c.suffix}] (${c.name.trim()})`, 'a compound no slot of the base takes');
}

/** An axle's static corner load (N): an older tyre data version's reference load */
function ride0Load(mod: ModData, axle: 'FRONT' | 'REAR'): number {
  const sus = (s: string, k: string) => mod.num('suspensions.ini', s, k);
  const rawCg = sus('BASIC', 'CG_LOCATION');
  const cg = Number.isFinite(rawCg) && rawCg > 0 && rawCg < 1 ? rawCg : isCosmicAxle(mod, axle) ? 0.48 : rawCg;
  const share = axle === 'FRONT' ? cg : 1 - cg;
  return (mod.num('car.ini', 'BASIC', 'TOTALMASS') * G * share) / 2;
}

/**
 * Aero: the data's elements named as wings go in the base's wings ahead of and behind the CG, with their tables; the
 * rest (the body, splitters, diffusers, a wing the base has no place for) is folded into the body's constant lift and
 * drag at the static ride (the ride-height map's coefficients on a base with one). A wing of the base left over is
 * switched off (no area)
 */
function mapAero(mod: ModData, m: Mapper, base: CarSimProfile, ride: ReturnType<typeof staticRide>): void {
  const elements = aeroElements(mod);
  if (!elements.length) {
    m.skip('aero.ini', 'no aero elements');
    return;
  }
  const wings = base.config.aero.wings;
  const slot = (name: string) => wings.findIndex((w) => w.name === name);
  const used = new Set<number>();
  const folded: AeroElement[] = [];
  const pickup = { front: mod.num('car.ini', 'RIDE', 'PICKUP_FRONT_HEIGHT'), rear: mod.num('car.ini', 'RIDE', 'PICKUP_REAR_HEIGHT') };
  for (const e of elements) {
    const z = e.position[2] ?? 0;
    const want = /wing|spoiler|flap/i.test(e.name) && !/diff|floor|under|body/i.test(e.name) ? (z >= 0 ? 'FRONT_WING' : 'REAR_WING') : null;
    const i = want ? slot(want) : -1;
    // A wing slot takes a lift table the game can look up (two points or more); one of a single value is a constant
    if (i < 0 || used.has(i) || rising(e.cl).length < 2) {
      folded.push(e);
      continue;
    }
    used.add(i);
    const w = `config.aero.wings[${i}]`;
    const from = `aero.ini [${e.section}] (${e.name})`;
    const heightRef = wings[i].heightRef;
    const ref = heightRef === 'front' ? pickup.front : heightRef === 'rear' ? pickup.rear : 0.5 * (pickup.front + pickup.rear);
    // Ground-height tables against the pickup the element's axle reads: moved by the element's height below it
    const drop = Number.isFinite(ref) ? ref - (e.position[1] ?? 0) : 0;
    const shift = (lut: Lut): Lut => (lut.length >= 2 ? rising(lut.map(([x, y]) => [x + drop, y])) : FLAT);
    m.set(`${w}.area`, e.area, `${from} CHORD × SPAN`);
    m.set(`${w}.positionZ`, z, `${from} POSITION z`);
    m.set(`${w}.angleDeg`, e.angle, `${from} ANGLE`);
    m.set(`${w}.lutAOA_CL`, rising(e.cl), `${from} LUT_AOA_CL × CL_GAIN`);
    m.set(`${w}.lutAOA_CD`, e.cd.length >= 2 ? rising(e.cd) : FLAT.map(([x]) => [x, 0]), `${from} LUT_AOA_CD × CD_GAIN`);
    m.set(`${w}.lutGH_CL_mult`, shift(e.ghCl), `${from} LUT_GH_CL (at the element's own height)`);
    m.set(`${w}.lutGH_CD_mult`, shift(e.ghCd), `${from} LUT_GH_CD`);
    if (m.has(`${w}.lutYaw_CL_mult`)) m.set(`${w}.lutYaw_CL_mult`, yawTable(e.yawClGain), `${from} YAW_CL_GAIN`);
    if (m.has(`${w}.dragY`)) m.set(`${w}.dragY`, e.position[1] ?? 0, `${from} POSITION y`);
  }
  wings.forEach((w, i) => {
    if (!used.has(i)) m.quiet(`config.aero.wings[${i}].area`, 0, `aero.ini (no element for the base's ${w.name})`);
  });
  // The folded elements, as constants at the static ride, split to the axles by their position
  let front = 0;
  let rear = 0;
  let cdA = 0;
  let cdAy = 0;
  for (const e of folded) {
    const share = Math.min(1, Math.max(0, ((e.position[2] ?? 0) + ride.b) / ride.wheelbase));
    front += e.clA * share;
    rear += e.clA * (1 - share);
    cdA += e.cdA;
    cdAy += e.cdA * (e.position[1] ?? 0);
  }
  // No element left for the body (wings alone): the body makes no lift or drag of its own, not the base's
  const from = folded.length
    ? `aero.ini ${folded.map((e) => `[${e.section}] ${e.name}`).join(', ')} (at the static ride, its tables read once)`
    : 'aero.ini (its elements are all wings: no lift or drag of the body)';
  const map = base.config.aero.rhMap;
  const acMap = folded.find((e) => e.map)?.map;
  if (map && acMap) {
    // The car's aero map in the base's: its tables over its own heights, with the other folded elements' constant
    // lift and drag in them (the wings, in their slots, add theirs on top, as in the game the map came from)
    let oF = 0;
    let oR = 0;
    let oCd = 0;
    for (const e of folded.filter((x) => !x.map)) {
      const share = Math.min(1, Math.max(0, ((e.position[2] ?? 0) + ride.b) / ride.wheelbase));
      oF += e.clA * share;
      oR += e.clA * (1 - share);
      oCd += e.cdA;
    }
    const foldedTrims = acMap.speedFolded.length ? `; folded ${acMap.speedFolded.join(', ')}` : '';
    const fromMap = `aero.ini [${acMap.section}] (${acMap.picked === 'the first' ? 'its first map' : `the map ${acMap.picked} picks`}${foldedTrims})${oF || oR || oCd ? ` + the elements' constants at the static ride` : ''}`;
    const rawClA = acMap.clA + oF + oR;
    const clA = Math.abs(rawClA) <= 1e-3 && Math.abs(acMap.clA) > 1e-3 ? acMap.clA : rawClA;
    const rawCdAll = Math.max(0, acMap.cdA + oCd);
    const cdAll = rawCdAll <= 1e-3 && acMap.cdA > 1e-3 ? acMap.cdA : rawCdAll;
    const cell = (i: number, j: number) => acMap.clA * acMap.cl[i][j];
    m.set('config.aero.rhMap.clA', clA, `${fromMap}: CL_MULT (CL·A)`);
    m.set('config.aero.rhMap.cdA', cdAll, `${fromMap}: CD_MULT (CD·A)`);
    m.set('config.aero.rhMap.frontRh', acMap.front, `${fromMap}: MAP_CL_RH's front ride heights`);
    m.set('config.aero.rhMap.rearRh', acMap.rear, `${fromMap}: MAP_CL_RH's rear ride heights`);
    m.set('config.aero.rhMap.cl', acMap.cl.map((row, i) => row.map((_, j) => (Math.abs(clA) > 1e-6 ? (cell(i, j) + oF + oR) / clA : 1))), `${fromMap}: MAP_CL_RH`);
    m.set('config.aero.rhMap.cd', acMap.cd.map((row) => row.map((v) => (cdAll > 1e-6 ? Math.max(0, (acMap.cdA * v + oCd) / cdAll) : 1))), `${fromMap}: MAP_CD_RH`);
    m.set(
      'config.aero.rhMap.balance',
      acMap.balance.map((row, i) =>
        row.map((b, j) => {
          const all = cell(i, j) + oF + oR;
          return Math.abs(all) > 1e-6 ? Math.min(1, Math.max(0, (cell(i, j) * b + oF) / all)) : 0.5;
        }),
      ),
      `${fromMap}: MAP_BALANCE_RH + BALANCE_OFFSET (the front's share)`,
    );
    for (const [k, key] of [['yawCl', 'MAP_YAW_CL'], ['yawCd', 'MAP_YAW_CD'], ['yawBalance', 'MAP_YAW_BALANCE'], ['rollCl', 'MAP_ROLL_CL'], ['rollCd', 'MAP_ROLL_CD'], ['rollBalance', 'MAP_ROLL_BALANCE']] as const) {
      m.set(`config.aero.rhMap.${k}`, acMap[k], `aero.ini [${acMap.section}] ${key}`);
    }
    for (const [k, key] of [['front', 'FRONT_FORCE_DELAY'], ['rear', 'REAR_FORCE_DELAY'], ['drag', 'DRAG_FORCE_DELAY']] as const) {
      if (acMap.delays[k] > 0) m.set(`config.aero.rhMap.${k}DelayS`, acMap.delays[k], `aero.ini [${acMap.section}] ${key}`);
    }
    m.quiet('config.aero.rhMap.activeAero', { dClAFront: 0, dClARear: 0, dCdA: 0 }, 'aero.ini (no active aero)');
    for (const k of acMap.speed) m.skip(`aero.ini [${acMap.section}] ${k}`, acMap.speedNotes[k] ?? 'a speed or steering table on the map: not modelled (the map stays as it is at every speed and lock)');
  } else if (map) {
    const total = front + rear;
    m.set('config.aero.rhMap.clA', total, `${from}: CL·A`);
    m.set('config.aero.rhMap.cdA', cdA, `${from}: CD·A`);
    const grid = (v: number) => map.rearRh.map(() => map.frontRh.map(() => v));
    m.set('config.aero.rhMap.cl', grid(1), `${from} (no ride-height map)`);
    m.set('config.aero.rhMap.cd', grid(1), `${from} (no ride-height map)`);
    // The front's share of the total, net lift too (the game holds it between 0 and 1); half and half when there is none
    m.set('config.aero.rhMap.balance', grid(Math.abs(total) > 1e-6 ? Math.min(1, Math.max(0, front / total)) : 0.5), `${from}: the front's share`);
    for (const k of ['rollCl', 'rollCd', 'yawCl', 'yawCd'] as const) m.quiet(`config.aero.rhMap.${k}`, [[-30, 1], [30, 1]], `${from} (no roll or yaw tables)`);
    for (const k of ['rollBalance', 'yawBalance'] as const) m.quiet(`config.aero.rhMap.${k}`, [[-30, 0], [30, 0]], `${from} (no roll or yaw tables)`);
    m.quiet('config.aero.rhMap.activeAero', { dClAFront: 0, dClARear: 0, dCdA: 0 }, 'aero.ini (no active aero)');
  } else {
    m.set('config.aero.front_lift', front, `${from}: CL·A ahead`);
    m.set('config.aero.rear_lift', rear, `${from}: CL·A behind`);
    m.set('config.aero.drag', cdA, `${from}: CD·A`);
    if (m.has('config.aero.dragCentreY') && cdA > 0) m.set('config.aero.dragCentreY', cdAy / cdA, `${from}: POSITION y, by drag`);
  }
  for (const e of folded) if (e.ghCl.length >= 2 || e.cl.length >= 3) m.skip(`aero.ini [${e.section}] ${e.name}: its angle and ground-height tables`, 'read once at the static ride: the element no longer changes with pitch or ride height');
  if (acMap && !map) m.skip(`aero.ini [${acMap.section}]: its ride-height, yaw and roll tables`, `read once at the static ride (the base model has no ride-height map): its CL·A ${(acMap.clA).toFixed(2)} and its balance stay as they are there`);
  for (const s of mod.sections('aero.ini').filter((x) => /^FIN_\d+$/.test(x))) m.skip(`aero.ini [${s}]`, 'a fin (side force in yaw): not modelled');
}

/**
 * The AI's and the HUD's plan of the car (`speedProfile`): its mass, drag, downforce, brakes and power from the data, its
 * grip the base's scaled by the data's tyres against the base's at the static load. A base that plans without one (the
 * 2026 F1 car, which drives the circuit's own guide, made for it) is scaled from the plan the simulation keeps of it for
 * the wet (`createLc26ProfileCarModel`): on the circuit's guide, a mod car drove the 2026 car's corner speeds, and 58
 * open-wheelers of one library slid off RISE on the autopilot, as their AI would in a race; on plans of their own, 38 of
 * them (Kunos's Lotus 72D and 98T among them) lap it cleanly
 */
function mapPlanning(mod: ModData, m: Mapper, base: CarSimProfile, ride: ReturnType<typeof staticRide>): void {
  const basePlan = base.speedProfile;
  const sp = basePlan ?? createLc26ProfileCarModel();
  const elements = aeroElements(mod);
  const clA = elements.reduce((s, e) => s + e.clA, 0);
  const cdA = elements.reduce((s, e) => s + e.cdA, 0);
  const frontCl = elements.reduce((s, e) => s + e.clA * Math.min(1, Math.max(0, ((e.position[2] ?? 0) + ride.b) / ride.wheelbase)), 0);
  const mass = mod.num('car.ini', 'BASIC', 'TOTALMASS');
  const c = defaultCompound(mod);
  const radius = mod.num('tyres.ini', `REAR${c}`, 'RADIUS');
  const turbos = acTurbos(mod);
  // The peak up to the limiter, as the engine reaches it (acCarFacts' rule); an engine that can't drive the car plans
  // on the base's, as it drives
  const table = acTorqueTable(mod);
  // The car's own hybrid or electric drive (`acElectricDrive`, on a base that runs it): its motor at the gearbox beside
  // the engine at every engine speed, and its front motors' peak on top, a race hybrid's too. Its AI deploys them as a
  // driver does, flat out until a lap's ration is spent; a plan short of their power has it lift on the straights.
  // An electric car's motor stands in its engine's table (as the engine's own does: `mapPhysics`)
  const ed = carDrive(mod, base);
  const drive = ed?.drive ? ed : null;
  let torque = table.lut;
  let lim = acLimiter(mod, torque);
  let electric = false;
  if (drive?.drive?.electricOnly && drive.crank && torque.length >= 2) {
    const motorLut = drive.crank;
    const both = [...new Set([...torque.map(([r]) => r), ...motorLut.map(([r]) => r)])].sort((a, b) => a - b).map((rpm): [number, number] => [rpm, Math.max(0, lutAt(torque, rpm)) + lutAt(motorLut, rpm)]);
    const bothLim = acLimiter(mod, both);
    if (engineDrives(both, bothLim.rpm)) [torque, lim, electric] = [both, bothLim, true];
  }
  const own = engineDrives(torque, lim.rpm);
  const limiter = own ? lim.rpm : base.config.gearbox.gears.redline_rpm;
  let peakW = own ? 0 : sp.maxDrivePowerW;
  const motor = electric ? null : drive ? drive.crank : own ? acHybridAssist(mod)?.lut : null;
  const rpms = motor ? [...new Set([...torque.map(([r]) => r), ...motor.map(([r]) => r)])].sort((a, b) => a - b) : torque.map(([r]) => r);
  if (own) for (const rpm of rpms) if (rpm > 0 && rpm <= limiter) peakW = Math.max(peakW, (lutAt(torque, rpm) * (1 + (electric ? 0 : acBoost(turbos, rpm))) + (motor ? lutAt(motor, rpm) : 0)) * ((rpm * Math.PI) / 30));
  peakW += drive ? frontMotorPeakW(mod, drive.axle) : frontMotorPeakW(mod);
  // Top speed: the limiter in top gear, or where the power meets the drag
  const ratios = Array.from({ length: mod.num('drivetrain.ini', 'GEARS', 'COUNT') || 0 }, (_, i) => mod.num('drivetrain.ini', 'GEARS', `GEAR_${i + 1}`));
  const top = ratios.length ? ((limiter * Math.PI) / 30 / (ratios[ratios.length - 1] * mod.num('drivetrain.ini', 'GEARS', 'FINAL'))) * radius : NaN;
  const vDrag = Math.cbrt(peakW / Math.max(0.1, 0.5 * RHO * cdA));
  const from = `car.ini, aero.ini, brakes.ini, ${own ? table.name : "the base's engine"} (the AI's and HUD's plan of the car)`;
  m.set('speedProfile.massKg', mass, `${from}: TOTALMASS`);
  m.set('speedProfile.downforceCoef', Math.max(0, 0.5 * RHO * clA), `${from}: Σ CL·A`);
  m.set('speedProfile.dragCoef', Math.max(1e-4, 0.5 * RHO * cdA), `${from}: Σ CD·A`);
  m.set('speedProfile.rearDownforceShare', clA > 1e-6 ? Math.min(1, Math.max(0, 1 - frontCl / clA)) : 0.5, `${from}: the elements' positions`);
  const rawCgLoc = mod.num('suspensions.ini', 'BASIC', 'CG_LOCATION');
  const cgLoc = Number.isFinite(rawCgLoc) && rawCgLoc > 0 && rawCgLoc < 1 ? rawCgLoc : ride.front.cosmic || ride.rear.cosmic ? 0.48 : rawCgLoc;
  m.set('speedProfile.rearWeightFraction', 1 - cgLoc, `${from}: CG_LOCATION`);
  m.set('speedProfile.maxBrakeForceN', (2 * acBrakes(mod).maxTorqueNm) / radius, `${from}: the brakes' torque (MAX_TORQUE, or the advanced brakes') ÷ RADIUS`);
  m.set('speedProfile.maxDrivePowerW', peakW, `${from}: its peak`);
  m.set('speedProfile.vMaxMs', Number.isFinite(top) ? Math.min(top, vDrag) : vDrag, `${from}: the limiter in top gear, or power against drag`);
  // Grip: the base's planning μ, scaled by the data's peak μ against the base's at each one's static front load
  const bc = base.config;
  const baseTyre = bc.tyreCompounds[bc.compoundSlots.soft]!.modelData;
  const baseLoad = (bc.chassis.totalMassKg * G * bc.chassis.frontWeightFraction) / 2;
  const baseMu = (axis: 'y' | 'x') => {
    const curve = axis === 'y' ? baseTyre.dyCurve : baseTyre.dxCurve;
    if (curve?.length) return lutAt(curve, baseLoad);
    const [d0, exp] = axis === 'y' ? [baseTyre.Dy0, baseTyre.lsExpY] : [baseTyre.Dx0, baseTyre.lsExpX];
    return d0 * Math.pow(baseLoad / baseTyre.Fz0, exp - 1);
  };
  const load = ride0Load(mod, 'FRONT');
  const version = mod.num('tyres.ini', 'HEADER', 'VERSION');
  const t = (k: string) => mod.num('tyres.ini', `FRONT${c}`, k);
  const acMu = (axis: 'Y' | 'X') => {
    const curve = mod.lutOf('tyres.ini', `FRONT${c}`, `D${axis}_CURVE`);
    if (curve.length) return lutAt(curve, load);
    if (statesRefLaw(mod, `FRONT${c}`)) return t(`D${axis}_REF`) * Math.pow(load / t('FZ0'), t(`LS_EXP${axis}`) - 1);
    return t(`D${axis}0`) + (t(`D${axis}1`) * load) / 2000;
  };
  m.set('speedProfile.muLat', sp.muLat * (acMu('Y') / baseMu('y')), `${from}: tyres.ini peak μ against the base's`);
  m.set('speedProfile.muLong', sp.muLong * (acMu('X') / baseMu('x')), `${from}: tyres.ini peak μ against the base's`);
  // The 2026 car's own plan knows its tyres' μ falling with the aero load; the mod's tyres are planned the same way
  if (!basePlan && sp.muLoadExp !== undefined) m.set('speedProfile.muLoadExp', sp.muLoadExp, `${from}: the 2026 car's plan's load sensitivity`);
  m.set('padLateralMu', base.padLateralMu * (acMu('Y') / baseMu('y')), "tyres.ini peak μ against the base's (the steering assist's grip)");
  // The braking envelope: lowG + aeroG × (v / refMs)², the downforce's share at the reference speed. The autopilot
  // plans its corners on it too (a fixed share over it: the base's tyre corners harder than it brakes), so it is the
  // lesser of the data's longitudinal and lateral peaks against the base's: an AC slick's lateral peak is its
  // longitudinal one (DY_REF = DX_REF), and planned on the longitudinal its corners were taken a tenth past its grip
  // (Kunos-tyred GT cars spun at RISE's braking zones on the autopilot)
  const lowG = base.braking.lowG * Math.min(acMu('X') / baseMu('x'), acMu('Y') / baseMu('y'));
  m.set('braking.lowG', lowG, "tyres.ini peak μ against the base's, the lesser of the longitudinal and lateral (the braking and cornering envelope)");
  m.set('braking.aeroG', Math.max(0, (0.5 * RHO * clA * base.braking.refMs ** 2) / (mass * G)) * lowG, `${from}: Σ CL·A at the envelope's reference speed`);
}

// ---------------------------------------------------------------------------------------------------------------------
// The patch
// ---------------------------------------------------------------------------------------------------------------------

export interface AcPhysicsPatch {
  base: VehicleModelId;
  why: string;
  /** `{ format, profile }`: what cars/<id>/physics.json holds */
  file: { format: number; profile: Record<string, unknown> };
  mapped: MappedValue[];
  /** Every value of the car's data the patch leaves out or approximates, each once, with why */
  unmapped: Unmapped[];
  /** `unmapped` in a few kinds, for the player's short summary (`notCarriedLines`) */
  notCarried: NotCarriedGroup[];
  /** Plain sentences for the player: what the import had to do instead of the car's own data, beyond `unmapped` */
  warnings: string[];
  /** The profile the game builds from it */
  profile: CarSimProfile;
}

/** One kind of value the patch leaves out */
export interface NotCarriedGroup {
  /** What they have in common, in words a player follows */
  kind: string;
  count: number;
  /** How many come from each data file, most first */
  files: { file: string; count: number }[];
}

// The kinds, the first that matches a reason: what the game can't hold, what it holds in a simpler form, what the
// data doesn't state (the base's value stands)
const NOT_CARRIED_KINDS: { kind: string; test: RegExp }[] = [
  { kind: "refused by the game's own check", test: /^refused by the game's check/ },
  { kind: 'not in its data, so the base model\'s values stand', test: /^(not in the data|missing or empty|no aero elements|no overrun|not above 0)/ },
  { kind: 'with no place in the base model', test: /^the base model has no |^a compound no slot|^four-wheel drive needs|^the base model drives its rear wheels/ },
  { kind: 'simplified to fit the base model', test: /one value for both axles|one stop|linear|read once|stays the base's|stays as it is|the full boost is in the power curve|stands in|by wire|raised/ },
  { kind: 'not modelled by the game', test: /./ },
];

/** `unmapped` by kind (`NOT_CARRIED_KINDS`), the kinds in that order */
export function groupNotCarried(unmapped: readonly Unmapped[]): NotCarriedGroup[] {
  const groups: NotCarriedGroup[] = [];
  for (const { kind, test } of NOT_CARRIED_KINDS) {
    const here = unmapped.filter((u) => NOT_CARRIED_KINDS.find((k) => k.test.test(u.why))?.kind === kind);
    if (!here.length) continue;
    const files = new Map<string, number>();
    for (const u of here) {
      const mFile = /^(?:[\w.-]+\/)*([\w.-]+\.(?:ini|lut|2dlut|lua))\b/i.exec(u.from);
      const file = mFile ? mFile[1] : 'its data';
      files.set(file, (files.get(file) ?? 0) + 1);
    }
    groups.push({ kind, count: here.length, files: [...files].map(([file, count]) => ({ file, count })).sort((a, b) => b.count - a.count) });
  }
  return groups;
}

/** The not-carried list in a few lines: `12 with no place in the base model (tyres.ini 8, engine.ini 4)` */
export function notCarriedLines(patch: Pick<AcPhysicsPatch, 'notCarried'>): string[] {
  return patch.notCarried.map((g) => `${g.count} ${g.kind} (${g.files.map((f) => `${f.file} ${f.count}`).join(', ')})`);
}

function buildPatch(values: MappedValue[], base: CarSimProfile): Record<string, unknown> {
  const patch: Record<string, unknown> = {};
  for (const v of values) setAt(patch, v.path, v.value);
  // A patched list replaces the base's: the wings the patch leaves alone are kept as the base's own
  const wings = valueAt(patch, 'config.aero.wings');
  if (Array.isArray(wings)) while (wings.length < base.config.aero.wings.length) wings.push({});
  return patch;
}

/**
 * The launch rpm of a car's auto-clutch (`ClutchData.launchRpm`), from its finished profile: the lowest engine speed,
 * from its clutch lock + 500 rpm up to its peak torque, at which first gear turns the driven wheels as hard as their
 * tyres grip (peak μ at the axle's load, the weight moved back by that very acceleration), its peak torque's when none
 * does. Launching higher only spins the wheels, lower bogs the engine as the clutch closes
 */
export function launchRpmFor(profile: CarSimProfile): number | undefined {
  const c = profile.config;
  const t = c.tyreCompounds[c.compoundSlots.soft];
  if (!t || !c.gearbox.ratios.length) return undefined;
  const front = t.modelData;
  const rear = { ...front, ...(t.rearOverride?.modelData ?? {}) };
  // A rear Fz0 of its own is the rear's; without, the front's scaled by section width (as the simulation reads it)
  const fz0Rear = t.rearOverride?.modelData?.Fz0 ?? front.Fz0 * (t.rear.width / t.front.width);
  const mu = (d: typeof front, fz0: number, fz: number): number => {
    const L = d.dxCurve;
    if (L && L.length >= 2) return lutAt(L as Lut, fz);
    return d.Dx0 * Math.pow(fz / fz0, d.lsExpX - 1);
  };
  const m = c.chassis.totalMassKg;
  const wb = c.chassis.wheelbase;
  const h = c.chassis.cgHeight;
  const f = c.chassis.frontWeightFraction;
  const awd = c.awd && c.awd.centre.maxTorqueNm > 0;
  const fwd = !awd && c.drivenAxle === 'front';
  // An AWD car's front takes no more than its coupling hands it in first gear
  const frontMost = awd ? (c.awd!.centre.maxTorqueByGear?.[0]?.[1] ?? c.awd!.centre.maxTorqueNm) / t.front.radius : 0;
  let a = 0;
  let F = 0;
  for (let k = 0; k < 8; k++) {
    const nf = Math.max(0, m * G * f - (m * a * h) / wb);
    const nr = m * G * (1 - f) + (m * a * h) / wb;
    const ff = nf * mu(front, front.Fz0, nf / 2);
    const fr = nr * mu(rear, fz0Rear, nr / 2);
    F = awd ? Math.min(ff, frontMost) + fr : fwd ? ff : fr;
    a = F / m;
  }
  const radius = (fwd ? t.front : t.rear).radius;
  const need = (F * radius) / (c.gearbox.ratios[0] * c.gearbox.finalDrive * c.gearbox.efficiency);
  const curve = c.engine.powerCurve;
  const limiter = c.gearbox.gears.redline_rpm;
  const torque = (rpm: number) => (lutAt(curve as Lut, rpm) * 1000) / ((rpm * Math.PI) / 30);
  let peakRpm = 0;
  let peakNm = 0;
  for (const [rpm] of curve) {
    if (rpm > 0 && rpm <= limiter && torque(rpm) > peakNm) {
      peakNm = torque(rpm);
      peakRpm = rpm;
    }
  }
  const lo = c.clutch.lockRpm + 500;
  if (!(need > 0) || !(peakRpm > 0) || !(lo < limiter)) return undefined;
  const hi = Math.max(lo, Math.min(peakRpm, 0.9 * limiter));
  for (let rpm = lo; rpm <= hi; rpm += 50) if (torque(rpm) >= need) return Math.round(rpm);
  return Math.round(hi);
}

/**
 * The car's tyre as the game reads its peaks (VehiclePhysics `createTyreRuntime`), on the compound it starts on: the
 * peak brake slip on the front axle, and the peak drive slip on the driven axle (the rear tyre's own values there)
 */
export function tyrePeakSlips(profile: CarSimProfile): { brake: number; drive: number } {
  const c = profile.config;
  const data = compoundData(c, compoundForSlot(c.compoundSlots, carCompoundSlots(c.compoundSlots)[0]));
  const front = createTyreRuntime(data, false);
  const driven = c.drivenAxle === 'front' ? front : createTyreRuntime(data, true);
  return { brake: front.nominalPeakBrakeSlip, drive: driven.nominalPeakDriveSlip };
}

/**
 * The aid values a car's own tyres decide, as the game's own cars have theirs (tc-levels.ts, abs-levels.ts): a level is
 * a share of the car's own tyre's peak slip.
 *
 * - `electronics.tcLevels`, the twelve TC slip targets the driver's level reads, built on its own tyre's peak drive slip
 *   (the base's were built on the base's tyre), with TC 1 its switch's loosest position (`tcOneShare`) when its data
 *   gives one, else the base's TC 1 share
 * - at Pro, for an aid the car has, the level whose target is nearest the data's SLIP_RATIO_LIMIT, as the game's ports
 *   pick theirs (the R8 Hypercar: TC 2, 15 %, nearest its data's 20 %; ABS 1,
 *   15.0 %, its 15 %)
 */
export function aidValuesFor(profile: CarSimProfile, base: CarSimProfile, aids: Mapper['aids']): MappedValue[] {
  const out: MappedValue[] = [];
  const peaks = tyrePeakSlips(profile);
  const round4 = (x: number) => Math.round(x * 10000) / 10000;
  let tcLevels = profile.electronics?.tcLevels;
  if (base.electronics?.tcLevels && peaks.drive > 0) {
    const tc1 = aids?.tcLoosest !== undefined ? tcOneShare(aids.tcLoosest, peaks.drive) : (base.electronics.tc1PeakShare ?? TC_LEVEL_PEAK_SHARE[0]);
    tcLevels = tcLevelsForPeak(peaks.drive, tc1);
    out.push({ path: 'electronics.tcLevels', value: tcLevels, from: `its tyre's peak drive slip, ${round4(peaks.drive)} (the game's TC scale, tc-levels.ts)` });
    if (base.electronics.tc1PeakShare !== undefined && aids?.tcLoosest !== undefined) {
      out.push({ path: 'electronics.tc1PeakShare', value: round4(tc1), from: `electronics.ini [TRACTION_CONTROL] CURVE: its loosest position, ${aids.tcLoosest}` });
    }
  }
  const nearest = (targets: (level: number) => number, want: number) => {
    let best = 1;
    for (let level = 2; level <= 12; level++) if (Math.abs(targets(level) - want) < Math.abs(targets(best) - want)) best = level;
    return best;
  };
  if (aids?.absTarget !== undefined && peaks.brake > 0) {
    const level = nearest((l) => ABS_LEVEL_PEAK_SHARE[l - 1] * peaks.brake, aids.absTarget);
    out.push({ path: 'assistDials.pro.absLevel', value: level, from: `${aids.from.abs}: ABS ${level}, ${round4(ABS_LEVEL_PEAK_SHARE[level - 1] * peaks.brake)} on its tyre's peak brake slip ${round4(peaks.brake)}, the nearest level` });
  }
  if (aids?.tcTarget !== undefined && tcLevels?.length === 12) {
    const level = nearest((l) => tcLevels![12 - l], aids.tcTarget);
    out.push({ path: 'assistDials.pro.tcLevel', value: level, from: `${aids.from.tc}: TC ${level}, ${tcLevels[12 - level]} on its tyre's peak drive slip ${round4(peaks.drive)}, the nearest level` });
  }
  return out;
}

/**
 * The car's physics patch on `base` (chosen by `chooseBaseModel` when absent), checked as the game checks a physics
 * file: a value it refuses is moved to the unmapped list with its reason, and the rest is checked again
 */
export function acPhysicsPatch(dir: string, opts: { base?: VehicleModelId; ui?: UiCar; frontBias?: { share: number; why: string } } = {}): AcPhysicsPatch {
  const mod = new ModData(dir);
  if (!mod.present) throw new Error(`${basename(resolve(dir))} has no physics to read: ${mod.missing}`);
  const ui = opts.ui ?? readUiCar(dir);
  const choice = opts.base ? { base: opts.base, why: 'named' } : chooseBaseModel(acCarFacts(mod, ui));
  const baseProfile = VEHICLE_MODELS[choice.base]?.simProfile;
  if (!baseProfile) throw new Error(`${choice.base} takes no physics file; the bases are ${BASE_MODELS.join(', ')}`);
  const mapper = acPhysicsValues(mod, baseProfile);
  // A brake balance moved forward by the import (`drivablePhysics`), in place of the data's
  if (opts.frontBias) mapper.set('config.brakes.front_bias', opts.frontBias.share, opts.frontBias.why);
  let values = mapper.values;
  const unmapped = [...mapper.unmapped];
  let launchRead = !mapper.launchFrom;
  let aidsRead = false;
  for (let round = 0; round < 20; round++) {
    const file = { format: MOD_PHYSICS_FORMAT, profile: buildPatch(values, baseProfile) };
    const result = modSimProfile(baseProfile, file, `mod:check/${basename(resolve(dir))}`);
    // The TC levels and the aids' Pro levels are read from the tyres the rest makes (their peak slips, as the game reads
    // them), as the launch rpm is
    if (result.ok && !aidsRead) {
      aidsRead = true;
      const more = aidValuesFor(result.profile, baseProfile, mapper.aids);
      if (more.length) {
        values = [...values.filter((v) => !more.some((x) => x.path === v.path)), ...more];
        continue;
      }
    }
    // The launch rpm is read from the profile the rest makes (its tyres, mass, gearing and engine as the game has them)
    if (result.ok && !launchRead) {
      launchRead = true;
      const rpm = launchRpmFor(result.profile);
      if (rpm !== undefined && rpm !== result.profile.config.clutch.launchRpm) {
        values = [...values, { path: 'config.clutch.launchRpm', value: rpm, from: mapper.launchFrom! }];
        continue;
      }
    }
    if (result.ok) return { ...choice, file, mapped: values, unmapped, notCarried: groupNotCarried(unmapped), warnings: [...mapper.warnings], profile: result.profile };
    const refused = new Set<MappedValue>();
    for (const err of result.errors) {
      const at = /^profile\.(\S+?):/.exec(err)?.[1] ?? '';
      // The value the problem is at, or within; a problem with a whole object (its values disagree), its values named
      let hit = values.filter((v) => at === v.path || at.startsWith(`${v.path}.`) || at.startsWith(`${v.path}[`));
      if (!hit.length) hit = values.filter((v) => v.path.startsWith(`${at}.`) && err.includes(v.path.slice(v.path.lastIndexOf('.') + 1)));
      if (!hit.length) hit = values.filter((v) => v.path.startsWith(`${at}.`) || v.path.startsWith(`${at}[`));
      if (!hit.length) throw new Error(`the physics patch is refused, and no value of it is to blame: ${err}`);
      for (const v of hit) {
        refused.add(v);
        leaveOnce(unmapped, v.from, `refused by the game's check: ${err.replace(/^profile\./, '')}`);
      }
    }
    values = values.filter((v) => !refused.has(v));
  }
  throw new Error('the physics patch is still refused after taking out every value the check named');
}

/**
 * The bases a rear-driven car goes to, in order, when its physics don't drive on the one chosen for it: ones that carry
 * what the first can't. The 2026 car spins a 1960s single seater under power, and runs a 1991 one wide on the brakes
 * (its hybrid taken out, the same), which the 2007 car drives; the road bases (front-engined hatches, one tyre for both axles) spin some rear- and mid-engined road cars,
 * and the 934 (one grip law for both axles) some classic racers on rear tyres of their own, which the M1 carries
 */
const FALLBACK_BASES: Partial<Record<VehicleModelId, VehicleModelId[]>> = {
  'f12026-car': ['f1-2007', 'bmw-m1-procar'],
  'porsche-934-rsr': ['bmw-m1-procar', 'nissan-r33-jgtc'],
  'vw-scirocco-gtx': ['bmw-m1-procar', 'porsche-934-rsr'],
  liana: ['bmw-m1-procar', 'vw-scirocco-gtx'],
  'mtr-496r': ['lc-lmdh', 'bmw-m1-procar'],
  'lc-lmdh': ['mtr-496r', 'bmw-m1-procar'],
};

/**
 * The bases to try after `base`, driving the same wheels: a front-driven car the other front-driven base, a
 * four-wheel-drive one none (the R32 is the one with a centre coupling), a rear-driven one `FALLBACK_BASES`' (the M1
 * for a base without its own list)
 */
export function fallbackBases(base: VehicleModelId, traction: Traction): VehicleModelId[] {
  if (traction === 'AWD' || traction === 'AWD2') return [];
  if (traction === 'FWD') return (['liana', 'vw-scirocco-gtx'] as VehicleModelId[]).filter((b) => b !== base);
  return (FALLBACK_BASES[base] ?? ['bmw-m1-procar']).filter((b) => b !== base);
}

/** A drivable car's physics, and the bases it didn't drive on first */
export interface DrivablePhysics {
  patch: AcPhysicsPatch;
  drive: DriveCheck;
  /**
   * The bases that didn't drive, in the order tried, each with what went wrong there: those before `patch.base`, none
   * when the first drove; every base tried when none did
   */
  tried: { base: VehicleModelId; problems: string[] }[];
}

/**
 * The car's physics patch (`acPhysicsPatch`) driven (`driveCheck`), and when it doesn't drive on the base chosen for it,
 * on each of `fallbackBases` in turn: the first that drives is the car's, its `why` and `warnings` saying what went wrong
 * on the first. A base named in `opts` is the player's choice, kept whatever its drive; a car that drives on none keeps
 * its first base and its problems, for the importer to refuse. `check` is `driveCheck` but where a test stands in for it
 */
/**
 * What the drive shows that the car's own specs (ui_car.json) or its kind say it shouldn't: braking under 0.8 g, a top
 * speed under 85 % of its stated one, a 0–100 km/h over 1.5 times its stated time, an open-wheeler with little
 * downforce. Each a sentence for the player, so a car that drives far from its data is never passed off as its own
 */
export function driveWarnings(drive: DriveCheck, ui: UiCar, facts: Pick<AcCarFacts, 'clA'>, base: VehicleModelId): string[] {
  const out: string[] = [];
  if (drive.brakeStopped && drive.brakeG < 0.8) out.push(`It brakes at only ${drive.brakeG.toFixed(2)} g from ${drive.brakeFromKmh} km/h in the import's test, which is weak for any car: its brake data may not have carried over as its author meant.`);
  const top = specNumber(ui.specs.topspeed);
  if (top && top > 80 && drive.topKmh < 0.85 * top) out.push(`Its top speed in the import's test is ${Math.round(drive.topKmh)} km/h, where its specs say ${Math.round(top)} km/h.`);
  const accel = specNumber(ui.specs.acceleration);
  if (accel && accel > 1 && accel < 30 && drive.t100 > 1.5 * accel) out.push(`It takes ${drive.t100.toFixed(1)} s from 0 to 100 km/h in the import's test, where its specs say ${accel} s.`);
  if (base === 'f12026-car' && facts.clA < 1) out.push(`Its data gives it little downforce for a single-seater (CL·A ${facts.clA.toFixed(2)} m²), so it will have little grip in fast corners.`);
  return out;
}

export async function drivablePhysics(
  dir: string,
  opts: { base?: VehicleModelId; prefer?: VehicleModelId; ui?: UiCar; lap?: boolean; check?: (profile: CarSimProfile, o: { lap?: boolean }) => Promise<DriveCheck> } = {},
): Promise<DrivablePhysics> {
  const found = await drivableOn(dir, opts);
  if (!found.drive.ok) return found;
  const ui = opts.ui ?? readUiCar(dir);
  const extra = driveWarnings(found.drive, ui, acCarFacts(new ModData(dir), ui), found.patch.base);
  return extra.length ? { ...found, patch: { ...found.patch, warnings: [...found.patch.warnings, ...extra] } } : found;
}

async function drivableOn(
  dir: string,
  opts: { base?: VehicleModelId; prefer?: VehicleModelId; ui?: UiCar; lap?: boolean; check?: (profile: CarSimProfile, o: { lap?: boolean }) => Promise<DriveCheck> } = {},
): Promise<DrivablePhysics> {
  const check = opts.check ?? driveCheck;
  const ui = opts.ui ?? readUiCar(dir);
  // On each base: the car's own brake balance, moved forward where it spins the car under braking (`steadiedBrakes`)
  const attempt = async (base?: VehicleModelId): Promise<{ patch: AcPhysicsPatch; drive: DriveCheck }> => {
    const patch = acPhysicsPatch(dir, { base, ui });
    const drive = await check(patch.profile, { lap: opts.lap });
    if (drive.ok) return { patch, drive };
    if (drive.problems.some((p) => BRAKE_SPIN.test(p))) return (await steadiedBrakes(dir, patch, ui, check, opts.lap)) ?? { patch, drive };
    if (opts.lap && drive.problems.length === 1 && LAP_SLIDE.test(drive.problems[0])) return (await balancedForLap(dir, patch, drive, ui, check)) ?? { patch, drive };
    return { patch, drive };
  };
  // A base named is kept whatever its drive; one preferred (the base of the class the player asked for) is tried first,
  // then the bases it falls back to
  const tried0 = await attempt(opts.base ?? opts.prefer);
  const first = opts.prefer && !opts.base ? { ...tried0.patch, why: "the base of the class asked for" } : tried0.patch;
  const drive = tried0.drive;
  if (drive.ok || opts.base) return { patch: first, drive, tried: [] };
  const tried = [{ base: first.base, problems: drive.problems }];
  for (const base of fallbackBases(first.base, acCarFacts(new ModData(dir), ui).traction)) {
    const { patch, drive: next } = await attempt(base);
    if (next.ok) {
      const failed = tried.map((t) => `on the ${t.base} base ${t.problems.join('; ')}`).join(', and ');
      return {
        patch: {
          ...patch,
          why: `${first.why}; ${failed}, so the ${base} base`,
          warnings: [...patch.warnings, `Its physics didn't drive on the base model chosen for it (${failed}), so it uses the ${base} base instead.`],
        },
        drive: next,
        tried,
      };
    }
    tried.push({ base, problems: next.problems });
  }
  return { patch: first, drive, tried };
}

/** `driveCheck`'s problem of a car whose rear wheels lock first under braking */
const BRAKE_SPIN = /spun under braking/;
/** How far forward the import moves a brake balance that spins the car, a step at a time (share of the torque, front) */
const BIAS_STEP = 0.02;
const BIAS_MOST = 0.75;

/**
 * A car its own brake balance spins under hard braking (the rears locking first), with the balance moved forward a
 * step at a time, to 75 % front at most, until it brakes straight: the first that does, with the import's warning
 * saying what it changed; undefined when none does. The steps are driven without the lap, the one kept with it
 */
async function steadiedBrakes(
  dir: string,
  spun: AcPhysicsPatch,
  ui: UiCar | undefined,
  check: (profile: CarSimProfile, o: { lap?: boolean }) => Promise<DriveCheck>,
  lap: boolean | undefined,
): Promise<{ patch: AcPhysicsPatch; drive: DriveCheck } | undefined> {
  const own = spun.profile.config.brakes.front_bias;
  const pct = (x: number) => `${Math.round(x * 100)} %`;
  for (let share = own + BIAS_STEP; share <= BIAS_MOST + 1e-9; share += BIAS_STEP) {
    const why = `brakes.ini [DATA] FRONT_SHARE ${pct(own)}, moved to ${pct(share)} front by the import: at ${pct(own)} the rear wheels locked first and spun the car under hard braking`;
    const patch = acPhysicsPatch(dir, { base: spun.base, ui, frontBias: { share: Number(share.toFixed(3)), why } });
    const quick = await check(patch.profile, { lap: false });
    if (quick.problems.some((p) => BRAKE_SPIN.test(p))) continue;
    const drive = lap ? await check(patch.profile, { lap }) : quick;
    const warning = `Its brake balance (${pct(own)} front) locked its rear wheels first and spun it under hard braking, so the import moves it to ${pct(share)} front.`;
    return { patch: { ...patch, warnings: [...patch.warnings, warning] }, drive };
  }
  return undefined;
}

/** `driveCheck`'s problem of a car that slid round on its autopilot lap */
const LAP_SLIDE = /slid \d+ deg sideways on its autopilot lap/;

/**
 * A car that drives and stops straight but slides round on its autopilot lap, with its brake balance moved forward: tried
 * first at the most the import moves one (75 % front), as a balance that doesn't keep it straight there keeps it straight
 * nowhere, then, when that laps cleanly, from its own a step at a time to the first share that does. Kunos's 911 GT3 Cup
 * 2017 (62 % front, 38 % of its weight on the front wheels) slid 72° on the autopilot's braking into one of RISE's slow
 * corners every lap, still did at 68 %, and lapped cleanly at 74 %. Undefined when it slides at 75 % too: the importer
 * tries the next base. Only the lap shows the slide, so every share is driven with it
 */
async function balancedForLap(
  dir: string,
  slid: AcPhysicsPatch,
  drive: DriveCheck,
  ui: UiCar | undefined,
  check: (profile: CarSimProfile, o: { lap?: boolean }) => Promise<DriveCheck>,
): Promise<{ patch: AcPhysicsPatch; drive: DriveCheck } | undefined> {
  const own = slid.profile.config.brakes.front_bias;
  if (!(own < BIAS_MOST - 1e-9)) return undefined;
  const pct = (x: number) => `${Math.round(x * 100)} %`;
  const at = async (share: number) => {
    const why = `brakes.ini [DATA] FRONT_SHARE ${pct(own)}, moved to ${pct(share)} front by the import: at ${pct(own)} it slid round on its autopilot lap`;
    const patch = acPhysicsPatch(dir, { base: slid.base, ui, frontBias: { share: Number(share.toFixed(3)), why } });
    return { share, patch, drive: await check(patch.profile, { lap: true }) };
  };
  let kept = await at(BIAS_MOST);
  if (!kept.drive.ok) return undefined;
  for (let share = own + BIAS_STEP; share < BIAS_MOST - 1e-9; share += BIAS_STEP) {
    const next = await at(share);
    if (next.drive.ok) {
      kept = next;
      break;
    }
  }
  const slip = drive.lap ? `${drive.lap.maxSlipDeg.toFixed(0)}° ` : '';
  const warning = `With its own brake balance (${pct(own)} front) it slid ${slip}sideways on its test lap; at ${pct(kept.share)} front it laps cleanly, so the import moves it there.`;
  return { patch: { ...kept.patch, warnings: [...kept.patch.warnings, warning] }, drive: kept.drive };
}

// ---------------------------------------------------------------------------------------------------------------------
// Driving it
// ---------------------------------------------------------------------------------------------------------------------

export interface DriveCheck {
  ok: boolean;
  problems: string[];
  /**
   * 0–100 km/h (s), top speed (km/h) flat out, and on it the most body slip (deg), the fastest yaw (rad/s) and how far
   * it ran off its line (m: the wheel held straight, as no driver would), its tyres as the game starts the car (warm
   * off blankets for one raced on them, else at their garage temperature)
   */
  t100: number;
  /** 0–100 km/h (s) off tyre blankets, whatever the car's own way */
  t100Warm?: number;
  /** 0–100 km/h (s) on tyres at the air's temperature, from a cold garage */
  t100Cold?: number;
  topKmh: number;
  straightSlipDeg: number;
  straightYawRadS: number;
  straightDriftM: number;
  /** From `brakeFromKmh` to a stop with ABS: whether it stopped, the distance (m), mean deceleration (g) and the most body slip (deg) */
  brakeFromKmh: number;
  brakeStopped: boolean;
  brakeM: number;
  brakeG: number;
  brakeSlipDeg: number;
  /** An autopilot lap of RISE, when its files are here: the most body slip (deg) and the longest it held past 25° (s) */
  lap?: { done: boolean; lapS: number; maxSlipDeg: number; slideS?: number; beyondM: number; topKmh: number };
}

/**
 * A slide the autopilot lap fails (deg, s): body slip past 25° held for a tenth of a second together. A frame or two over
 * is no spin, the autopilot catching it at once (a Caterham R300's 28° for 0.03 s, on RISE); a car that spins holds it
 * for a quarter of a second and more
 */
const LAP_SLIDE_DEG = 25;
const LAP_SLIDE_S = 0.1;

/** Body slip past which the car has spun (deg): scripts/mods/lib/car-sanity.ts's, which the other importers drive to */
const SPIN_DEG = 20;
/**
 * The driven wheels' slip ratio the drive's pedal holds them to: a proportional-integral driver, the pedal lifting at
 * once by DRIVE_KP for each 1 of slip over it and settling by DRIVE_KI (/s). An integral driver alone (20 /s) wound
 * down to nothing on a spike of spin (a shift's clutch catching the engine) and took half a second to come back: an
 * M4 lost 0.36 s to 100 km/h on it, its wheels gripping all the while
 */
const DRIVE_SLIP = 0.1;
const DRIVE_KP = 3;
const DRIVE_KI = 10;
/**
 * The pedal a launch holds while the clutch slips in first gear on a car with a launch rpm (`ClutchData.launchRpm`), as
 * a driver's foot stays down off the line: the auto-clutch's launch window closes as the pedal lifts below 80 %, and an
 * integral pedal lifting into it shut the clutch on a bogged engine, opened it again, and wound round that for seconds
 */
const LAUNCH_PEDAL = 0.8;
/**
 * The body slip (deg) past which the launch's pedal lifts after all, the car starting to turn round: a clutch that
 * locks near the limiter (7200 rpm of 8000 on a 550 kW, 915 kg prototype mod) slips through all of first gear, and held
 * at 80 % its wheels spun five times over and turned it round. Lifting on the wheels' spin instead let the launch
 * window shut on every strong car (an M4 0.35 s slower)
 */
const LAUNCH_TURN_DEG = 2;

/** Whether the simulation still holds numbers (car-sanity.ts's guard): a broken state is a failure, never a top speed */
const finiteRun = (sim: { vxMs: number; vyMs: number; yawRateRadS: number; lateralOffsetM: number; sMeters: number }) =>
  [sim.vxMs, sim.vyMs, sim.yawRateRadS, sim.lateralOffsetM, sim.sMeters].every(Number.isFinite);

/**
 * What the profile's own numbers allow, for the limits a drive is held to: its speed at the limiter in top gear (km/h)
 * and the deceleration its brakes' torque alone gives its mass (g), road grip aside
 */
function ownLimits(profile: CarSimProfile): { gearedKmh: number; brakeTorqueG: number } {
  const c = profile.config;
  const tyre = c.tyreCompounds[c.compoundSlots.soft];
  const radius = tyre?.rear.radius ?? tyre?.front.radius ?? NaN;
  const last = c.gearbox.ratios[c.gearbox.ratios.length - 1];
  const gearedKmh = ((c.gearbox.gears.redline_rpm * Math.PI) / 30 / (last * c.gearbox.finalDrive)) * radius * 3.6;
  const brakeTorqueG = (2 * c.brakes.maxTorqueNm) / (radius * c.chassis.totalMassKg * G);
  return { gearedKmh, brakeTorqueG };
}

/**
 * The profile driven headless. The spin limit is scripts/mods/lib/car-sanity.ts's, which the other importers drive to;
 * the rest is set from the car's own numbers, as an AC car can be a kart, a veteran or a drag car. Flat out from rest,
 * launched from its launch rpm, on a flat pad with the wheel held straight until its speed stops rising (at most 4
 * minutes), its tyres as the game starts it (and 0–100 km/h again off blankets and from a cold garage), the driver's
 * pedal holding the driven wheels' spin to 10 %, as far back as 2 % throttle, as a driver of a car with no traction
 * control would (no spin: under 20 deg of body slip; a top speed of 80–450 km/h, or of 60 % of its geared top when that is
 * under 80, or up to 5 % over its geared top when that is over 450, never past 600; 0–100 km/h no quicker than 1.5 s);
 * then braked to a stop with ABS from 200 km/h or 90 % of its top speed (stopped within a minute, at 0.4 g or more on
 * average, or at 60 % of what its own brakes' torque gives its mass when that is less, under 20 deg of slip); then,
 * with `lap`, two laps of RISE on the autopilot within 15 minutes. The simulation going to NaN anywhere is a failure of
 * its own.
 */
export async function driveCheck(profile: CarSimProfile, opts: { lap?: boolean } = {}): Promise<DriveCheck> {
  const { F12026CarSim } = await import('../../src/lib/sim/f12026-car/F12026CarSim');
  const { createFlatTestTrack } = await import('../lib/flat-track');
  const DT = 1 / 120;
  const pad = createFlatTestTrack(30_000, 3000);
  const slipDeg = (sim: { vyMs: number; vxMs: number }) => (Math.abs(Math.atan2(sim.vyMs, Math.max(1, Math.abs(sim.vxMs)))) * 180) / Math.PI;
  const problems: string[] = [];

  // The driver's pedal: holding the driven wheels' spin to DRIVE_SLIP (no aid of the car's: its physics alone), down to
  // LAUNCH_PEDAL while a launch clutch slips in first gear, else to 2 %. One driver to a run: its integral is its own
  const launches = profile.config.clutch.launchRpm !== undefined;
  const driver = () => {
    let held = 1;
    return (sim: InstanceType<typeof F12026CarSim>): number => {
      const spin = Math.max(...sim.telemetry.wheelSlipRatios);
      const v = sim.vehicle;
      const floor = launches && v.gear === 1 && v.telemetry.clutchEngagement < 0.99 && slipDeg(sim) < LAUNCH_TURN_DEG ? LAUNCH_PEDAL : 0.02;
      held = Math.min(1, Math.max(floor, held + DRIVE_KI * (DRIVE_SLIP - spin) * DT));
      return Math.min(1, Math.max(floor, held + DRIVE_KP * (DRIVE_SLIP - spin)));
    };
  };
  // Off the line as a 0–100 km/h time is taken: the clutch pedal down, the engine held at the launch rpm (the clutch's
  // lock without one), the clock starting as the pedal comes up. From idle, the car's auto-clutch waited on the engine
  // to rev for 0.3–0.5 s before it moved at all
  // An electric car's motor makes its torque from standstill: no revving up. Motors on the other axle drive on the
  // throttle whatever the clutch, so the brakes hold the car while the engine revs
  const launchRpm = profile.config.clutch.launchRpm ?? profile.config.clutch.lockRpm;
  const holdBrake = profile.config.eAxle ? 1 : 0;
  const revUp = (sim: InstanceType<typeof F12026CarSim>): void => {
    if (profile.config.electricDrive?.electricOnly) return;
    let throttle = 0.3;
    let steady = 0;
    for (let t = 0; t < 5 && steady < 0.25; t += DT) {
      const rpm = sim.vehicle.telemetry.rpm;
      throttle = Math.min(1, Math.max(0, throttle + ((4 * (launchRpm - rpm)) / launchRpm) * DT));
      sim.step(DT, { throttle, clutch: 1, ...(holdBrake ? { brake: holdBrake } : {}) });
      steady = Math.abs(rpm - launchRpm) < 0.04 * launchRpm ? steady + DT : 0;
    }
  };

  // 0–100 km/h on tyres started otherwise than the game starts the car: off blankets (`true`), or at the air's
  // temperature from a cold garage (`false`), the same driver
  const t100From = (blankets: boolean): number => {
    const sim = new F12026CarSim(pad, null, profile);
    sim.assistPreset = 'pro';
    // Pro starts a car on its own TC, which the drive check runs without
    sim.setLiveTuner({ tcLevel: 0 });
    sim.vehicle.tyreBlankets = blankets;
    sim.vehicle.coldGarageStart = !blankets;
    sim.teleportToDistance(1000, 0);
    revUp(sim);
    const pedalFor = driver();
    for (let t = 0; t < 60; t += DT) {
      sim.step(DT, { throttle: pedalFor(sim) });
      if (!finiteRun(sim)) return NaN;
      if (sim.telemetry.speedKmh >= 100) return t;
    }
    return NaN;
  };
  const t100Warm = t100From(true);
  const t100Cold = t100From(false);

  // Flat out to its top speed on its tyres as the game starts it (warm off blankets for a car raced on them, else at
  // its garage's temperature: `racesOnBlankets`), the same driver
  const run = new F12026CarSim(pad, null, profile);
  run.assistPreset = 'pro';
  run.setLiveTuner({ tcLevel: 0 });
  run.teleportToDistance(1000, 0);
  revUp(run);
  const pedalFor = driver();
  let t100 = NaN;
  let top = 0;
  let straightSlip = 0;
  let straightYaw = 0;
  let drift = 0;
  let plateauV = 0;
  let plateauT = 0;
  let broke = false;
  for (let t = 0; t < 240; t += DT) {
    run.step(DT, { throttle: pedalFor(run) });
    if (!finiteRun(run)) {
      problems.push(`its simulation stopped being numbers (NaN or infinite) ${t.toFixed(2)} s into the run up the straight`);
      broke = true;
      break;
    }
    const v = run.telemetry.speedKmh;
    top = Math.max(top, v);
    if (Number.isNaN(t100) && v >= 100) t100 = t;
    if (v > 20) {
      straightSlip = Math.max(straightSlip, slipDeg(run));
      straightYaw = Math.max(straightYaw, Math.abs(run.yawRateRadS));
    }
    drift = Math.max(drift, Math.abs(run.lateralOffsetM));
    if (straightSlip > SPIN_DEG) break;
    // At its top speed: no faster by half a km/h in 8 s
    if (v > plateauV + 0.5) {
      plateauV = v;
      plateauT = t;
    } else if (t - plateauT > 8) break;
  }
  const own = ownLimits(profile);
  const from = Math.max(20, Math.min(200, Math.round(0.9 * top)));
  const stop = new F12026CarSim(pad, null, profile);
  stop.assistPreset = 'semi_pro';
  stop.teleportToDistance(1000, from / 3.6);
  const s0 = stop.sMeters;
  let tStop = 0;
  let brakeSlip = 0;
  for (; tStop < 60 && stop.telemetry.speedKmh > 1; tStop += DT) {
    stop.step(DT, { brake: 1 });
    if (!finiteRun(stop)) {
      problems.push('its simulation stopped being numbers (NaN or infinite) under braking');
      broke = true;
      break;
    }
    if (stop.telemetry.speedKmh > 10) brakeSlip = Math.max(brakeSlip, slipDeg(stop));
  }
  const brakeStopped = finiteRun(stop) && stop.telemetry.speedKmh <= 1;
  const brakeM = stop.sMeters - s0;
  const brakeG = brakeStopped ? (from / 3.6) ** 2 / (2 * Math.max(0.1, brakeM)) / G : NaN;
  const minTop = Number.isFinite(own.gearedKmh) ? Math.min(80, 0.6 * own.gearedKmh) : 80;
  const minBrakeG = Number.isFinite(own.brakeTorqueG) ? Math.min(0.4, 0.6 * own.brakeTorqueG) : 0.4;
  if (straightSlip > SPIN_DEG) problems.push(`it spun under power on a straight (${straightSlip.toFixed(1)} deg of body slip)`);
  // Past 450 km/h only as far as its gearing takes it (a drag car's), never past 600
  const maxTop = Number.isFinite(own.gearedKmh) ? Math.max(450, Math.min(600, 1.05 * own.gearedKmh)) : 450;
  if (!broke && !(top >= minTop && top <= maxTop)) problems.push(`a top speed of ${top.toFixed(0)} km/h`);
  const quickest = Math.min(...[t100, t100Warm, t100Cold].filter(Number.isFinite));
  if (quickest < 1.5) problems.push(`0–100 km/h in ${quickest.toFixed(2)} s`);
  if (!broke && !brakeStopped) problems.push(`it didn't stop from ${from} km/h within a minute of full braking`);
  else if (!broke && !(brakeG >= minBrakeG)) problems.push(`it brakes from ${from} km/h at ${brakeG.toFixed(2)} g`);
  if (brakeSlip > SPIN_DEG) problems.push(`it spun under braking (${brakeSlip.toFixed(1)} deg of body slip)`);

  const out: DriveCheck = { ok: false, problems, t100, t100Warm, t100Cold, topKmh: top, straightSlipDeg: straightSlip, straightYawRadS: straightYaw, straightDriftM: drift, brakeFromKmh: from, brakeStopped, brakeM, brakeG, brakeSlipDeg: brakeSlip };
  const rise = join(__dirname, '..', '..', 'public', 'tracks', 'rwanda_official', 'rwanda_official.glb');
  if (opts.lap && existsSync(rise)) {
    const { getActiveTrackData } = await import('../../src/lib/track-data');
    const { loadGlbGeometry } = await import('../lib/glb-geometry');
    const track = getActiveTrackData();
    const sim = new F12026CarSim(track, loadGlbGeometry(rise), profile);
    sim.resetToStartGrid(true);
    sim.aiAutopilot = true;
    sim.aiPaceScale = 1;
    const lap0 = sim.telemetry.lapCount;
    let maxSlip = 0;
    let slide = 0;
    let slideS = 0;
    let beyond = -Infinity;
    let lapBroke = false;
    for (let t = 0; t < 900 && sim.telemetry.lapCount < lap0 + 2; t += 1 / 60) {
      sim.step(1 / 60, {});
      if (!finiteRun(sim)) {
        lapBroke = true;
        break;
      }
      const slip = sim.telemetry.speedKmh > 20 ? slipDeg(sim) : 0;
      maxSlip = Math.max(maxSlip, slip);
      slide = slip > LAP_SLIDE_DEG ? slide + 1 / 60 : 0;
      slideS = Math.max(slideS, slide);
      beyond = Math.max(beyond, Math.abs(sim.lateralOffsetM) - track.getSampleAtDistance(sim.sMeters).width / 2);
    }
    const done = sim.telemetry.lapCount >= lap0 + 2;
    out.lap = { done, lapS: (sim.telemetry.lastLapTimeMs ?? 0) / 1000, maxSlipDeg: maxSlip, slideS, beyondM: Math.max(0, beyond), topKmh: sim.telemetry.allTimeTopSpeedKmh };
    if (lapBroke) problems.push('its simulation stopped being numbers (NaN or infinite) on its autopilot lap of RISE');
    else if (!done) problems.push("the autopilot didn't finish its laps of RISE within 15 minutes");
    else if (slideS >= LAP_SLIDE_S - 1e-9) problems.push(`it slid ${maxSlip.toFixed(0)} deg sideways on its autopilot lap of RISE`);
  }
  out.ok = problems.length === 0;
  return out;
}

/** The mapping as a table, for the terminal */
export function mappingTable(p: AcPhysicsPatch): string {
  const short = (v: unknown) => {
    const s = JSON.stringify(v);
    return s.length > 48 ? `${s.slice(0, 45)}…` : s;
  };
  const rows = p.mapped.map((v) => `  ${v.path.padEnd(64)} ${short(v.value).padEnd(50)} ← ${v.from}`);
  const left = p.unmapped.map((u) => `  ${u.from}: ${u.why}`);
  return [`Mapped (${p.mapped.length}):`, ...rows, '', `Not mapped (${p.unmapped.length}):`, ...left].join('\n');
}

async function main(): Promise<void> {
  const { values, positionals } = parseArgs({ allowPositionals: true, options: { base: { type: 'string' }, out: { type: 'string' }, drive: { type: 'boolean' }, lap: { type: 'boolean' } } });
  const dir = positionals[0];
  if (!dir) {
    console.error('usage: npx tsx scripts/cars/ac-physics-patch.ts <car or data folder> [--base <model>] [--out physics.json] [--drive] [--lap]');
    process.exit(1);
  }
  const p = acPhysicsPatch(dir, { base: values.base as VehicleModelId | undefined });
  console.log(`Base: ${p.base} (${p.why})\n`);
  console.log(mappingTable(p));
  if (values.out) {
    writeFileSync(values.out, `${JSON.stringify(p.file, null, 2)}\n`);
    console.log(`\nwrote ${values.out}`);
  }
  if (values.drive || values.lap) {
    const d = await driveCheck(p.profile, { lap: values.lap });
    console.log(`\nDrive: 0–100 ${d.t100.toFixed(2)} s, top ${d.topKmh.toFixed(0)} km/h, slip ${d.straightSlipDeg.toFixed(1)} deg, yaw ${d.straightYawRadS.toFixed(3)} rad/s; ${d.brakeFromKmh}→0 in ${d.brakeM.toFixed(1)} m (${d.brakeG.toFixed(2)} g)` + (d.lap ? `; RISE lap ${d.lap.lapS.toFixed(2)} s, top ${d.lap.topKmh.toFixed(0)} km/h, slip ${d.lap.maxSlipDeg.toFixed(1)} deg` : ''));
    console.log(d.ok ? 'Drives sanely.' : `Problems: ${d.problems.join('; ')}`);
  }
}

// Run as a command (its source, or its bundle in the launcher's converter), not imported: `require.main` is CommonJS's
// alone, and the converter's bundles are ES modules
if (/[\\/]ac-physics-patch\.(ts|mjs)$/.test(process.argv[1] ?? "")) {
  void main().catch((err) => {
    console.error(err instanceof Error ? err.message : err);
    process.exit(1);
  });
}
