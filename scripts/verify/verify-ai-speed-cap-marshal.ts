/**
 * Targeted speed-cap guards and rejoining marshal timeout verification:
 *   npx tsx scripts/verify/verify-ai-speed-cap-marshal.ts
 *
 * Verifies:
 *  1. `planTraffic` overtake-abort never raises `speedCap` above earlier `followCapMs` or sandwich-yield limits.
 *  2. `AiCarControl` closes the `rejoining` stuck dead-zone (1.5..20 m/s) so crawling cars set `needsMarshal = true`
 *     within the bounded timeout window while normal rejoins transition cleanly back to `racing`.
 *  3. `AiOpponentField.recoverStuckCars` executes the marshal teleport for a `rejoining` car when
 *     `ctl.needsMarshal && clearBehind(car)` is true.
 */
import { existsSync, readFileSync } from 'node:fs';
import { vehicleModelSpec } from '../../src/lib/cars/vehicle-models';
import { AiCarControl } from '../../src/lib/sim/ai-car-control';
import { AiOpponentField, aiDriversFor } from '../../src/lib/sim/ai-opponents';
import type { SimulatorCar } from '../../src/lib/sim/simulator-car';
import { TrackEnvironment } from '../../src/lib/sim/track-environment';
import { getActiveTrackData, setActiveTrack, type RawTrackJson } from '../../src/lib/track-data';

const failures: string[] = [];
const check = (name: string, ok: boolean, detail = '') => {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name.padEnd(78)} ${detail}`);
  if (!ok) failures.push(name);
};

// ---- 1. AiCarControl rejoining stuck dead-zone tests (pure unit tests, always run)
console.log('== AiCarControl rejoining marshal timeout');
{
  const at = (vxMs: number) => ({
    vxMs,
    vyMs: 0,
    yawRateRadS: 0,
    roadYawRateRadS: 0,
    headingErrRad: 0,
    lateralM: 0,
    steer: 0,
    throttle: 0,
    brake: 0,
  });
  const dt = 1 / 60;

  const enterRejoining = (): AiCarControl => {
    const ctl = new AiCarControl();
    ctl.stall();
    // Wait past MIN_STOP_S (1.2 s) with clear road behind to enter 'rejoining'
    for (let i = 0; i < 80; i++) ctl.update(dt, at(0), true);
    return ctl;
  };

  // 1a. Crawling at 3 m/s (between old 1.5 m/s threshold and 8 m/s crawl threshold) -> needsMarshal within MARSHAL_AFTER_S (9 s)
  {
    const ctl = enterRejoining();
    const entered = ctl.mode === 'rejoining';
    for (let i = 0; i < 60 * 9.5; i++) ctl.update(dt, at(3), false);
    check(
      'rejoining car crawling at 3 m/s sets needsMarshal within MARSHAL_AFTER_S',
      entered && ctl.mode === 'rejoining' && ctl.needsMarshal,
      `mode=${ctl.mode}, needsMarshal=${ctl.needsMarshal}`
    );
  }

  // 1b. Crawling at 12 m/s (above 8 m/s, below 20 m/s racing exit) -> needsMarshal within REJOIN_RAMP_S + MARSHAL_AFTER_S (14 s)
  {
    const ctl = enterRejoining();
    for (let i = 0; i < 60 * 14.5; i++) ctl.update(dt, at(12), false);
    check(
      'rejoining car crawling at 12 m/s sets needsMarshal within bounded timeout',
      ctl.mode === 'rejoining' && ctl.needsMarshal,
      `mode=${ctl.mode}, needsMarshal=${ctl.needsMarshal}`
    );
  }

  // 1c. Crawling at 19 m/s (just below 20 m/s racing exit) -> needsMarshal within 14.5 s
  {
    const ctl = enterRejoining();
    for (let i = 0; i < 60 * 14.5; i++) ctl.update(dt, at(19), false);
    check(
      'rejoining car crawling at 19 m/s sets needsMarshal within bounded timeout',
      ctl.mode === 'rejoining' && ctl.needsMarshal,
      `mode=${ctl.mode}, needsMarshal=${ctl.needsMarshal}`
    );
  }

  // 1d. Normal rejoin accelerating past 20 m/s within 6 s -> returns to racing with needsMarshal = false
  {
    const ctl = enterRejoining();
    for (let i = 0; i < 60 * 6; i++) {
      const v = Math.min(28, 2 + (i / 60) * 5);
      ctl.update(dt, at(v), false);
    }
    check(
      'normal rejoin reaching > 20 m/s returns to racing without marshal call',
      ctl.mode === 'racing' && !ctl.needsMarshal,
      `mode=${ctl.mode}, needsMarshal=${ctl.needsMarshal}`
    );
  }
}

// ---- 2. AiOpponentField planTraffic & recoverStuckCars tests
const trackId = 'rwanda_official_short';
const trackFile = `public/tracks/${trackId}/track_data.json`;
if (!existsSync(trackFile)) {
  console.log(`SKIP  ${trackFile} is not here (hosted asset)`);
} else {
  setActiveTrack(trackId, JSON.parse(readFileSync(trackFile, 'utf8')) as RawTrackJson);
  const track = getActiveTrackData(1200);

  type FieldCar = {
    id: number;
    isPlayer: boolean;
    sim: SimulatorCar;
    ai: SimulatorCar | null;
    control: AiCarControl | null;
    launched: boolean;
    retired: boolean;
    removed: boolean;
    pitRun: unknown;
    startLaneM: number | null;
    biasM: number;
    biasVelMs: number;
    clock: { distM: number; startDistM: number; lapsDone: number };
    craft: { passTargetId: number | null; passSide: number; passRetryId: number | null; passRetryAtS: number };
    stats: { stuckRecoveries: number; marshalRecoveries: number };
  };
  type FieldInner = {
    cars: FieldCar[];
    phase: string;
    raceTimeS: number;
    vsc: { _phase: string };
    rc: { predictS: number; sandwichMiddle: number; passCooldownS: number };
    planTraffic(dt: number): void;
    recoverStuckCars(dt: number): void;
  };

  const makeField = (nAi: number) => {
    const player = vehicleModelSpec('lc26').createSim(track, null);
    const field = new AiOpponentField(track, player, aiDriversFor(nAi), new TrackEnvironment(track), {
      skill: 80,
      seed: 7,
      learning: false,
      trackId,
    });
    field.startRace(true);
    const inner = field as unknown as FieldInner;
    inner.phase = 'racing';
    inner.raceTimeS = 60;
    // Disable predictive pathCheck so we isolate planTraffic's own caps cleanly
    inner.rc.predictS = 0;
    for (const c of inner.cars) {
      c.launched = true;
      c.startLaneM = null;
      c.clock.lapsDone = 1;
    }
    return inner;
  };

  const place = (car: FieldCar, s: number, v: number, lat: number) => {
    car.sim.teleportToDistance(s, v, lat);
    car.sim.lateralOffsetM = lat;
    car.clock.distM = s + track.totalLengthM;
    car.clock.startDistM = 0;
  };

  // Straight section around s = 400 m on rwanda_official_short
  const S_BASE = 400;

  console.log('\n== planTraffic overtake-abort monotonic speedCap');
  {
    // 2a. Follow cap preserved on overtake abort (under yellow/VSC noPass, close behind slower car)
    const f = makeField(2);
    const [player, ai0, ai1] = f.cars;
    // Move player far away
    place(player, S_BASE + 900, 50, 0);
    // ai1 ahead at 30 m/s, braking hard (-3.5 g) 8 m ahead (> CAR_LEN_M + 1.5 so targetLat stays null and
    // ai0 enters the overtake-abort branch). followCapMs is strictly tighter than the bare abort formula (>= 26 m/s).
    place(ai1, S_BASE + 8, 30, 0);
    ai1.sim.telemetry.longitudinalG = -3.5;
    place(ai0, S_BASE, 55, 0);
    // Force overtake-abort else branch via passCooldown on ai1
    f.rc.passCooldownS = 10;
    ai0.craft.passRetryId = ai1.id;
    ai0.craft.passRetryAtS = f.raceTimeS + 10;

    f.planTraffic(1 / 120);
    const cap = ai0.sim.aiSpeedCapMs ?? Infinity;
    // The bare abort formula would have been: 30 + Math.max(-4, (8 - followGap) * 0.5) >= 26 m/s.
    // With ai1 braking at -3.5 g (~34.3 m/s²) and 2.5 m nose-to-tail gap, followCapMs is strictly tighter (< 24 m/s).
    const abortFloor = 30 - 4;
    check(
      'overtake abort never raises speedCap above tighter followCapMs',
      cap < abortFloor - 1 && cap >= 0,
      `cap=${cap.toFixed(2)} m/s vs bare abort floor=${abortFloor.toFixed(2)} m/s`
    );
  }

  {
    // 2b. Sandwich-yield cap preserved on overtake abort
    const f = makeField(4);
    const [player, ai0, leftCar, rightCar, aheadCar] = f.cars;
    place(player, S_BASE + 900, 50, 0);
    // Flanking cars squeezing ai0 (lo > hi) moving at 22 m/s, with overlapM ~ 4 m -> sandwich cap <= 22 - 5 = 17 m/s
    place(leftCar, S_BASE + 1.5, 22, -2.0);
    place(rightCar, S_BASE + 1.5, 22, 2.0);
    // Car ahead at 35 m/s, 20 m ahead -> abort formula would give ~35 m/s, which is MUCH higher than 17 m/s!
    place(aheadCar, S_BASE + 20, 35, 0);
    place(ai0, S_BASE, 35, 0);
    // Ensure sandwich yield is active and ahead triggers abort branch (cooling down)
    f.rc.sandwichMiddle = 1;
    ai0.craft.passRetryId = aheadCar.id;
    ai0.craft.passRetryAtS = f.raceTimeS + 10;

    f.planTraffic(1 / 120);
    const cap = ai0.sim.aiSpeedCapMs ?? Infinity;
    // Sandwich-yield cap is at most 22 - 1.5 = 20.5 m/s (and ~17 m/s for full overlap)
    check(
      'overtake abort never raises speedCap above sandwich-yield cap',
      cap <= 20.5 && cap >= 0,
      `cap=${cap.toFixed(2)} m/s (sandwich cars at 22 m/s, ahead at 35 m/s)`
    );
  }

  console.log('\n== recoverStuckCars marshal dispatch in rejoining mode');
  {
    const f = makeField(2);
    const [player, ai0, approaching] = f.cars;
    place(player, S_BASE + 900, 50, 0);
    place(ai0, S_BASE, 4, 5.0);
    const ctl = ai0.control as AiCarControl;
    ctl.stall();
    for (let i = 0; i < 80; i++) ctl.update(1 / 60, { vxMs: 0, vyMs: 0, yawRateRadS: 0, roadYawRateRadS: 0, headingErrRad: 0, lateralM: 5, steer: 0, throttle: 0, brake: 0 }, true);
    for (let i = 0; i < 60 * 10; i++) ctl.update(1 / 60, { vxMs: 4, vyMs: 0, yawRateRadS: 0, roadYawRateRadS: 0, headingErrRad: 0, lateralM: 5, steer: 0, throttle: 0, brake: 0 }, false);
    const readyForMarshal = ctl.mode === 'rejoining' && ctl.needsMarshal;

    // Approaching car 30 m behind at 50 m/s -> clearBehind is false, must wait
    place(approaching, S_BASE - 30, 50, 0);
    f.recoverStuckCars(1 / 60);
    const waited = ctl.needsMarshal && ai0.stats.marshalRecoveries === 0;

    // Clear the road behind -> must execute marshal teleport even though ctl.mode === 'rejoining'
    place(approaching, S_BASE + 500, 50, 0);
    f.recoverStuckCars(1 / 60);
    const dispatched = !ctl.needsMarshal && ai0.stats.marshalRecoveries === 1 && ctl.mode === 'rejoining';
    check(
      'recoverStuckCars dispatches marshal teleport for rejoining car when clear behind',
      readyForMarshal && waited && dispatched,
      `ready=${readyForMarshal}, waited=${waited}, dispatched=${dispatched}, recoveries=${ai0.stats.marshalRecoveries}`
    );
  }
}

console.log(failures.length ? `\n${failures.length} check(s) failed: ${failures.join(', ')}` : '\nAll AI speed-cap and marshal checks passed.');
if (failures.length) process.exit(1);
