/**
 * Checks the input layer and saved settings without a browser:
 *   npx tsx scripts/verify/verify-input.ts
 */
import assert from 'node:assert/strict';
import { ScreenWakeLock, shouldHoldWakeLock, type WakeLockSentinelLike } from '../../src/lib/screen-wake-lock';
import { FlashTimer, HeadlightButton, LIGHTS_HOLD_MS, MIN_FLASH_MS } from '../../src/lib/input/headlight-button';
import {
  MFD_DIAL_ACTIONS,
  MFD_REPEAT_DELAY_MS,
  MFD_REPEAT_RATE_MS,
  MFD_HOLD_MS,
  MfdPageButton,
  MfdRepeatController,
} from '../../src/lib/input/mfd-input';
import {
  HELD_KEYS,
  heldActionsOf,
  isMetaKeyCode,
  isTextInputTarget,
  keyUpRelease,
  META_CODES,
  PhysicalKeys,
} from '../../src/lib/input/held-keys';
import {
  activePadSteerStick,
  buildKeyLookup,
  clearKey,
  clearPadButton,
  DEFAULT_KEY_BINDINGS,
  BUMPER_SHIFT_BUTTONS,
  DEFAULT_PAD_BUTTONS,
  DEFAULT_PAD_PEDAL_SOURCES,
  freePedalButtons,
  HUD_TOGGLE_EVENT,
  KEY_ACTIONS,
  keyLabel,
  padButtonLabel,
  matchPadLayout,
  matchPedalSet,
  PAD_ACTIONS,
  PAD_LAYOUT_IDS,
  PAD_LAYOUTS,
  PAD_PEDAL_SETS,
  PAD_RIGHT_STICK_BUTTON,
  PAD_THROTTLE_BUTTON,
  padSteerAxis,
  pedalSetSources,
  pedalsOffSteerStick,
  pedalOnButton,
  pedalsOnTriggers,
  pedalStickClicks,
  pressPedalText,
  rebindKey,
  rebindPadPedal,
  syncPedalsForSteerStick,
  withPedalSet,
  WHEEL_FALLBACK_BUTTONS,
  type PadPedalSources,
  rebindPadButton,
  RETIRED_GT_STYLE_BUTTONS,
} from '../../src/lib/input/bindings';
import {
  anyButtonOrHatDown,
  areBoundWheelDevicesPresent,
  autoConfigureWheel,
  buttonBindingDown,
  CAR_WHEEL_LOCK_DEG,
  carWheelLockDeg,
  clearWheelButton,
  decodeHatCardinal,
  decodeHatDirections,
  DEFAULT_WHEEL_SETTINGS,
  DeviceInputReader,
  hatAxesOf,
  isHatRestValue,
  newlyPressedButton,
  newlyPressedPadPedal,
  PAD_TRIGGER_PRESS,
  PAD_TRIGGER_RELEASE,
  padTriggerDown,
  PAD_SENSITIVITY,
  padPedals,
  PEDAL_HOLD_MS,
  pedalLockStep,
  pedalReleased,
  pedalValue,
  type PedalHold,
  rebindWheelButton,
  resetObservedHatAxesForTests,
  sameButtonBinding,
  snapshotAxes,
  snapshotButtons,
  strongestAxisChange,
  wheelSteerValue,
  isWheelId,
  browserAxesByUsage,
  DocumentedPedalBinder,
  browserSplitsHats,
  browserLaysOutPads,
  connectedPads,
  isLikelyWheel,
  withBrowserLayout,
  setSplitHatsForTests,
  splitHatAxisOf,
  hasHatSwitch,
  padHatDirections,
  type PadLike,
  WHEEL_TYPE_MIN_FORCE,
} from '../../src/lib/input/device-input';
import {
  applyFfbKnee,
  ffbCurveFromSlider,
  ffbCurveSliderValue,
  ffbKneeStart,
  FFB_KNEE_FLOOR,
  ffbStrengthFor,
  unapplyFfbKnee,
} from '../../src/lib/input/ffb-shaper';
import { wheelTypePatch } from '../../src/lib/input/wheel-setup';
import { KNOWN_DEVICES, MOZA_DEVICES, MOZA_DPAD_BUTTONS, MOZA_PADDLE_BUTTONS } from '../../src/lib/input/wheel-devices';
import {
  DIRECTION_TEST_S,
  directionTestForce,
  HID_WATCHDOG_MS,
  linkHidSink,
  applyFfbCurve,
  revLedMask,
  shapeFfbForce,
  softLockForce,
  unapplyFfbCurve,
  WheelFfbClient,
} from '../../src/lib/input/wheel-ffb';
import {
  PAIR_MESSAGE,
  WebHidFfb,
  type FfbDeps,
  type HidApiLike,
  type HidCollectionLike,
  type HidDeviceLike,
} from '../../src/lib/input/webhid-ffb';
import {
  AUTO_QUALITY_MIN_SCALES,
  DEFAULT_KEYBOARD_TUNING,
  DEFAULT_PAD_TUNING,
  DEFAULT_PLAYER_SETTINGS,
  defaultGraphicsSettings,
  FFB_POLARITY_V2_KEY,
  AUTO_QUALITY_ON_V2_KEY,
  FFB_BELT_MIN_FORCE_V1_KEY,
  HEAD_LOCKED_V1_KEY,
  KEYBOARD_FEEL_FIELDS,
  KEYBOARD_PEDAL_HELP_FIELDS,
  loadPlayerSettings,
  LIBRARY_FAVORITES_MAX,
  LIBRARY_RECENT_MAX,
  PAD_FINE_TUNING_FIELDS,
  parsePlayerSettings,
  PAUSE_KEYBOARD_FIELDS,
  PAUSE_PAD_FIELDS,
  pushLibraryRecent,
  resetKeyboardTuning,
  resetPadTuning,
  savePlayerSettings,
  SETTINGS_STORAGE_KEY,
  toggleLibraryFavorite,
  type PlayerSettings,
} from '../../src/lib/settings/player-settings';
import { RENDER_SCALE_FLOOR } from '../../src/lib/render/adaptive-quality';
import { isMousePedalMode, MouseButtons, mouseButtonUse, type MouseButtonUse } from '../../src/lib/input/mouse-buttons';
import { KEY_BRAKE_FALL_S, KEY_THROTTLE_FALL_S, rampKeyPedal } from '../../src/lib/input/keyboard-pedals';
import {
  ASSIST_PRESETS,
  ASSIST_SLIDERS,
  assistPresetDetail,
  DEFAULT_DEVICE_ASSIST_TUNING,
  DEFAULT_STEERING_ASSIST,
  deviceAssistTuning,
  matchingAssistPreset,
  sanitizeAssistTuning,
  steeringAssistSettings,
} from '../../src/lib/sim/steering-assist';
import { resetAllSettings } from '../../src/components/settings/storage';
import { ffbFineTuning, ffbStrength, touchLayout } from '../../src/components/settings/defs';
import { fingerStillOn } from '../../src/lib/input/touch-input';
import { flyingLapKeyLabel } from '../../src/lib/input/flying-lap-key';
import { neutralWords } from '../../src/lib/input/neutral-control';
import type { SettingsEnv } from '../../src/components/settings/env';
import {
  installedFrom,
  isAppleTouchAgent,
} from '../../src/lib/install-app';

let passed = 0;
function check(name: string, fn: () => void) {
  fn();
  passed++;
  console.log(`  ok  ${name}`);
}
const near = (a: number, b: number, eps = 1e-6) => assert.ok(Math.abs(a - b) < eps, `${a} ≉ ${b}`);

const pad = (id: string, mapping: string, axes: number[], pressed: number[] = [], values: Record<number, number> = {}): PadLike => ({
  id,
  index: 0,
  mapping,
  axes,
  buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: pressed.includes(i), value: values[i] ?? (pressed.includes(i) ? 1 : 0) })),
});

console.log('Keyboard bindings');

check('defaults reproduce the original layout', () => {
  const lookup = buildKeyLookup(DEFAULT_KEY_BINDINGS);
  assert.equal(lookup.get('KeyW'), 'throttle');
  assert.equal(lookup.get('ArrowLeft'), 'steerLeft');
  assert.equal(lookup.get('ShiftRight'), 'boostHold');
  assert.equal(lookup.get('Backspace'), 'restart');
});
check('taking a key from another action swaps the two', () => {
  const next = rebindKey(DEFAULT_KEY_BINDINGS, 'throttle', 0, 'KeyC'); // C was camera
  assert.equal(next.throttle[0], 'KeyC');
  assert.deepEqual(next.camera, ['KeyW']);
  assert.equal(buildKeyLookup(next).get('KeyW'), 'camera');
});
check('binding into an empty slot appends', () => {
  const next = rebindKey(DEFAULT_KEY_BINDINGS, 'camera', 1, 'KeyF');
  assert.deepEqual(next.camera, ['KeyC', 'KeyF']);
});
check('Escape and Slash are reserved', () => {
  assert.equal(rebindKey(DEFAULT_KEY_BINDINGS, 'throttle', 0, 'Escape'), DEFAULT_KEY_BINDINGS);
  assert.equal(rebindKey(DEFAULT_KEY_BINDINGS, 'throttle', 0, 'Slash'), DEFAULT_KEY_BINDINGS);
});
check('clearing a slot removes the key', () => {
  assert.deepEqual(clearKey(DEFAULT_KEY_BINDINGS, 'throttle', 1).throttle, ['KeyW']);
});
check('Half brake sits on G beside Half throttle; a save that already uses G keeps it and leaves Half brake unbound', () => {
  const lookup = buildKeyLookup(DEFAULT_KEY_BINDINGS);
  assert.equal(lookup.get('KeyF'), 'throttleHalf');
  assert.equal(lookup.get('KeyG'), 'brakeHalf');
  const { brakeHalf: _unsaved, ...older } = { ...DEFAULT_KEY_BINDINGS, camera: ['KeyC', 'KeyG'] };
  const keys = parsePlayerSettings({ keys: older }).keys;
  assert.deepEqual(keys.camera, ['KeyC', 'KeyG']);
  assert.deepEqual(keys.brakeHalf, []);
});
check('the Half brake amount defaults to 50 % and stays within 20-90 %', () => {
  assert.equal(parsePlayerSettings({}).keyboardTuning.halfBrake, 0.5);
  assert.equal(parsePlayerSettings({ keyboardTuning: { halfBrake: 0.35 } }).keyboardTuning.halfBrake, 0.35);
  assert.equal(parsePlayerSettings({ keyboardTuning: { halfBrake: 2 } }).keyboardTuning.halfBrake, 0.9);
  assert.equal(parsePlayerSettings({ keyboardTuning: { halfBrake: 0 } }).keyboardTuning.halfBrake, 0.2);
  assert.ok((KEYBOARD_FEEL_FIELDS as readonly string[]).includes('halfBrake'), 'the keyboard feel card resets it');
});
check('a pad button moves between actions', () => {
  const next = rebindPadButton(DEFAULT_PAD_BUTTONS, 'racingLine', 0); // A was gear up
  assert.equal(next.racingLine, 0);
  assert.equal(next.shiftUp, null);
});
check('a new player gets GT style; a saved map keeps its buttons, and an action it lacks takes Bumper shift\'s', () => {
  assert.equal(DEFAULT_PAD_BUTTONS, PAD_LAYOUTS.gt.buttons);
  assert.equal(DEFAULT_PLAYER_SETTINGS.padButtons, DEFAULT_PAD_BUTTONS);
  assert.deepEqual(parsePlayerSettings({}).padButtons, PAD_LAYOUTS.gt.buttons);
  // A save from before the switch: the whole Bumper shift map
  const old = { ...PAD_LAYOUTS.bumper.buttons };
  const reloaded = parsePlayerSettings(JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, padButtons: old }))).padButtons;
  assert.deepEqual(reloaded, old);
  assert.equal(matchPadLayout(reloaded), 'bumper');
  // An older save without the HUD action: Bumper shift's R3, not GT style's LB (gear down there)
  const { hud: _hud, ...noHud } = old;
  assert.equal(parsePlayerSettings({ padButtons: noHud }).padButtons.hud, PAD_LAYOUTS.bumper.buttons.hud);
  // Headlights are on L3 by default (GT7's button), can move, and survive save/load
  assert.equal(DEFAULT_PAD_BUTTONS.headlights, 10);
  const withHeadlights = rebindPadButton(DEFAULT_PAD_BUTTONS, 'headlights', 3);
  assert.equal(withHeadlights.headlights, 3);
  assert.equal(parsePlayerSettings({ padButtons: withHeadlights }).padButtons.headlights, 3);
  const withFlash = rebindPadButton(BUMPER_SHIFT_BUTTONS, 'headlightFlash', 1);
  assert.equal(parsePlayerSettings({ padButtons: withFlash }).padButtons.headlightFlash, 1);
});
check('GT style as saved before the headlights (L3 the MFD) moves on to GT style as it is now', () => {
  const { headlightFlash: _flash, ...oldGt } = RETIRED_GT_STYLE_BUTTONS;
  const saved = JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, padButtons: oldGt }));
  const reloaded = parsePlayerSettings(saved).padButtons;
  assert.deepEqual(reloaded, PAD_LAYOUTS.gt.buttons);
  assert.equal(matchPadLayout(reloaded), 'gt');
  // A player who changed one button of it keeps their own map
  const custom = parsePlayerSettings({ padButtons: { ...oldGt, racingLine: 4, hud: null } }).padButtons;
  assert.equal(custom.racingLine, 4);
  assert.equal(custom.mfd, 10);
  assert.equal(custom.headlights, null);
});
check('flash headlights: Y on the keyboard by default, beside the headlights key, and no other action shares it', () => {
  assert.deepEqual(DEFAULT_KEY_BINDINGS.headlightFlash, ['KeyY']);
  assert.deepEqual(DEFAULT_KEY_BINDINGS.headlights, ['KeyU']);
  const owners = KEY_ACTIONS.filter(({ id }) => DEFAULT_KEY_BINDINGS[id].includes('KeyY'));
  assert.deepEqual(owners.map((a) => a.id), ['headlightFlash']);
  // An older save without it gets Y unless the player put Y on something else
  assert.deepEqual(parsePlayerSettings({ keys: { ...DEFAULT_KEY_BINDINGS, headlightFlash: undefined } }).keys.headlightFlash, ['KeyY']);
  assert.deepEqual(parsePlayerSettings({ keys: { ...DEFAULT_KEY_BINDINGS, headlightFlash: undefined, racingLine: ['KeyY'] } }).keys.headlightFlash, []);
});
check('ACC-Like list key: \' by default, keyboard only, listed under Controls, a key no other action or fixed key uses', () => {
  assert.deepEqual(DEFAULT_KEY_BINDINGS.gtSimList, ['Quote']);
  assert.ok(KEY_ACTIONS.some((a) => a.id === 'gtSimList'), 'listed with the other bindings (Controls draws KEY_ACTIONS)');
  assert.ok(!PAD_ACTIONS.some((a) => (a.id as string) === 'gtSimList'), 'no pad button: every one has a job already');
  const owners = KEY_ACTIONS.filter(({ id }) => DEFAULT_KEY_BINDINGS[id].includes('Quote'));
  assert.deepEqual(owners.map((a) => a.id), ['gtSimList']);
  // Nor one of the keys the game keeps for itself (the menu, chat, view height and nudges, replay, the MFD's dials)
  const fixed = ['Escape', 'Slash', 'Minus', 'Equal', 'BracketLeft', 'BracketRight', 'PageUp', 'PageDown', 'Digit0', 'Comma', 'Tab'];
  assert.ok(!fixed.includes(DEFAULT_KEY_BINDINGS.gtSimList[0]));
  // An older save gets it unless the player already put ' on something else
  assert.deepEqual(parsePlayerSettings({ keys: { ...DEFAULT_KEY_BINDINGS, gtSimList: undefined } }).keys.gtSimList, ['Quote']);
  assert.deepEqual(parsePlayerSettings({ keys: { ...DEFAULT_KEY_BINDINGS, gtSimList: undefined, mute: ['KeyM', 'Quote'] } }).keys.gtSimList, []);
  // Rebound, it stays rebound across a save
  const moved = rebindKey(DEFAULT_KEY_BINDINGS, 'gtSimList', 0, 'F9');
  assert.deepEqual(parsePlayerSettings(JSON.parse(JSON.stringify({ keys: moved }))).keys.gtSimList, ['F9']);
  // The game loop hands the press to the HUD as its own event
  assert.equal(HUD_TOGGLE_EVENT.gtSimList, 'lc:toggle-gt-sim-list');
});
check('#171 keys held as the pause menu closes: held controls hold again, menu presses and one-shots do not', () => {
  const lookup = buildKeyLookup(DEFAULT_KEY_BINDINGS);
  const press = (code: string, mods: { repeat?: boolean; altKey?: boolean; metaKey?: boolean } = {}) => ({
    code,
    repeat: mods.repeat ?? false,
    altKey: mods.altKey ?? false,
    metaKey: mods.metaKey ?? false,
  });
  const resume = (keys: PhysicalKeys, l = lookup) => heldActionsOf(keys.restorable(l), l);

  // Throttle and steering pressed in the pause menu, before Flying lap was clicked: they drive at once
  const keys = new PhysicalKeys();
  keys.keyDown(press('KeyW'), 'menu');
  keys.keyDown(press('ArrowLeft'), 'menu');
  keys.keyDown(press('KeyW', { repeat: true }), 'menu');
  assert.deepEqual(resume(keys), { actions: ['throttle', 'steerLeft'], gearUpHeld: false });
  // One let go while the menu was open does not
  keys.keyUp('ArrowLeft');
  assert.deepEqual(resume(keys).actions, ['throttle']);
  // Held from before the pause, through it: still held
  const through = new PhysicalKeys();
  through.keyDown(press('KeyS'), 'drive');
  through.keyDown(press('Space'), 'drive');
  assert.deepEqual(resume(through).actions, ['brake', 'boostHold']);

  // One-shot keys never fire: the camera, a gear, a restart need a new press. Gear up held keeps only its hold (the
  // clutch at a manual start)
  const oneShots = new PhysicalKeys();
  for (const code of ['KeyC', 'KeyQ', 'KeyL', 'KeyR', 'KeyE']) oneShots.keyDown(press(code), 'drive');
  assert.deepEqual(resume(oneShots), { actions: [], gearUpHeld: true });

  // Enter / Space / Backspace pressed in the menu picked the item that resumed: not a driving input, even bound to
  // one, until the drive takes its repeat or it is pressed again
  const rebound = buildKeyLookup({ ...DEFAULT_KEY_BINDINGS, throttle: ['Enter'], boostHold: ['Space'], clutch: ['Backspace'] });
  const confirm = new PhysicalKeys();
  for (const code of ['Enter', 'Space', 'Backspace']) confirm.keyDown(press(code), 'menu');
  confirm.keyDown(press('Enter', { repeat: true }), 'menu');
  assert.deepEqual(resume(confirm, rebound).actions, []);
  confirm.keyDown(press('Enter', { repeat: true }), 'drive');
  assert.deepEqual(resume(confirm, rebound).actions, ['throttle']);
  confirm.keyUp('Space');
  confirm.keyDown(press('Space'), 'drive');
  assert.deepEqual(resume(confirm, rebound).actions, ['throttle', 'boostHold']);
  // ...but held from before the pause they still drive
  const heldEnter = new PhysicalKeys();
  heldEnter.keyDown(press('Enter'), 'drive');
  assert.deepEqual(resume(heldEnter, rebound).actions, ['throttle']);

  // The seat panel's own keys (arrows, Enter, R) stay the panel's; W held through it drives
  const seat = new PhysicalKeys();
  seat.keyDown(press('KeyW'), 'drive');
  seat.keyDown(press('ArrowRight'), 'seatPanel');
  assert.deepEqual(resume(seat).actions, ['throttle']);

  // A rebound key follows the bindings
  const moved = new PhysicalKeys();
  moved.keyDown(press('KeyK'), 'menu');
  assert.deepEqual(resume(moved, buildKeyLookup({ ...DEFAULT_KEY_BINDINGS, throttle: ['KeyK'], nextTrack: [] })).actions, ['throttle']);

  // Focus lost or the tab hidden: nothing is down any more
  keys.clear();
  assert.deepEqual(resume(keys).actions, []);
  // A Cmd shortcut is never noted (macOS sends no keyup for it), and letting go of Cmd forgets every key
  const cmd = new PhysicalKeys();
  cmd.keyDown(press('KeyD'), 'drive');
  cmd.keyDown(press('KeyW', { metaKey: true }), 'menu');
  assert.deepEqual(resume(cmd).actions, ['steerRight']);
  cmd.keyUp('MetaLeft');
  assert.deepEqual(resume(cmd).actions, []);
  // A key pressed with Alt is a view nudge, unless an Alt key bound to a control is down
  const alt = new PhysicalKeys();
  alt.keyDown(press('AltLeft', { altKey: true }), 'drive');
  alt.keyDown(press('ArrowUp', { altKey: true }), 'drive');
  assert.deepEqual(resume(alt).actions, []);
  assert.deepEqual(resume(alt, buildKeyLookup({ ...DEFAULT_KEY_BINDINGS, clutch: ['AltLeft'] })).actions, ['clutch', 'throttle']);
  // Every held control is one HELD_KEYS knows, and every one of them is a key action
  for (const action of Object.keys(HELD_KEYS)) assert.ok(KEY_ACTIONS.some(({ id }) => id === action), action);
});
check('Meta keyup release helpers and symmetric keyup cleanup for range sliders and focused inputs', () => {
  const lookup = buildKeyLookup(DEFAULT_KEY_BINDINGS);
  assert.ok(META_CODES.has('MetaLeft') && META_CODES.has('MetaRight'));
  assert.equal(isMetaKeyCode('MetaLeft'), true);
  assert.equal(isMetaKeyCode('MetaRight'), true);
  assert.equal(isMetaKeyCode('KeyW'), false);

  const rangeSlider = { tagName: 'INPUT', type: 'range' };
  const textInput = { tagName: 'INPUT', type: 'text' };
  const textarea = { tagName: 'TEXTAREA' };
  const select = { tagName: 'SELECT' };
  const editable = { tagName: 'DIV', isContentEditable: true };
  const canvas = { tagName: 'CANVAS', isContentEditable: false };

  // Text-input predicate: range sliders are exempt (matching onKeyDown), text controls are guarded
  assert.equal(isTextInputTarget(rangeSlider), false);
  assert.equal(isTextInputTarget(canvas), false);
  assert.equal(isTextInputTarget(null), false);
  assert.equal(isTextInputTarget(textInput), true);
  assert.equal(isTextInputTarget(textarea), true);
  assert.equal(isTextInputTarget(select), true);
  assert.equal(isTextInputTarget(editable), true);

  // Meta keyup triggers full release regardless of focused target
  for (const meta of ['MetaLeft', 'MetaRight']) {
    for (const target of [canvas, rangeSlider, textInput, textarea]) {
      assert.equal(keyUpRelease(meta, target, lookup).releaseAll, true, `${meta} releases all on ${target.tagName}`);
    }
  }

  // Held driving keys and shiftUp release unconditionally on range sliders, text inputs, and textareas
  for (const target of [canvas, rangeSlider, textInput, textarea]) {
    const throttleUp = keyUpRelease('KeyW', target, lookup);
    assert.equal(throttleUp.releaseAll, false);
    assert.equal(throttleUp.heldFlag, 'up');
    assert.equal(throttleUp.clearGearUpHeld, false);

    const shiftUp = keyUpRelease('KeyE', target, lookup);
    assert.equal(shiftUp.clearGearUpHeld, true);
    assert.equal(shiftUp.heldFlag, null);
  }

  // Camera keyup always cancels a pending hold timer, but only cycles the camera outside non-range text inputs
  for (const target of [canvas, rangeSlider]) {
    const cam = keyUpRelease('KeyC', target, lookup);
    assert.equal(cam.clearCameraHold, true);
    assert.equal(cam.allowCameraCycle, true);
  }
  for (const target of [textInput, textarea, select, editable]) {
    const cam = keyUpRelease('KeyC', target, lookup);
    assert.equal(cam.clearCameraHold, true);
    assert.equal(cam.allowCameraCycle, false);
  }
});
check('the headlight button: a tap flashes, a hold switches the lights once, nothing in the menus', () => {
  // Frames 16 ms apart; `pressed` is the rising edge the device reader gives
  const run = (heldMs: number, active = true) => {
    const button = new HeadlightButton();
    let flashFrames = 0;
    let toggles = 0;
    for (let t = 0, wasDown = false; t <= heldMs + 200; t += 16) {
      const down = t < heldMs;
      const step = button.update(down && !wasDown, down, t, active);
      if (step.flash) flashFrames++;
      if (step.toggle) toggles++;
      wasDown = down;
    }
    return { flashFrames, toggles };
  };
  const tap = run(150);
  assert.ok(tap.flashFrames > 0 && tap.toggles === 0, `a tap flashes (${JSON.stringify(tap)})`);
  const hold = run(LIGHTS_HOLD_MS + 300);
  assert.equal(hold.toggles, 1, 'a hold switches the lights once');
  assert.ok(hold.flashFrames <= Math.ceil(LIGHTS_HOLD_MS / 16) + 1, 'and the flash stops when it switches');
  assert.deepEqual(run(LIGHTS_HOLD_MS + 300, false), { flashFrames: 0, toggles: 0 }, 'in the menus it does nothing');
  // A hold interrupted by the menus starts over
  const b = new HeadlightButton();
  b.update(true, true, 0, true);
  b.update(false, true, 300, false);
  assert.equal(b.update(false, true, 600, true).toggle, false);
});
check('a flash lasts at least MIN_FLASH_MS, and as long as it is held', () => {
  const timer = new FlashTimer();
  assert.equal(timer.update(true, 0, true), true);
  assert.equal(timer.update(false, 16, true), true, 'a one-frame tap keeps flashing');
  assert.equal(timer.update(false, MIN_FLASH_MS + 1, true), false);
  assert.equal(timer.update(true, 1000, true), true);
  assert.equal(timer.update(true, 1600, true), true, 'held: still on');
  assert.equal(timer.update(false, 1616, true), false, 'released after the least length: off at once');
  assert.equal(new FlashTimer().update(true, 0, false), false, 'not driving: no flash');
});
const STICK_SOURCES: PadPedalSources = withPedalSet(DEFAULT_PAD_PEDAL_SOURCES, 'stick');
check('the picked layout is read back from the bindings and pedal sources, through a save, and lost on a rebind', () => {
  for (const id of PAD_LAYOUT_IDS) {
    const pedalSources = withPedalSet(DEFAULT_PAD_PEDAL_SOURCES, PAD_LAYOUTS[id].pedals);
    const buttons = { ...PAD_LAYOUTS[id].buttons };
    assert.equal(matchPadLayout(buttons, pedalSources), id);
    const saved = parsePlayerSettings(
      JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, padButtons: buttons, padTuning: { ...DEFAULT_PAD_TUNING, pedalSources } })),
    );
    assert.deepEqual(saved.padTuning.pedalSources, pedalSources, `${id} pedal sources after a reload`);
    assert.equal(matchPadLayout(saved.padButtons, saved.padTuning.pedalSources), id, `${id} after a reload`);
    assert.equal(matchPadLayout(rebindPadButton(buttons, 'racingLine', 4), pedalSources), null, `${id} rebound`);
    const other = withPedalSet(pedalSources, PAD_LAYOUTS[id].pedals === 'stick' ? 'triggers' : 'stick');
    assert.equal(matchPadLayout(buttons, other), null, `${id} with the other pedals`);
  }
});
check('pedal sources: sets, the buttons they take, the stick clicks under them, triggers for trigger feedback', () => {
  assert.equal(matchPedalSet(DEFAULT_PAD_PEDAL_SOURCES), 'triggers');
  assert.equal(matchPedalSet(STICK_SOURCES), 'stick');
  assert.equal(matchPedalSet({ ...STICK_SOURCES, brake: PAD_PEDAL_SETS.triggers.brake }), null, 'a mix is no set');
  assert.equal(pedalOnButton(DEFAULT_PAD_PEDAL_SOURCES, 7), 'throttle');
  assert.equal(pedalOnButton(STICK_SOURCES, 7), null);
  assert.deepEqual(pedalStickClicks(DEFAULT_PAD_PEDAL_SOURCES), []);
  assert.deepEqual(pedalStickClicks(STICK_SOURCES), [PAD_RIGHT_STICK_BUTTON]);
  assert.ok(pedalsOnTriggers(DEFAULT_PAD_PEDAL_SOURCES));
  assert.ok(!pedalsOnTriggers(STICK_SOURCES));
  assert.ok(!pedalsOnTriggers({ throttle: { kind: 'button', button: 6 }, brake: { kind: 'button', button: 7 }, clutch: null }), 'swapped is not the usual');
  assert.equal(pressPedalText(DEFAULT_PAD_PEDAL_SOURCES.throttle), 'Hold RT');
  assert.equal(pressPedalText(STICK_SOURCES.throttle), 'Push the right stick up');
});
check('trigger pedals free RT / LT; stick pedals leave the bindings as they are', () => {
  const classic = PAD_LAYOUTS.gtClassic.buttons;
  const freed = freePedalButtons(classic, DEFAULT_PAD_PEDAL_SOURCES);
  assert.equal(freed.shiftUp, null);
  assert.equal(freed.shiftDown, null);
  assert.equal(freed.boost, classic.boost);
  assert.equal(freePedalButtons(BUMPER_SHIFT_BUTTONS, DEFAULT_PAD_PEDAL_SOURCES), BUMPER_SHIFT_BUTTONS, 'nothing on the triggers: the same object');
  assert.equal(freePedalButtons(classic, STICK_SOURCES), classic);
  // A pedal on another button (a clutch on LB, say) frees that button's action too
  const lbPedal = { ...STICK_SOURCES, brake: { kind: 'button' as const, button: 4 } };
  assert.equal(freePedalButtons(PAD_LAYOUTS.gt.buttons, lbPedal).hud, null);
});
check('pedal settings: old saves keep the triggers, bad sources fall back, the dead zone is clamped', () => {
  const old = parsePlayerSettings({ padTuning: { throttleGamma: 1.5 } });
  assert.deepEqual(old.padTuning.pedalSources, DEFAULT_PAD_PEDAL_SOURCES);
  assert.equal(old.padTuning.stickPedalDeadzone, DEFAULT_PAD_TUNING.stickPedalDeadzone);
  assert.equal(old.padTuning.throttleGamma, 1.5);
  assert.deepEqual(parsePlayerSettings({ padSensitivity: 'sharp' }).padTuning.pedalSources, DEFAULT_PAD_PEDAL_SOURCES, 'a save from before padTuning');
  const broken = parsePlayerSettings({
    padTuning: { pedalSources: { throttle: { kind: 'axis', axis: 3, sign: 2 }, brake: null }, stickPedalDeadzone: 5 },
  }).padTuning;
  assert.deepEqual(broken.pedalSources, DEFAULT_PAD_PEDAL_SOURCES, 'a bad sign, and a throttle / brake saved off the pad');
  assert.equal(broken.stickPedalDeadzone, 0.3);
  const mixed = parsePlayerSettings({ padTuning: { pedalSources: { throttle: STICK_SOURCES.throttle } } }).padTuning.pedalSources;
  assert.deepEqual(mixed, { throttle: STICK_SOURCES.throttle, brake: DEFAULT_PAD_PEDAL_SOURCES.brake, clutch: null }, 'each pedal on its own');
});

console.log('Wheel and pedals');
check('soft lock: 900° wheel turned 180° is full lock on a 360° car', () => {
  const binding = { center: 0, invert: false };
  near(wheelSteerValue(180 / 450, binding, 900), 1);
  near(wheelSteerValue(90 / 450, binding, 900), 0.5);
  near(wheelSteerValue(1, binding, 900), 1); // clamped past the car's lock
  near(wheelSteerValue(-0.5, binding, CAR_WHEEL_LOCK_DEG), -0.5);
});
check('steering inversion and off-centre calibration', () => {
  near(wheelSteerValue(0.3, { center: 0.1, invert: true }, 360), -0.2);
});
check('dead zone rescales the rest of the travel', () => {
  near(wheelSteerValue(0.01, { center: 0, invert: false }, 360, 0.02), 0);
  near(wheelSteerValue(1, { center: 0, invert: false }, 360, 0.02), 1);
});
check('pedals: normal, inverted and combined-axis', () => {
  near(pedalValue(1, { idle: -1, full: 1 }), 1);
  near(pedalValue(-1, { idle: -1, full: 1 }), 0);
  near(pedalValue(-1, { idle: 1, full: -1 }), 1); // inverted
  near(pedalValue(0.5, { idle: 0, full: -1 }), 0); // combined axis: the other pedal's half reads 0
  near(pedalValue(-1, { idle: 0, full: -1 }), 1);
  assert.ok(pedalValue(0.5, { idle: 0, full: 1 }, 2) < pedalValue(0.5, { idle: 0, full: 1 }, 1)); // gamma
});

console.log('Device reader');
check('standard controller: stick to the assist, triggers, A boost, edges', () => {
  const reader = new DeviceInputReader();
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS };
  const f1 = reader.read([pad('Xbox', 'standard', [0.4, 0], [0, 5], { 7: 0.8, 6: 0.1 })], settings, 1 / 60);
  assert.equal(f1.source, 'controller');
  near(f1.padSteer!, 0.4);
  near(f1.throttle, 0.8);
  assert.ok(f1.boostHeld);
  assert.ok(f1.pressed.has('shiftUp'));
  const f2 = reader.read([pad('Xbox', 'standard', [0, 0], [0, 5])], settings, 1 / 60);
  assert.ok(!f2.pressed.has('shiftUp'), 'a held button fires once');
});
check('controller button bound to headlights emits headlights on rising edge only', () => {
  const reader = new DeviceInputReader();
  const padButtons = rebindPadButton(DEFAULT_PAD_BUTTONS, 'headlights', 3);
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons };
  const press1 = reader.read([pad('Xbox', 'standard', [0, 0], [3])], settings, 1 / 60);
  assert.ok(press1.pressed.has('headlights'), 'first press triggers headlights');
  const held = reader.read([pad('Xbox', 'standard', [0, 0], [3])], settings, 1 / 60);
  assert.ok(!held.pressed.has('headlights'), 'holding headlights button does not re-trigger');
  reader.read([pad('Xbox', 'standard', [0, 0], [])], settings, 1 / 60);
  const press2 = reader.read([pad('Xbox', 'standard', [0, 0], [3])], settings, 1 / 60);
  assert.ok(press2.pressed.has('headlights'), 'second press triggers headlights again');
});
check('a wheel not set up yet shifts on its paddles under the GT style default; a pad on A', () => {
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PLAYER_SETTINGS.padButtons };
  const wheel = new DeviceInputReader().read([pad('G920 Driving Force Racing Wheel', 'standard', [0], [5])], settings, 1 / 60);
  assert.ok(wheel.pressed.has('shiftUp'), 'right paddle');
  assert.ok(!wheel.pressed.has('camera'));
  const pad1 = new DeviceInputReader().read([pad('Xbox', 'standard', [0, 0], [0])], settings, 1 / 60);
  assert.ok(pad1.pressed.has('shiftUp'), 'A');
});
check('a wheel read as a controller presses the flying-lap button bound to it, on its own bindings or the controller\'s', () => {
  const G920 = 'G920 Driving Force Racing Wheel';
  const press = (settings: { wheel: typeof DEFAULT_WHEEL_SETTINGS; padButtons: typeof DEFAULT_PLAYER_SETTINGS.padButtons }) =>
    new DeviceInputReader().read([pad(G920, 'standard', [0], [9])], settings, 1 / 60).pressed.has('flyingLap');
  assert.ok(!press({ wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PLAYER_SETTINGS.padButtons }), 'nothing bound: no flying lap');
  const own = { ...DEFAULT_WHEEL_SETTINGS, buttons: { ...DEFAULT_WHEEL_SETTINGS.buttons, flyingLap: { padId: G920, button: 9 } } };
  assert.ok(press({ wheel: own, padButtons: DEFAULT_PLAYER_SETTINGS.padButtons }), 'the wheel\'s own binding');
  assert.ok(press({ wheel: DEFAULT_WHEEL_SETTINGS, padButtons: rebindPadButton(DEFAULT_PLAYER_SETTINGS.padButtons, 'flyingLap', 9) }), 'the controller binding');
  // Every other action still keeps to the wheel's fallback buttons: a controller binding of the same button does nothing
  const mfd = new DeviceInputReader().read([pad(G920, 'standard', [0], [13])], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: rebindPadButton(DEFAULT_PLAYER_SETTINGS.padButtons, 'headlights', 13) }, 1 / 60);
  assert.ok(!mfd.pressed.has('headlights'), 'fallback map for the rest');
});
check('the flying-lap key shows as its cap on the device driven, the keyboard\'s by default', () => {
  const s = DEFAULT_PLAYER_SETTINGS;
  assert.equal(flyingLapKeyLabel(s), keyLabel(s.keys.flyingLap[0]));
  assert.equal(flyingLapKeyLabel({ ...s, keys: { ...s.keys, flyingLap: [] } }), null);
  assert.equal(flyingLapKeyLabel({ ...s, device: 'controller', padButtons: rebindPadButton(s.padButtons, 'flyingLap', 8) }), padButtonLabel(8));
  // A controller with nothing bound to it falls back to the keyboard's key
  assert.equal(flyingLapKeyLabel({ ...s, device: 'controller' }), keyLabel(s.keys.flyingLap[0]));
  // A wheel's own binding by its kind: a button, a D-pad direction, an axis (never the keyboard's key or "Button -1")
  const onWheel = (flyingLap: (typeof s.wheel.buttons)['flyingLap']) =>
    flyingLapKeyLabel({ ...s, device: 'wheel', wheel: { ...s.wheel, buttons: { ...s.wheel.buttons, flyingLap } } });
  const words = neutralWords();
  const button = { padId: 'G29', button: 9 };
  const hat = { padId: 'G29', button: -1, hat: { axis: 9, dir: 'up' as const } };
  const axis = { padId: 'G29', button: -1, axisPress: { axis: 5, value: -1, rest: 0 } };
  assert.equal(onWheel(button), words.wheelButton(button));
  assert.equal(onWheel(hat), words.wheelButton(hat));
  assert.notEqual(onWheel(hat), keyLabel(s.keys.flyingLap[0]));
  assert.equal(onWheel(axis), words.wheelButton(axis));
  assert.ok(!onWheel(axis)?.includes('-1'), String(onWheel(axis)));
});
check('stick pedals: right stick up throttle, down brake, dead zone at rest, full a little before the stop', () => {
  const stick = { pedalSources: STICK_SOURCES, stickPedalDeadzone: 0.1 };
  const at = (y: number) => padPedals(pad('Xbox', 'standard', [0, 0, 0, y], [], { 7: 0.9, 6: 0.9 }), stick);
  assert.deepEqual(at(0.08), { throttle: 0, brake: 0, clutch: 0 }, 'resting drift');
  assert.deepEqual(at(-0.08), { throttle: 0, brake: 0, clutch: 0 });
  near(at(-1).throttle, 1);
  near(at(-0.96).throttle, 1, 1e-9);
  near(at(-0.525).throttle, 0.5);
  assert.equal(at(-0.6).brake, 0, 'never both');
  near(at(1).brake, 1);
  assert.equal(at(1).throttle, 0);
  assert.equal(padPedals(pad('Xbox', 'standard', [0, 0], [], { 7: 0.9 }), stick).throttle, 0, 'a pad without axis 3');
  // Without stick pedals the triggers, whatever the stick does
  const triggers = padPedals(pad('Xbox', 'standard', [0, 0, 0, -1], [], { 7: 0.4, 6: 0.2 }), undefined);
  near(triggers.throttle, 0.4);
  near(triggers.brake, 0.2);
  // Each pedal reads its own source: the brake on the left stick's down half, the throttle still on RT
  const mixed = { pedalSources: { ...DEFAULT_PAD_PEDAL_SOURCES, brake: { kind: 'axis' as const, axis: 1, sign: 1 as const } }, stickPedalDeadzone: 0.1 };
  const m = padPedals(pad('Xbox', 'standard', [0, 1, 0, 0], [], { 7: 0.4, 6: 0.9 }), mixed);
  near(m.throttle, 0.4);
  near(m.brake, 1);
});
check('steer with (#342): the left stick unless the right is chosen; the rest of the frame as it was', () => {
  const axes = [0.31, -0.42, -0.77, 0.58];
  const settings = (padTuning?: Parameters<DeviceInputReader['read']>[1]['padTuning']) => ({ wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PAD_BUTTONS, padTuning });
  const tuning = (steerStick?: 'left' | 'right') => ({ pedalSources: DEFAULT_PAD_PEDAL_SOURCES, stickPedalDeadzone: 0.1, ...(steerStick ? { steerStick } : {}) });
  const frame = (p: PadLike, padTuning: ReturnType<typeof tuning> | undefined, gyro?: (id: string) => number | undefined, tilt?: () => number | undefined) => {
    const f = new DeviceInputReader().read([p], settings(padTuning), 1 / 60, undefined, gyro, tilt);
    return { ...f, pressed: [...f.pressed], held: [...(f.held ?? [])] };
  };
  const xbox = pad('Xbox Wireless Controller', 'standard', axes, [0, 5], { 7: 0.3, 6: 0.2 });
  // The default reads exactly as before: no setting, or left, is the left stick's x
  assert.deepEqual(frame(xbox, tuning('left')), frame(xbox, tuning()), 'left = no setting');
  assert.deepEqual(frame(xbox, tuning()), frame(xbox, undefined), 'no tuning at all');
  assert.equal(frame(xbox, tuning()).padSteer, 0.31);
  assert.equal(padSteerAxis(undefined), 0);
  assert.equal(padSteerAxis('left'), 0);
  // Right: the right stick's x; pedals and buttons unchanged
  const right = frame(xbox, tuning('right'));
  assert.equal(right.padSteer, -0.77);
  assert.equal(padSteerAxis('right'), 2);
  assert.deepEqual({ ...right, padSteer: 0.31 }, frame(xbox, tuning()), 'only the steering moves');
  // A non-standard device (often an uncalibrated wheel) still steers on axis 0
  const legacy = pad('Some Wheel', '', axes);
  assert.deepEqual(frame(legacy, tuning('right')), frame(legacy, tuning()));
  // Phone tilt steers instead of either stick, as before
  const tilted = frame(xbox, tuning('right'), undefined, () => 0.12);
  assert.equal(tilted.analogSteer, 0.12);
  assert.equal(tilted.padSteer, undefined);
  // Gyro steering still adds to the stick that steers
  const ds = pad('DualSense Wireless Controller (STANDARD GAMEPAD Vendor: 054c Product: 0ce6)', 'standard', axes);
  const gyro = frame(ds, tuning('right'), () => 0.2);
  assert.equal(gyro.gyroSteer, 0.2);
  assert.equal(gyro.padSteer, -0.77);
});
check('steer with the right stick: the stick pedals go to the left stick, and back', () => {
  const leftStick = { throttle: { kind: 'axis' as const, axis: 1, sign: -1 as const }, brake: { kind: 'axis' as const, axis: 1, sign: 1 as const } };
  assert.deepEqual(pedalSetSources('stick'), PAD_PEDAL_SETS.stick, 'the right stick by default');
  assert.deepEqual(pedalSetSources('stick', 'right'), leftStick);
  assert.deepEqual(pedalSetSources('triggers', 'right'), PAD_PEDAL_SETS.triggers, 'the triggers stay');
  const moved = pedalsOffSteerStick(STICK_SOURCES, 'right');
  assert.deepEqual({ throttle: moved.throttle, brake: moved.brake }, leftStick);
  assert.equal(matchPedalSet(moved, 'right'), 'stick', 'still the stick pedals');
  assert.equal(matchPedalSet(STICK_SOURCES, 'right'), null, 'the right stick can\'t be the pedals while it steers');
  assert.deepEqual(withPedalSet(DEFAULT_PAD_PEDAL_SOURCES, 'stick', 'right'), moved);
  assert.deepEqual(pedalsOffSteerStick(moved, 'left'), STICK_SOURCES, 'back on the right stick with the left steering');
  assert.equal(pedalsOffSteerStick(DEFAULT_PAD_PEDAL_SOURCES, 'right'), DEFAULT_PAD_PEDAL_SOURCES, 'trigger pedals untouched');
  const stickLayout = PAD_LAYOUT_IDS.find((id) => PAD_LAYOUTS[id].pedals === 'stick')!;
  assert.equal(matchPadLayout(PAD_LAYOUTS[stickLayout].buttons, moved, 'right'), stickLayout, 'its layout still reads as itself');
  // Read from the left stick's vertical axis, the right stick's free for steering
  const p = padPedals(pad('Xbox', 'standard', [0, -1, 0.9, 1]), { pedalSources: moved, stickPedalDeadzone: 0.1 });
  near(p.throttle, 1);
  assert.equal(p.brake, 0);
  // Saves: left by default, a bad value is left, and right never keeps a pedal on the right stick
  assert.equal(parsePlayerSettings({}).padTuning.steerStick, 'left');
  assert.equal(parsePlayerSettings({ padTuning: { steerStick: 'up' } }).padTuning.steerStick, 'left');
  assert.deepEqual(parsePlayerSettings({ padTuning: { pedalSources: STICK_SOURCES } }).padTuning.pedalSources, STICK_SOURCES, 'left keeps them');
  // With the left stick steering a save loads as it was, even a pedal on the left stick (a custom brake there)
  const leftBrake = { ...DEFAULT_PAD_PEDAL_SOURCES, brake: { kind: 'axis' as const, axis: 1, sign: 1 as const } };
  assert.deepEqual(parsePlayerSettings({ padTuning: { pedalSources: leftBrake } }).padTuning.pedalSources, leftBrake, 'left-steering saves are untouched');
  assert.deepEqual(parsePlayerSettings({ padTuning: { steerStick: 'left', pedalSources: moved } }).padTuning.pedalSources, moved);
  // A clutch the move would put on the throttle's source is dropped, as any clutch on a pedal's own source is
  const clutchClash = { ...STICK_SOURCES, clutch: { kind: 'axis' as const, axis: 1, sign: -1 as const } };
  const clashed = parsePlayerSettings({ padTuning: { steerStick: 'right', pedalSources: clutchClash } }).padTuning.pedalSources;
  assert.equal(clashed.clutch, null, 'no clutch on the moved throttle');
  assert.deepEqual(clashed.throttle, moved.throttle);
  const saved = parsePlayerSettings({ padTuning: { steerStick: 'right', pedalSources: STICK_SOURCES } }).padTuning;
  assert.equal(saved.steerStick, 'right');
  assert.deepEqual(saved.pedalSources, moved);
});
check('split-stick pedals with tilt steering survive save/load and settings changes; stick steering (gyro too) still moves them', () => {
  const splitDown: PadPedalSources = {
    throttle: { kind: 'axis', axis: 3, sign: -1 },
    brake: { kind: 'axis', axis: 1, sign: 1 },
    clutch: null,
  };
  const splitBothUp: PadPedalSources = {
    throttle: { kind: 'axis', axis: 3, sign: -1 },
    brake: { kind: 'axis', axis: 1, sign: -1 },
    clutch: null,
  };
  assert.equal(activePadSteerStick('left', { phoneTilt: true }), null);
  assert.equal(activePadSteerStick('right', { phoneTilt: true }), null);
  assert.equal(activePadSteerStick('left', { phoneTilt: false }), 'left');
  assert.equal(activePadSteerStick('right', { phoneTilt: false }), 'right');
  assert.equal(activePadSteerStick(undefined), 'left');

  // Phone tilt on: split-stick pedals survive a save/load round trip regardless of steerStick
  for (const steerStick of ['left', 'right'] as const) {
    const raw = JSON.parse(
      JSON.stringify({
        ...DEFAULT_PLAYER_SETTINGS,
        padTuning: { ...DEFAULT_PAD_TUNING, phoneTilt: true, steerStick, pedalSources: splitDown },
      }),
    );
    const loaded = parsePlayerSettings(raw);
    assert.equal(loaded.padTuning.phoneTilt, true);
    assert.equal(loaded.padTuning.steerStick, steerStick);
    assert.deepEqual(loaded.padTuning.pedalSources, splitDown, `phoneTilt + ${steerStick} keeps split sticks`);
    assert.equal(
      syncPedalsForSteerStick(splitDown, steerStick, { phoneTilt: true }),
      splitDown,
      `switching steerStick to ${steerStick} under phoneTilt leaves pedals untouched`,
    );
  }

  // Gyro steering adds to the steering stick (combineStickAndGyro), so it doesn't free it: a pedal there still moves off
  const gyroRaw = JSON.parse(
    JSON.stringify({
      ...DEFAULT_PLAYER_SETTINGS,
      dualSense: { ...DEFAULT_PLAYER_SETTINGS.dualSense, gyroSteer: true },
      padTuning: { ...DEFAULT_PAD_TUNING, steerStick: 'right', pedalSources: splitDown },
    }),
  );
  const gyroLoaded = parsePlayerSettings(gyroRaw);
  assert.ok(
    !Object.values(gyroLoaded.padTuning.pedalSources).some((src) => src?.kind === 'axis' && (src.axis === 2 || src.axis === 3)),
    'gyro steering with the right stick steering keeps no pedal on the right stick',
  );

  // Reading split-stick pedals drives throttle from right stick and brake from left stick
  const reader = new DeviceInputReader();
  const splitSettings = {
    wheel: DEFAULT_WHEEL_SETTINGS,
    padButtons: DEFAULT_PAD_BUTTONS,
    padTuning: { pedalSources: splitDown, stickPedalDeadzone: 0.1, steerStick: 'left' as const },
  };
  const f = reader.read([pad('Razer Kishi V3', 'standard', [0.8, 1, 0, -1])], splitSettings, 1 / 60, undefined, undefined, () => 0.25);
  near(f.analogSteer!, 0.25);
  assert.equal(f.padSteer, undefined);
  near(f.throttle, 1);
  near(f.brake, 1);

  // With stick steering active (no tilt), moving to left-stick steering still moves left-stick brake off the left stick
  const movedLeft = syncPedalsForSteerStick(splitDown, 'left', { phoneTilt: false });
  assert.deepEqual(movedLeft, STICK_SOURCES, 'left-stick steering moves left-stick brake onto right stick down');
  // When both throttle and brake were pushed up on their own sticks, moving brake off left stick flips its sign so they never collide
  const movedNoClash = syncPedalsForSteerStick(splitBothUp, 'left', { phoneTilt: false });
  assert.deepEqual(movedNoClash, STICK_SOURCES, 'no collision onto throttle half-axis');
});
check('rebindPadPedal & newlyPressedPadPedal: separate throttle/brake mapping, stick protection, swaps and capture', () => {
  const rightUp = { kind: 'axis' as const, axis: 3, sign: -1 as const };
  const leftDown = { kind: 'axis' as const, axis: 1, sign: 1 as const };
  const lb = { kind: 'button' as const, button: 4 };

  // With phone tilt (steerStick null), either stick can be bound separately
  const r1 = rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'throttle', rightUp, null);
  assert.equal(r1.kind, 'bound');
  const r2 = rebindPadPedal(r1.pedalSources, r1.padButtons, 'brake', leftDown, null);
  assert.equal(r2.kind, 'bound');
  assert.deepEqual(r2.pedalSources, { throttle: rightUp, brake: leftDown, clutch: null });

  // With a stick steering, binding a pedal onto that stick is refused
  assert.deepEqual(rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'brake', leftDown, 'left'), { kind: 'steerStick', stick: 'left' });
  assert.deepEqual(rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'throttle', rightUp, 'right'), { kind: 'steerStick', stick: 'right' });
  // Binding onto the non-steering stick is allowed
  assert.equal(rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'throttle', rightUp, 'left').kind, 'bound');

  // Binding throttle to brake's source swaps them; binding clutch to throttle is refused; binding brake to clutch clears clutch
  const swapped = rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'throttle', DEFAULT_PAD_PEDAL_SOURCES.brake!, 'left');
  assert.equal(swapped.kind, 'bound');
  assert.deepEqual(swapped.pedalSources.throttle, DEFAULT_PAD_PEDAL_SOURCES.brake);
  assert.deepEqual(swapped.pedalSources.brake, DEFAULT_PAD_PEDAL_SOURCES.throttle);
  assert.deepEqual(rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'clutch', DEFAULT_PAD_PEDAL_SOURCES.throttle!, 'left'), {
    kind: 'pedal',
    pedal: 'throttle',
  });
  const withClutch = rebindPadPedal(DEFAULT_PAD_PEDAL_SOURCES, DEFAULT_PAD_BUTTONS, 'clutch', lb, 'left');
  assert.equal(withClutch.kind, 'bound');
  assert.equal(withClutch.padButtons.hud, null, 'LB freed from HUD');
  const tookClutch = rebindPadPedal(withClutch.pedalSources, withClutch.padButtons, 'brake', lb, 'left');
  assert.equal(tookClutch.kind, 'bound');
  assert.equal(tookClutch.pedalSources.clutch, null, 'clutch cleared when brake took LB');

  // Capture helper: detects stick pushes (picking dominant axis) and buttons, ignores drift and already-held axes
  const restPad = pad('Kishi', 'standard', [0.05, -0.04, 0.02, 0.03]);
  const base = snapshotButtons([restPad]);
  assert.equal(newlyPressedPadPedal(base, base, [pad('Kishi', 'standard', [0.2, -0.3, 0.1, 0.2])]), null, 'small deflection ignored');
  assert.deepEqual(
    newlyPressedPadPedal(base, base, [pad('Kishi', 'standard', [0.05, -0.04, 0.15, -0.78])]),
    rightUp,
    'captures right stick up',
  );
  assert.deepEqual(
    newlyPressedPadPedal(base, base, [pad('Kishi', 'standard', [0.1, 0.82, 0, 0])]),
    leftDown,
    'captures left stick down',
  );
  const heldPrev = snapshotButtons([pad('Kishi', 'standard', [0, 0.85, 0, 0])]);
  assert.equal(newlyPressedPadPedal(base, heldPrev, [pad('Kishi', 'standard', [0, 0.9, 0, 0])]), null, 'already-held stick does not re-fire');
  assert.deepEqual(
    newlyPressedPadPedal(base, base, [pad('Kishi', 'standard', [0, 0, 0, 0], [7])]),
    { kind: 'button', button: 7 },
    'captures button / trigger press',
  );
});
const LB_CLUTCH: PadPedalSources = { ...DEFAULT_PAD_PEDAL_SOURCES, clutch: { kind: 'button', button: 4 } };
check('clutch on a controller: none by default, its own button when given one, kept by a layout, never on a pedal', () => {
  assert.equal(DEFAULT_PAD_PEDAL_SOURCES.clutch, null);
  assert.equal(padPedals(pad('Xbox', 'standard', [0, 0, 0, 0], [4], { 7: 0.5 }), undefined).clutch, 0, 'no source reads 0');
  near(padPedals(pad('Xbox', 'standard', [0, 0, 0, 0], [4]), { pedalSources: LB_CLUTCH, stickPedalDeadzone: 0.1 }).clutch, 1);
  assert.equal(pedalOnButton(LB_CLUTCH, 4), 'clutch');
  const picked = withPedalSet(LB_CLUTCH, 'stick');
  assert.deepEqual(picked.clutch, LB_CLUTCH.clutch, 'a pedal set leaves the clutch where it is');
  assert.equal(matchPedalSet(picked), 'stick', 'the clutch is not part of a set');
  assert.equal(freePedalButtons(BUMPER_SHIFT_BUTTONS, LB_CLUTCH).shiftDown, null, 'LB lets go of gear down');
  // Saves: an old one has no clutch, one on the throttle's own trigger is dropped, one on a button of its own stays
  assert.equal(parsePlayerSettings({ padTuning: {} }).padTuning.pedalSources.clutch, null);
  const onRt = parsePlayerSettings({ padTuning: { pedalSources: { clutch: { kind: 'button', button: 7 } } } });
  assert.equal(onRt.padTuning.pedalSources.clutch, null, 'on RT, the throttle');
  const onLb = parsePlayerSettings({ padTuning: { pedalSources: { clutch: { kind: 'button', button: 4 } } } });
  assert.deepEqual(onLb.padTuning.pedalSources.clutch, { kind: 'button', button: 4 });
  // The keyboard's clutch has no key until the player gives it one
  assert.deepEqual(DEFAULT_KEY_BINDINGS.clutch, []);
  assert.equal(buildKeyLookup(rebindKey(DEFAULT_KEY_BINDINGS, 'clutch', 0, 'KeyZ')).get('KeyZ'), 'clutch');
});
check('neutral: N on the keyboard, no button of its own on a pad, gear up + gear down together on a pad and a wheel', () => {
  assert.deepEqual(DEFAULT_KEY_BINDINGS.neutral, ['KeyN']);
  assert.equal(buildKeyLookup(DEFAULT_KEY_BINDINGS).get('KeyN'), 'neutral');
  assert.equal(BUMPER_SHIFT_BUTTONS.neutral, null);
  for (const id of PAD_LAYOUT_IDS) assert.equal(PAD_LAYOUTS[id].buttons.neutral, null, `${id} leaves neutral to the paddles`);
  // A save from before neutral still reads as its layout
  const { neutral: _n, ...oldDefault } = BUMPER_SHIFT_BUTTONS;
  const old = parsePlayerSettings({ padButtons: oldDefault });
  assert.equal(old.padButtons.neutral, null);
  assert.equal(matchPadLayout(old.padButtons, old.padTuning.pedalSources), 'bumper');
  // LB then RB on a pad: gear down, then neutral as RB joins it, once
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS };
  const r = new DeviceInputReader();
  const f1 = r.read([pad('Xbox', 'standard', [0, 0], [4])], settings, 1 / 60);
  assert.ok(f1.pressed.has('shiftDown') && !f1.pressed.has('neutral'));
  const f2 = r.read([pad('Xbox', 'standard', [0, 0], [4, 5])], settings, 1 / 60);
  assert.ok(f2.pressed.has('neutral'), 'the second paddle down');
  const f3 = r.read([pad('Xbox', 'standard', [0, 0], [4, 5])], settings, 1 / 60);
  assert.ok(!f3.pressed.has('neutral'), 'held, it fires once');
  // Both in one frame: both shifts and neutral (the car lets neutral win)
  const f4 = new DeviceInputReader().read([pad('Xbox', 'standard', [0, 0], [4, 5])], settings, 1 / 60);
  assert.ok(f4.pressed.has('neutral') && f4.pressed.has('shiftUp') && f4.pressed.has('shiftDown'));
  // A wheel's paddles, with its own neutral button too
  const wheel = {
    ...DEFAULT_WHEEL_SETTINGS,
    steer: { padId: 'G29', axis: 0, center: 0, invert: false },
    buttons: { ...DEFAULT_WHEEL_SETTINGS.buttons, shiftUp: { padId: 'G29', button: 4 }, shiftDown: { padId: 'G29', button: 5 }, neutral: { padId: 'G29', button: 9 } },
  };
  const w = new DeviceInputReader();
  w.read([pad('G29', '', [0])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.ok(w.read([pad('G29', '', [0], [4, 5])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60).pressed.has('neutral'), 'both paddles');
  w.read([pad('G29', '', [0])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.ok(w.read([pad('G29', '', [0], [9])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60).pressed.has('neutral'), 'its N button');
});
check('clutch in the device frame: the controller button, the calibrated clutch of a wheel pedal set, 0 with none', () => {
  const padSettings = {
    wheel: DEFAULT_WHEEL_SETTINGS,
    padButtons: freePedalButtons(BUMPER_SHIFT_BUTTONS, LB_CLUTCH),
    padTuning: { pedalSources: LB_CLUTCH, stickPedalDeadzone: 0.1 },
  };
  const f = new DeviceInputReader().read([pad('Xbox', 'standard', [0, 0], [4])], padSettings, 1 / 60);
  near(f.clutch, 1);
  assert.ok(!f.pressed.has('shiftDown'), 'the clutch button shifts nothing');
  const plain = new DeviceInputReader().read([pad('Xbox', 'standard', [0, 0], [4])], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.equal(plain.clutch, 0);
  // A clutch pedal on axis 3 of a separate pedal set, idle at 1 and fully pressed at −1, half way down
  const wheel = {
    ...DEFAULT_WHEEL_SETTINGS,
    steer: { padId: 'G29', axis: 0, center: 0, invert: false },
    clutch: { padId: 'Pedals', axis: 3, idle: 1, full: -1 },
  };
  const reader = new DeviceInputReader();
  const w = reader.read([pad('G29', '', [0]), pad('Pedals', '', [0, 0, 0, 0])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.equal(w.source, 'wheel');
  near(w.clutch, (0.5 - 0.02) / 0.98);
  // The pedal set unplugged mid-drive: the wheel is lost, as with the throttle's or the brake's device
  const gone = reader.read([pad('G29', '', [0])], { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.ok(gone.wheelLost);
  assert.equal(gone.clutch, 0);
  assert.equal(DEFAULT_WHEEL_SETTINGS.clutch, null);
  assert.deepEqual(parsePlayerSettings({ wheel: { clutch: wheel.clutch } }).wheel.clutch, wheel.clutch, 'a saved clutch pedal');
  assert.equal(parsePlayerSettings({ wheel: { clutch: { padId: 'Pedals' } } }).wheel.clutch, null, 'a broken one is none');
});
check('GT classic: right stick drives, RT / LT shift, R3 does nothing', () => {
  const reader = new DeviceInputReader();
  const settings = {
    wheel: DEFAULT_WHEEL_SETTINGS,
    padButtons: PAD_LAYOUTS.gtClassic.buttons,
    padTuning: { pedalSources: STICK_SOURCES, stickPedalDeadzone: 0.1 },
  };
  const f1 = reader.read([pad('Xbox', 'standard', [0.2, 0, 0, -1], [7], { 7: 1 })], settings, 1 / 60);
  assert.equal(f1.source, 'controller');
  near(f1.throttle, 1);
  assert.equal(f1.brake, 0);
  assert.ok(f1.pressed.has('shiftUp'));
  const f2 = reader.read([pad('Xbox', 'standard', [0, 0, 0, 0.5], [6, 11], { 6: 0.7 })], settings, 1 / 60);
  assert.equal(f2.throttle, 0);
  near(f2.brake, 0.4 / 0.85);
  assert.ok(f2.pressed.has('shiftDown'));
  assert.deepEqual([...f2.pressed], ['shiftDown'], 'R3 is unbound');
  // A light touch on a shift trigger (a browser already calls it pressed) shifts nothing; half its travel does
  const r = new DeviceInputReader();
  const touch = (v: number, pressed: boolean) => r.read([pad('Xbox', 'standard', [0, 0, 0, 0], pressed ? [7] : [], { 7: v })], settings, 1 / 60);
  assert.equal(touch(0.2, true).pressed.size, 0, 'resting finger');
  assert.ok(touch(0.6, true).pressed.has('shiftUp'), 'well past the press point');
  touch(0, false);
  assert.ok(touch(0, true).pressed.has('shiftUp'), 'a digital trigger, pressed with no travel');
  // The same pad on trigger pedals and the default buttons: RT is the throttle and shifts nothing
  const f3 = new DeviceInputReader().read(
    [pad('Xbox', 'standard', [0, 0, 0, -1], [7], { 7: 1 })],
    { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS, padTuning: { pedalSources: DEFAULT_PAD_PEDAL_SOURCES, stickPedalDeadzone: 0.1 } },
    1 / 60,
  );
  near(f3.throttle, 1);
  assert.equal(f3.pressed.size, 0);
});
check('DualSense L2 / R2 shifts: down at 0.22, held to 0.12, one shift per pull', () => {
  assert.equal(PAD_TRIGGER_PRESS, 0.22);
  assert.equal(PAD_TRIGGER_RELEASE, 0.12);
  // The pure rule
  assert.equal(padTriggerDown({ pressed: true, value: 0.15 }, false), false, '0.15 is a resting finger');
  assert.equal(padTriggerDown({ pressed: true, value: 0.22 }, false), true, '0.22 presses');
  assert.equal(padTriggerDown({ pressed: true, value: 0.2199999 }, false), true, '8-bit rounding of 0.22 presses');
  assert.equal(padTriggerDown({ pressed: true, value: 0.18 }, true), true, '0.18 stays down once down');
  assert.equal(padTriggerDown({ pressed: true, value: 0.18 }, false), false, '0.18 does not press from up');
  assert.equal(padTriggerDown({ pressed: false, value: 0.12 }, true), false, 'at 0.12 it lets go');
  assert.equal(padTriggerDown({ pressed: true, value: 0 }, false), true, 'a digital trigger');
  assert.equal(padTriggerDown(undefined, true), false);
  // Through the reader, on a DualSense with the GT classic layout (R2 up, L2 down)
  const settings = {
    wheel: DEFAULT_WHEEL_SETTINGS,
    padButtons: PAD_LAYOUTS.gtClassic.buttons,
    padTuning: { pedalSources: STICK_SOURCES, stickPedalDeadzone: 0.1 },
  };
  const ds = 'DualSense Wireless Controller (STANDARD GAMEPAD Vendor: 054c Product: 0ce6)';
  const r = new DeviceInputReader();
  const at = (r2: number, l2 = 0) =>
    r.read([pad(ds, 'standard', [0, 0, 0, 0], [...(r2 > 0 ? [7] : []), ...(l2 > 0 ? [6] : [])], { 7: r2, 6: l2 })], settings, 1 / 60);
  assert.equal(at(0.15).pressed.size, 0, 'no shift at 0.15');
  assert.ok(at(0.22).pressed.has('shiftUp'), 'R2 at 0.22 shifts up promptly');
  assert.equal(at(0.18).pressed.size, 0, 'held at 0.18: no second shift');
  assert.ok(at(0.18).held!.has('shiftUp'), 'held at 0.18 stays held');
  assert.equal(at(0.25).pressed.size, 0, 'back over 0.22 while held: still one shift');
  assert.equal(at(0.13).pressed.size, 0, 'just over the release point');
  assert.ok(!at(0.11).held!.has('shiftUp'), 'under 0.12 lets go');
  assert.ok(at(0.22).pressed.has('shiftUp'), 'released, so the next pull shifts again');
  at(0);
  // Each trigger keeps its own state: R2 held at 0.18 does not hold L2 down at 0.18
  assert.ok(at(0.3).pressed.has('shiftUp'));
  const both = at(0.18, 0.18);
  assert.ok(both.held!.has('shiftUp') && !both.held!.has('shiftDown'), 'L2 at 0.18 from up stays up');
  assert.ok(at(0.18, 0.22).pressed.has('shiftDown'), 'L2 at 0.22 shifts down');
});
check('uncalibrated non-standard device keeps the original raw path', () => {
  const reader = new DeviceInputReader();
  const f = reader.read([pad('Generic wheel', '', [0.3, 0], [], { 7: 0.5 })], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.equal(f.source, 'legacy');
  near(f.analogSteer!, 0.3);
  near(f.throttle, 0.5);
});
check('calibrated wheel with pedals and paddles on separate devices', () => {
  const reader = new DeviceInputReader();
  const wheel = {
    ...DEFAULT_WHEEL_SETTINGS,
    rotationDeg: 1080,
    steer: { padId: 'DD base', axis: 0, center: 0, invert: false },
    throttle: { padId: 'Pedals', axis: 1, idle: -1, full: 1 },
    brake: { padId: 'Pedals', axis: 2, idle: 1, full: -1 },
    buttons: { ...DEFAULT_WHEEL_SETTINGS.buttons, shiftUp: { padId: 'DD base', button: 4 } },
  };
  const pads = [pad('DD base', '', [60 / 540], [4]), pad('Pedals', '', [0, 1, -1])];
  const f = reader.read(pads, { wheel, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.equal(f.source, 'wheel');
  near(f.analogSteer!, 60 / 180); // 60° of a 180° half-lock
  near(f.throttle, 1);
  near(f.brake, 1);
  assert.ok(f.pressed.has('shiftUp'));
});
check('an unplugged wheel is reported once (the game pauses), not silently handed to a pad', () => {
  const reader = new DeviceInputReader();
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, steer: { padId: 'DD base', axis: 0, center: 0, invert: false } };
  const xbox = pad('Xbox', 'standard', [0.5, 0], [0, 5], { 7: 0.9 });
  const settings = { wheel, padButtons: BUMPER_SHIFT_BUTTONS };
  assert.equal(reader.read([pad('DD base', '', [0.1]), xbox], settings, 1 / 60).wheelLost, undefined);
  const lost = reader.read([xbox], settings, 1 / 60);
  assert.equal(lost.wheelLost, true);
  assert.equal(reader.read([xbox], settings, 1 / 60).wheelLost, undefined, 'only on the frame it went');
  assert.equal(new DeviceInputReader().read([xbox], settings, 1 / 60).wheelLost, undefined, 'no wheel to begin with: nothing lost');
  // Separate pedals unplugged while the base stays: also lost
  const pedalled = {
    wheel: {
      ...wheel,
      throttle: { padId: 'Pedals', axis: 1, idle: -1, full: 1 },
      brake: { padId: 'Pedals', axis: 2, idle: 1, full: -1 },
    },
    padButtons: BUMPER_SHIFT_BUTTONS,
  };
  const r2 = new DeviceInputReader();
  assert.equal(r2.read([pad('DD base', '', [0.1]), pad('Pedals', '', [0, 1, 1])], pedalled, 1 / 60).wheelLost, undefined);
  assert.equal(r2.read([pad('DD base', '', [0.1])], pedalled, 1 / 60).wheelLost, true, 'pedals unplugged');

  // Shared presence check covers steer, throttle, brake, and a standalone USB clutch pedal
  const withClutch = {
    ...pedalled.wheel,
    clutch: { padId: 'Clutch', axis: 0, idle: -1, full: 1 },
  };
  const ddPad = pad('DD base', '', [0.1]);
  const pedalsPad = pad('Pedals', '', [0, 1, 1]);
  const clutchPad = pad('Clutch', '', [-1]);
  assert.equal(areBoundWheelDevicesPresent([ddPad, pedalsPad, clutchPad], DEFAULT_WHEEL_SETTINGS), false, 'unbound steer');
  assert.equal(areBoundWheelDevicesPresent([ddPad, pedalsPad, clutchPad], withClutch), true, 'all bound devices present');
  assert.equal(areBoundWheelDevicesPresent([ddPad, pedalsPad], withClutch), false, 'missing standalone clutch');
  assert.equal(areBoundWheelDevicesPresent([pedalsPad, clutchPad], withClutch), false, 'missing wheel base');
  const r3 = new DeviceInputReader();
  const clutchSettings = { wheel: withClutch, padButtons: BUMPER_SHIFT_BUTTONS };
  assert.equal(r3.read([ddPad, pedalsPad, clutchPad], clutchSettings, 1 / 60).wheelLost, undefined);
  assert.equal(r3.read([ddPad, pedalsPad], clutchSettings, 1 / 60).wheelLost, true, 'standalone clutch unplugged');
});

check('wheel shift paddles (e.g. Moza R3 buttons 12/13) never adjust TC / MFD dials, and MFD controls can be rebound and unbound', () => {
  const mozaR3Id = 'MOZA R3 Base (Vendor: 346e Product: 0005)';
  const mozaPad = (pressed: number[] = [], mapping = ''): PadLike => ({
    id: mozaR3Id,
    index: 0,
    mapping,
    axes: [0, -1, -1],
    buttons: Array.from({ length: 24 }, (_, i) => ({ pressed: pressed.includes(i), value: pressed.includes(i) ? 1 : 0 })),
  });

  // 1. Calibrated Moza R3 with shift paddles on DirectInput buttons 12 and 13 (what standard gamepads use for D-pad Up/Down)
  let wheelButtons = rebindWheelButton(DEFAULT_WHEEL_SETTINGS.buttons, 'shiftDown', { padId: mozaR3Id, button: 12 });
  wheelButtons = rebindWheelButton(wheelButtons, 'shiftUp', { padId: mozaR3Id, button: 13 });
  const calibratedWheel = {
    ...DEFAULT_WHEEL_SETTINGS,
    steer: { padId: mozaR3Id, axis: 0, center: 0, invert: false },
    buttons: wheelButtons,
  };
  const wheelReader = new DeviceInputReader();
  const repeat = new MfdRepeatController();
  wheelReader.read([mozaPad()], { wheel: calibratedWheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);

  const downShift = wheelReader.read([mozaPad([12])], { wheel: calibratedWheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  assert.deepEqual([...downShift.pressed], ['shiftDown'], 'left paddle (btn 12) shifts down only, never mfdUp/TC');
  assert.deepEqual(repeat.update(downShift.pressed, downShift.held, 100, true), []);
  wheelReader.read([mozaPad()], { wheel: calibratedWheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);

  const upShift = wheelReader.read([mozaPad([13])], { wheel: calibratedWheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  assert.deepEqual([...upShift.pressed], ['shiftUp'], 'right paddle (btn 13) shifts up only, never mfdDown/TC');
  assert.deepEqual(repeat.update(upShift.pressed, upShift.held, 200, true), []);

  // 2. Uncalibrated Moza R3 (both PC non-standard mode and Xbox standard mode): buttons 12–15 never trigger MFD/TC
  for (const a of ['mfd', 'mfdPage', ...MFD_DIAL_ACTIONS] as const) {
    assert.equal(WHEEL_FALLBACK_BUTTONS[a], null, `WHEEL_FALLBACK_BUTTONS.${a} is unbound`);
  }
  for (const mapping of ['', 'standard']) {
    const r = new DeviceInputReader();
    r.read([mozaPad([], mapping)], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
    for (const btn of [12, 13, 14, 15]) {
      const f = r.read([mozaPad([btn], mapping)], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
      for (const mfdAction of MFD_DIAL_ACTIONS) {
        assert.ok(!f.pressed.has(mfdAction), `uncalibrated Moza R3 (${mapping || 'raw'}) btn ${btn} must not fire ${mfdAction}`);
      }
      r.read([mozaPad([], mapping)], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
    }
  }

  // 3. Wheel player can bind MFD dials to dedicated buttons, rebinding resolves collisions, and clearWheelButton unbinds cleanly
  let withMfd = rebindWheelButton(wheelButtons, 'mfdUp', { padId: mozaR3Id, button: 20 });
  withMfd = rebindWheelButton(withMfd, 'mfdDown', { padId: mozaR3Id, button: 21 });
  assert.equal(withMfd.mfdUp?.button, 20);
  assert.equal(withMfd.shiftUp?.button, 13);
  // Colliding bind: assigning mfdUp to btn 13 clears shiftUp so one physical paddle never triggers two actions
  const moved = rebindWheelButton(withMfd, 'mfdUp', { padId: mozaR3Id, button: 13 });
  assert.equal(moved.mfdUp?.button, 13);
  assert.equal(moved.shiftUp, null, 'conflicting shiftUp cleared when button moved to mfdUp');
  // Individual unbind + persistence round-trip
  const unboundWheel = clearWheelButton(withMfd, 'mfdUp');
  assert.equal(unboundWheel.mfdUp, null);
  assert.equal(unboundWheel.mfdDown?.button, 21);
  const reloadedWheel = parsePlayerSettings(JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, wheel: { ...calibratedWheel, buttons: unboundWheel } }))).wheel;
  assert.equal(reloadedWheel.buttons.mfdUp, null);
  assert.equal(reloadedWheel.buttons.mfdDown?.button, 21);
  assert.equal(reloadedWheel.buttons.shiftUp?.button, 13);

  // 4. Standard controller keeps D-pad 12–15 MFD controls + auto-repeat, and allows rebinding / unbinding with persistence
  const padReader = new DeviceInputReader();
  const padRepeat = new MfdRepeatController();
  const padSettings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: DEFAULT_PAD_BUTTONS };
  padReader.read([pad('Xbox', 'standard', [0, 0])], padSettings, 1 / 60);
  const p1 = padReader.read([pad('Xbox', 'standard', [0, 0], [12])], padSettings, 1 / 60);
  assert.ok(p1.pressed.has('mfdUp'), 'controller D-pad up triggers mfdUp');
  assert.deepEqual(padRepeat.update(p1.pressed, p1.held, 1000, true), ['mfdUp']);
  const pHold1 = padReader.read([pad('Xbox', 'standard', [0, 0], [12])], padSettings, 1 / 60);
  assert.deepEqual(padRepeat.update(pHold1.pressed, pHold1.held, 1000 + MFD_REPEAT_DELAY_MS - 1, true), [], 'no repeat before delay');
  assert.deepEqual(padRepeat.update(pHold1.pressed, pHold1.held, 1000 + MFD_REPEAT_DELAY_MS, true), ['mfdUp'], 'repeats after delay');
  assert.deepEqual(padRepeat.update(pHold1.pressed, pHold1.held, 1000 + MFD_REPEAT_DELAY_MS + MFD_REPEAT_RATE_MS, true), ['mfdUp'], 'repeats at rate');
  // Disarms while paused/menu so holding through pause never fires a stale adjustment on resume
  assert.deepEqual(padRepeat.update(pHold1.pressed, pHold1.held, 2000, false), []);
  assert.deepEqual(padRepeat.update(pHold1.pressed, pHold1.held, 3000, true), [], 'button held through pause does not fire on resume');

  // Unbinding mfdUp/mfdDown on a controller stops D-pad 12/13 from adjusting TC and persists across reloads
  const noTcPad = clearPadButton(clearPadButton(DEFAULT_PAD_BUTTONS, 'mfdUp'), 'mfdDown');
  assert.equal(noTcPad.mfdUp, null);
  assert.equal(noTcPad.mfdDown, null);
  const reloadedPad = parsePlayerSettings(JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, padButtons: noTcPad }))).padButtons;
  assert.equal(reloadedPad.mfdUp, null);
  assert.equal(reloadedPad.mfdDown, null);
  assert.equal(reloadedPad.mfdPrev, 14);
  const r2 = new DeviceInputReader();
  const fUnbound = r2.read([pad('Xbox', 'standard', [0, 0], [12, 13])], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: reloadedPad }, 1 / 60);
  assert.ok(!fUnbound.pressed.has('mfdUp') && !fUnbound.pressed.has('mfdDown'));
  // Older save without mfdUp..mfdNext inherits D-pad unless already claimed by another action
  const { mfdUp: _u, mfdDown: _d, mfdPrev: _p, mfdNext: _n, ...legacyPad } = BUMPER_SHIFT_BUTTONS;
  const migrated = parsePlayerSettings({ padButtons: { ...legacyPad, shiftUp: 12 } }).padButtons;
  assert.equal(migrated.shiftUp, 12);
  assert.equal(migrated.mfdUp, null, 'legacy save claiming button 12 does not collide with mfdUp');
  assert.equal(migrated.mfdDown, 13);
});

check('the MFD button as in the F1 games: a tap walks the tabs on release, a hold opens or closes the MFD', () => {
  const b = new MfdPageButton();
  assert.equal(b.update(true, true, 0, true), null, 'nothing on the press itself');
  assert.equal(b.update(false, true, 100, true), null);
  assert.equal(b.update(false, false, 150, true), 'page', 'released before the hold: the next tab');
  assert.equal(b.update(false, false, 200, true), null, 'once');
  b.update(true, true, 1000, true);
  assert.equal(b.update(false, true, 1000 + MFD_HOLD_MS - 1, true), null);
  assert.equal(b.update(false, true, 1000 + MFD_HOLD_MS, true), 'toggle', 'held: open or close');
  assert.equal(b.update(false, false, 1000 + MFD_HOLD_MS + 50, true), null, 'and the release after a hold walks no tab');
  b.update(true, true, 3000, true);
  assert.equal(b.update(false, false, 3050, false), null, 'into a menu: the press is forgotten');
  assert.equal(b.update(false, false, 3100, true), null);
});

console.log('Wheel detection and force feedback');
const MOZA_BASE = 'MOZA R9 Base (Vendor: 346e Product: 0002)';
const MOZA_PEDALS = 'MOZA SRP pedals (Vendor: 346e Product: 0003)';
check('auto-setup binds the wheel base, never the pedals', () => {
  const patch = autoConfigureWheel([pad(MOZA_PEDALS, '', [-1, -1, -1]), pad(MOZA_BASE, '', [0.004, 0])], DEFAULT_WHEEL_SETTINGS);
  assert.ok(patch);
  assert.equal(patch.steer?.padId, MOZA_BASE);
  assert.equal(patch.steer?.axis, 0);
  near(patch.steer!.center, 0.004);
  assert.equal(patch.type, 'direct_drive');
  assert.equal(autoConfigureWheel([pad(MOZA_PEDALS, '', [-1, -1, -1])], DEFAULT_WHEEL_SETTINGS), null, 'pedals alone are not a wheel');
  assert.equal(autoConfigureWheel([pad('Xbox Wireless Controller', 'standard', [0, 0])], DEFAULT_WHEEL_SETTINGS), null);
});
check('auto-setup binds a base sold with its pedals (MOZA R3 bundle, #206), not the shifter beside it', () => {
  const R3 = 'R3 Racing Wheel and Pedals (Vendor: 346e Product: 0005)';
  const SHIFTER = 'T500 RS Gear Shift (Vendor: 044f Product: b660)';
  const patch = autoConfigureWheel([pad(SHIFTER, '', [0]), pad(R3, '', [0, -1, -1])], DEFAULT_WHEEL_SETTINGS);
  assert.ok(patch, 'the R3 names its pedals but is the wheel');
  assert.equal(patch.steer?.padId, R3);
  assert.equal(patch.type, 'direct_drive');
  assert.equal(patch.ffbEnabled, true);
  assert.equal(patch.hidFfb, true);
  assert.equal(autoConfigureWheel([pad(SHIFTER, '', [0])], DEFAULT_WHEEL_SETTINGS), null, 'a shifter alone is not a wheel');
});
check('MOZA ids: one row per product id; every base outside Xbox mode binds by its ids alone, as direct drive on WebHID', () => {
  const ids = MOZA_DEVICES.map((d) => d.productId);
  assert.equal(new Set(ids).size, ids.length, 'no product id listed twice');
  const hex = (n: number) => n.toString(16).padStart(4, '0');
  for (const d of MOZA_DEVICES.filter((m) => m.kind === 'base' && m.mode !== 'console')) {
    const id = `USB device (Vendor: 346e Product: ${hex(d.productId)})`;
    const patch = autoConfigureWheel([pad(id, '', [0])], DEFAULT_WHEEL_SETTINGS);
    assert.equal(patch?.steer?.padId, id, `${d.name} (${d.mode}) binds with no MOZA or wheel in its name`);
    assert.equal(patch?.type, 'direct_drive');
    assert.equal(patch?.hidFfb, true);
  }
  // Firefox puts the ids first ("346e-0002-…")
  assert.equal(autoConfigureWheel([pad('346e-0002-R9 Base', '', [0])], DEFAULT_WHEEL_SETTINGS)?.steer?.padId, '346e-0002-R9 Base');
  // Xbox mode is unconfirmed in the browser: those ids go by name, as before the table
  const xboxPad = pad('Controller (Vendor: 346e Product: 001a)', 'standard', [0, 0]);
  assert.equal(autoConfigureWheel([xboxPad], DEFAULT_WHEEL_SETTINGS), null, 'an Xbox-mode id named like a pad stays a pad');
  assert.equal(isWheelId(xboxPad.id), false);
});
check('MOZA ids: pedals, handbrake, shifters, hub, E-Stop, dash and the AB9 / AB6 flight bases never steer', () => {
  const base = 'MOZA R5 Base (Vendor: 346e Product: 0004)';
  const hex = (n: number) => n.toString(16).padStart(4, '0');
  for (const d of MOZA_DEVICES.filter((m) => m.kind !== 'base')) {
    const id = `MOZA ${d.name} (Vendor: 346e Product: ${hex(d.productId)})`;
    assert.equal(autoConfigureWheel([pad(id, '', [0, 0, 0])], DEFAULT_WHEEL_SETTINGS), null, `${d.name} alone is not a wheel`);
    const patch = autoConfigureWheel([pad(id, '', [0, 0, 0]), pad(base, '', [0])], DEFAULT_WHEEL_SETTINGS);
    assert.equal(patch?.steer?.padId, base, `the base wins over the ${d.name} listed before it`);
  }
  assert.equal(isWheelId('MOZA AB9 FFB Base (Vendor: 346e Product: 1000)'), false, 'a flight base is no wheel, MOZA in its name or not');
  assert.equal(isWheelId('MOZA SRP pedals (Vendor: 346e Product: 0003)'), true, 'MOZA pedals stay wheel gear');
});
check('MOZA ids: an unlisted MOZA id falls back to the name', () => {
  const newBase = 'MOZA R7 Base (Vendor: 346e Product: 0007)';
  assert.equal(autoConfigureWheel([pad(newBase, '', [0])], DEFAULT_WHEEL_SETTINGS)?.steer?.padId, newBase);
  assert.equal(autoConfigureWheel([pad('MOZA CRP2 pedals (Vendor: 346e Product: 0030)', '', [0])], DEFAULT_WHEEL_SETTINGS), null);
});
check('MOZA base: paddles (left 13 down, right 14 up) and left D-pad (5-8 to the MFD) pre-bound, only on a default id with no wheel buttons yet', () => {
  const r9 = 'MOZA R9 Base (Vendor: 346e Product: 0002)';
  const patch = autoConfigureWheel([pad(r9, '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.deepEqual(patch?.buttons?.shiftDown, { padId: r9, button: MOZA_PADDLE_BUTTONS.shiftDown });
  assert.deepEqual(patch?.buttons?.shiftUp, { padId: r9, button: MOZA_PADDLE_BUTTONS.shiftUp });
  assert.equal(MOZA_PADDLE_BUTTONS.shiftDown, 12);
  assert.equal(MOZA_PADDLE_BUTTONS.shiftUp, 13);
  // DirectInput 5 up, 6 right, 7 down, 8 left, 1 the D-pad's push; the browser counts from 0
  const mfd = { mfdUp: 4, mfdNext: 5, mfdDown: 6, mfdPrev: 7, mfdPage: 0 } as const;
  for (const [action, button] of Object.entries(mfd)) {
    assert.deepEqual(patch?.buttons?.[action as keyof typeof mfd], { padId: r9, button }, `${action} on button ${button}`);
  }
  assert.deepEqual(MOZA_DPAD_BUTTONS, { up: 4, right: 5, down: 6, left: 7, press: 0 });
  for (const { id } of PAD_ACTIONS) {
    if (id !== 'shiftUp' && id !== 'shiftDown' && !(id in mfd)) {
      assert.equal(patch?.buttons?.[id], null, `${id} stays unbound (rims differ past the paddles and D-pad)`);
    }
  }
  // Through the reader: the D-pad steps the MFD, the paddles still only shift
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, ...patch };
  const reader = new DeviceInputReader();
  const frame = (pressed: number[]) => reader.read([pad(r9, '', [0], pressed)], { wheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  frame([]);
  for (const [action, button] of Object.entries(mfd)) {
    assert.deepEqual([...frame([button]).pressed], [action], `button ${button} is ${action} alone`);
    frame([]);
  }
  assert.deepEqual([...frame([12]).pressed], ['shiftDown']);
  const compat = autoConfigureWheel([pad('R3 Racing Wheel and Pedals (Vendor: 346e Product: 0015)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.ok(compat?.steer, 'compatibility mode still steers');
  assert.equal(compat?.buttons, undefined, 'compatibility mode: the button maps name no mode, so nothing is pre-bound');
  const bound = { ...DEFAULT_WHEEL_SETTINGS, buttons: rebindWheelButton(DEFAULT_WHEEL_SETTINGS.buttons, 'pause', { padId: r9, button: 3 }) };
  assert.equal(autoConfigureWheel([pad(r9, '', [0])], bound)?.buttons, undefined, 'a player\'s own bindings stay');
  const xbox = 'MOZA R9 (Vendor: 346e Product: 001a)';
  assert.equal(autoConfigureWheel([pad(xbox, '', [0])], DEFAULT_WHEEL_SETTINGS)?.buttons, undefined, 'Xbox mode: not MOZA\'s numbering');
  assert.equal(autoConfigureWheel([pad(r9, 'standard', [0])], DEFAULT_WHEEL_SETTINGS)?.buttons, undefined, 'standard mapping');
});
check('browser axis order: Chrome / Edge on Windows and macOS number HID axes by usage; Linux, ChromeOS, Firefox and Safari do not', () => {
  assert.equal(browserAxesByUsage('Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), true);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36 Edg/141.0.0.0'), true);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), true);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), false);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (X11; CrOS x86_64 14541.0.0) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), false);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (Windows NT 10.0; Win64; x64; rv:144.0) Gecko/20100101 Firefox/144.0'), false);
  assert.equal(browserAxesByUsage('Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/26.0 Safari/605.1.15'), false);
});
check('MOZA pedals: bound on their first press, base Z / Rz / Slider and CRP / SR-P Rx / Ry / Rz', () => {
  const r9 = 'MOZA R9 Base (Vendor: 346e Product: 0002)';
  const srp = 'MOZA SRP Pedals (Vendor: 346e Product: 0003)';
  const steer = { padId: r9, axis: 0, center: 0, invert: false };
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, steer };
  // A base with pedals plugged into it: X steer, Y / Rx / Ry clutch paddles, Z throttle, Rz brake, Slider clutch
  const rest = [0, -1, -1, -1, -1, -1, -1, -1];
  const at = (axes: number[], i: number, v: number) => axes.map((x, k) => (k === i ? v : x));
  const binder = new DocumentedPedalBinder();
  assert.equal(binder.watches([pad(r9, '', rest)], true), true);
  assert.equal(binder.step([pad(r9, '', rest)], wheel, true), null, 'nothing pressed');
  assert.equal(binder.step([pad(r9, '', at(rest, 2, -0.5))], wheel, true), null, 'a quarter press is not enough');
  assert.deepEqual(binder.step([pad(r9, '', at(rest, 2, 0.4))], wheel, true), { throttle: { padId: r9, axis: 2, idle: -1, full: 1 } });
  assert.deepEqual(binder.step([pad(r9, '', at(rest, 5, 1))], wheel, true), { brake: { padId: r9, axis: 5, idle: -1, full: 1 } });
  assert.deepEqual(binder.step([pad(r9, '', at(rest, 6, 1))], wheel, true), { clutch: { padId: r9, axis: 6, idle: -1, full: 1 } });
  for (const paddle of [1, 3, 4]) assert.equal(binder.step([pad(r9, '', at(rest, paddle, 1))], wheel, true), null, `axis ${paddle}: a clutch paddle`);
  // The bound reading: idle −1, full +1
  assert.equal(pedalValue(1, { idle: -1, full: 1 }), 1);
  assert.equal(pedalValue(-1, { idle: -1, full: 1 }), 0);
  // CRP / SR-P on their own USB
  const own = new DocumentedPedalBinder();
  const pedalsRest = [-1, -1, -1, -1, -1, -1];
  own.step([pad(srp, '', pedalsRest)], wheel, true);
  assert.deepEqual(own.step([pad(srp, '', at(pedalsRest, 3, 1))], wheel, true), { throttle: { padId: srp, axis: 3, idle: -1, full: 1 } });
  assert.deepEqual(own.step([pad(srp, '', at(pedalsRest, 4, 1))], wheel, true), { brake: { padId: srp, axis: 4, idle: -1, full: 1 } });
  assert.deepEqual(own.step([pad(srp, '', at(pedalsRest, 5, 1))], wheel, true), { clutch: { padId: srp, axis: 5, idle: -1, full: 1 } });
  assert.equal(own.step([pad(srp, '', at(pedalsRest, 0, 1))], wheel, true), null, 'X is no pedal on the set');
});
check('MOZA pedals: never bound without a rest first, off a default id, outside Chrome-numbered axes, or over a binding', () => {
  const r9 = 'MOZA R9 Base (Vendor: 346e Product: 0002)';
  const steer = { padId: r9, axis: 0, center: 0, invert: false };
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, steer };
  const pressed = [0, -1, 1, -1, -1, 1, 1, -1];
  const rest = [0, -1, -1, -1, -1, -1, -1, -1];
  // Pressed from the first look (a pedal reversed in Pit House rests there): never seen at rest, never bound
  const reversed = new DocumentedPedalBinder();
  for (let i = 0; i < 5; i++) assert.equal(reversed.step([pad(r9, '', pressed)], wheel, true), null);
  // …pressed, it reads the rest end, and released again the pressed end: still never bound, so never bound inverted
  assert.equal(reversed.step([pad(r9, '', rest)], wheel, true), null);
  assert.equal(reversed.step([pad(r9, '', pressed)], wheel, true), null);
  // An empty pedal port never moves
  const empty = new DocumentedPedalBinder();
  for (let i = 0; i < 5; i++) assert.equal(empty.step([pad(r9, '', rest)], wheel, true), null);
  // Chrome's first frames read 0 before the device reports: not a rest, not a press
  const early = new DocumentedPedalBinder();
  assert.equal(early.step([pad(r9, '', [0, 0, 0, 0, 0, 0, 0, 0])], wheel, true), null);
  assert.equal(early.step([pad(r9, '', [0, 0, 0, 0, 0, 0, 0, 0])], wheel, true), null);
  const off = (id: string, axesByUsage = true, w: typeof DEFAULT_WHEEL_SETTINGS = wheel) => {
    const b = new DocumentedPedalBinder();
    b.step([pad(id, '', rest)], w, axesByUsage);
    return b.step([pad(id, '', pressed)], w, axesByUsage);
  };
  assert.ok(off(r9), 'the control: rest then press binds');
  assert.equal(off(r9, false), null, 'a browser that does not number axes by usage');
  assert.equal(off('346e-0002-MOZA R9 Base'), null, 'Firefox\'s id');
  assert.equal(off('MOZA R9 Base (Vendor: 346e Product: 0012)'), null, 'compatibility mode');
  assert.equal(off('MOZA mBooster (Vendor: 346e Product: 0008)'), null, 'the mBooster: no axes in the notes');
  assert.equal(off('MOZA R7 Base (Vendor: 346e Product: 0007)'), null, 'an unlisted id');
  assert.equal(off('vJoy Device (Vendor: 346e Product: 0002)'), null, 'a virtual mirror');
  assert.equal(off(r9, true, { ...wheel, steer: null }), null, 'no steering bound yet');
  const own = { padId: 'Heusinkveld Sprint (Vendor: 30b7 Product: 1001)', axis: 0, idle: -1, full: 1 };
  assert.deepEqual(off(r9, true, { ...wheel, throttle: own, brake: own }), { clutch: { padId: r9, axis: 6, idle: -1, full: 1 } }, 'bound pedals stay');
  const onZ = { padId: r9, axis: 2, idle: -1, full: 1 };
  assert.equal(off(r9, true, { ...wheel, brake: onZ, clutch: { ...onZ, axis: 6 } })?.throttle, undefined, 'an axis another pedal uses');
  assert.equal(new DocumentedPedalBinder().watches([pad('Heusinkveld Sprint (Vendor: 30b7 Product: 1001)', '', rest)], true), false, 'an unlisted device');
});
check('known devices: one row per USB id; layouts only on a device\'s own id, on axes and buttons Chrome shows', () => {
  const keys = KNOWN_DEVICES.map((d) => `${d.vendorId}:${d.productId}`);
  assert.equal(new Set(keys).size, keys.length, 'no vendor:product listed twice');
  for (const d of KNOWN_DEVICES) {
    if (d.mode !== 'pc') assert.ok(!d.buttons && !d.hatDpad && !d.pedals, `${d.name}: no layout off its own id`);
    if (d.kind !== 'base') assert.ok(!d.buttons && !d.hatDpad && !d.drive, `${d.name}: rim controls and drive only on a base`);
    for (const b of Object.values(d.buttons ?? {})) assert.ok(b !== undefined && b >= 0 && b < 32, `${d.name}: button ${b} within Chrome's 32`);
    if (d.pedals) {
      const axes = [d.pedals.throttle, d.pedals.brake, d.pedals.clutch].filter((a) => a !== null);
      assert.equal(new Set(axes).size, axes.length, `${d.name}: one axis per pedal`);
      for (const a of axes) assert.ok(a > 0 && a < 9, `${d.name}: pedal axis ${a} is neither the steering nor the hat`);
    }
  }
});
check('known devices: bases bind by their ids alone, with the drive the table gives; console-mode ids go by name', () => {
  const steers = (id: string) => autoConfigureWheel([pad(id, '', [0])], DEFAULT_WHEEL_SETTINGS);
  for (const [id, type] of [
    ['USB device (Vendor: 16d0 Product: 0d61)', 'direct_drive'], // Simucube 2 Sport
    ['USB device (Vendor: 2433 Product: f303)', 'direct_drive'], // Asetek La Prima
    ['FANATEC Wheel (Vendor: 0eb7 Product: 0020)', 'direct_drive'], // CSL DD in PC mode
    ['FANATEC Wheel (Vendor: 0eb7 Product: 0005)', 'belt_gear'], // CSL Elite+
    ['G PRO Racing Wheel (Vendor: 046d Product: c272)', 'direct_drive'],
    ['RS50 (Vendor: 046d Product: c276)', 'direct_drive'],
    ['USB device (Vendor: 044f Product: b66e)', 'belt_gear'], // T300RS
    ['USB device (Vendor: 044f Product: b696)', 'belt_gear'], // Advanced mode: drive left to the force-feedback tables
    ['USB device (Vendor: 0483 Product: 0522)', 'direct_drive'], // Simagic Alpha
  ] as const) {
    const patch = steers(id);
    assert.equal(patch?.steer?.padId, id, `${id} steers by its ids`);
    assert.equal(patch?.type, type, `${id}: ${type}`);
  }
  // A shared vendor id: only the listed product is wheel gear
  assert.equal(steers('STM32 STLink (Vendor: 0483 Product: 3748)'), null, 'another STMicroelectronics device is no wheel');
  // A console mode is unconfirmed in the browser: named like a pad, it stays a pad
  const ps = pad('Wireless Controller (Vendor: 046d Product: c260)', 'standard', [0, 0]);
  assert.equal(autoConfigureWheel([ps], DEFAULT_WHEEL_SETTINGS), null);
  assert.equal(isWheelId(ps.id), false);
  assert.equal(steers('Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c260)')?.buttons, undefined, 'by name it steers, nothing pre-bound');
});
check('known devices: pedals, shifters, handbrakes, hubs and rims on their own USB never steer; the base does', () => {
  const base = 'Asetek Invicta (Vendor: 2433 Product: f300)';
  for (const id of [
    'Asetek La Prima Wheel (Vendor: 2433 Product: f203)',
    'Cammus C5 Steering Wheel (Vendor: 3416 Product: 1021)',
    'GT Neo (Vendor: 3670 Product: 0805)',
    'SC-Link Hub (Vendor: 16d0 Product: 0d66)',
    'FANATEC ClubSport Pedals V3 (Vendor: 0eb7 Product: 183b)',
    'Simagic P1000 (Vendor: 0483 Product: 0525)',
    'T-LCM (Vendor: 044f Product: b371)',
    'Logitech RS Shifter and Handbrake (Vendor: 046d Product: c278)',
    'Logitech G Racing Adapter (Vendor: 046d Product: c273)',
  ]) {
    assert.equal(autoConfigureWheel([pad(id, '', [0, 0, 0])], DEFAULT_WHEEL_SETTINGS), null, `${id} alone is not a wheel base`);
    assert.equal(autoConfigureWheel([pad(id, '', [0, 0, 0]), pad(base, '', [0])], DEFAULT_WHEEL_SETTINGS)?.steer?.padId, base, `the base wins over ${id}`);
    assert.equal(isWheelId(id), true, `${id} is still wheel gear`);
  }
  assert.equal(isWheelId('FFBeast Joystick (Vendor: 045b Product: 58f9)'), false, 'a force-feedback joystick is no wheel gear');
});
check('known devices: paddles, buttons and the D-pad pre-bound per brand, on the device\'s own id only', () => {
  const hatRest = 1.2857;
  const auto = (id: string, axes = [0, 1, 1, 1, 0, 1, 1, 0, 0, hatRest]) => autoConfigureWheel([pad(id, '', axes)], DEFAULT_WHEEL_SETTINGS)?.buttons;
  const hat = (padId: string, dir: string) => ({ padId, button: -1, hat: { axis: 9, dir } });
  const expect = (id: string, buttons: Partial<Record<string, number>>, withHat: boolean) => {
    const got = auto(id);
    assert.ok(got, `${id}: pre-bound`);
    for (const { id: action } of PAD_ACTIONS) {
      if (buttons[action] !== undefined) assert.deepEqual(got[action], { padId: id, button: buttons[action] }, `${id}: ${action}`);
      else if (withHat && ['mfdUp', 'mfdDown', 'mfdPrev', 'mfdNext'].includes(action)) {
        const dir = { mfdUp: 'up', mfdDown: 'down', mfdPrev: 'left', mfdNext: 'right' }[action as 'mfdUp'];
        assert.deepEqual(got[action], hat(id, dir), `${id}: ${action} on the hat`);
      } else assert.equal(got[action], null, `${id}: ${action} unbound`);
    }
  };
  // G29 / G923 PlayStation: Cross, Square, Circle, Triangle, right / left paddle, Share, Options
  const ps = { boost: 0, aero: 1, mfdPage: 2, camera: 3, shiftUp: 4, shiftDown: 5, restart: 8, pause: 9 };
  expect('Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)', ps, true);
  expect('Logitech G923 Racing Wheel for PlayStation and PC (Vendor: 046d Product: c266)', ps, true);
  // G PRO / RS50: A, X, B, Y (X before B), right / left paddle, View, Menu
  expect('PRO Racing Wheel (Vendor: 046d Product: c272)', ps, true);
  expect('RS50 Base (Vendor: 046d Product: c276)', ps, true);
  // G920 / G923 Xbox, by ids or by the G920's name alone
  const xbox = { boost: 0, mfdPage: 1, aero: 2, camera: 3, shiftUp: 4, shiftDown: 5, pause: 6, restart: 7 };
  expect('G923 Racing Wheel for Xbox One and PC (Vendor: 046d Product: c26e)', xbox, true);
  expect('Logitech G920 Driving Force Racing Wheel', xbox, true);
  // G25 / G27 / Driving Force GT: paddles only
  expect('G27 Racing Wheel (Vendor: 046d Product: c29b)', { shiftUp: 4, shiftDown: 5 }, true);
  // Thrustmaster on its own id: left paddle 0, right 1
  expect('Thrustmaster T300RS Racing wheel (Vendor: 044f Product: b66e)', { shiftDown: 0, shiftUp: 1 }, true);
  expect('T150 Racing Wheel (Vendor: 044f Product: b677)', { shiftDown: 0, shiftUp: 1 }, true);
  // Fanatec in PC mode: R1 (right) 5 and L1 (left) 6, 1-based
  expect('FANATEC Wheel (Vendor: 0eb7 Product: 0020)', { shiftUp: 4, shiftDown: 5 }, true);
  // No hat seen yet: the buttons alone
  const noHat = auto('FANATEC Wheel (Vendor: 0eb7 Product: 0006)', [0, 1, 1, 1]);
  assert.deepEqual(noHat?.shiftUp, { padId: 'FANATEC Wheel (Vendor: 0eb7 Product: 0006)', button: 4 });
  assert.equal(noHat?.mfdUp, null);
  // A start-up, compatibility or kind-only id: nothing pre-bound
  for (const id of [
    'Thrustmaster FFB Wheel (Vendor: 044f Product: b65d)', // DS3-like layout until switched
    'Logitech Driving Force (Vendor: 046d Product: c294)', // paddles swapped
    'Thrustmaster T598 (Vendor: 044f Product: b6a1)',
    'Simucube 2 Pro (Vendor: 16d0 Product: 0d60)',
    'PXN V10 (Vendor: 11ff Product: 3245)',
  ]) {
    assert.ok(autoConfigureWheel([pad(id, '', [0])], DEFAULT_WHEEL_SETTINGS)?.steer, `${id} steers`);
    assert.equal(auto(id), undefined, `${id}: nothing pre-bound`);
  }
  // Through the reader: a Thrustmaster's left paddle shifts down, its D-pad steps the MFD
  const t300 = 'Thrustmaster T300RS Racing wheel (Vendor: 044f Product: b66e)';
  const axes = (h: number) => [0, 1, 1, 1, 0, 1, 1, 0, 0, h];
  const patch = autoConfigureWheel([pad(t300, '', axes(hatRest))], DEFAULT_WHEEL_SETTINGS);
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, ...patch };
  const reader = new DeviceInputReader();
  const frame = (pressed: number[], h = hatRest) => reader.read([pad(t300, '', axes(h), pressed)], { wheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  frame([]);
  assert.deepEqual([...frame([0]).pressed], ['shiftDown']);
  frame([]);
  assert.deepEqual([...frame([], -1).pressed], ['mfdUp']);
});
check('known pedals: Logitech and Thrustmaster rest at +1, bound inverted on their first press; the G PRO rests at −1', () => {
  const g29 = 'Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)';
  const wheelOn = (padId: string) => ({ ...DEFAULT_WHEEL_SETTINGS, steer: { padId, axis: 0, center: 0, invert: false } });
  const at = (axes: number[], i: number, v: number) => axes.map((x, k) => (k === i ? v : x));
  // G29: X steer, Y clutch, Z throttle, Rz brake, all released at +1; the hat at axis 9
  const rest = [0, 1, 1, 0, 0, 1, 0, 0, 0, 1.2857];
  const b = new DocumentedPedalBinder();
  assert.equal(b.step([pad(g29, '', rest)], wheelOn(g29), true), null);
  assert.equal(b.step([pad(g29, '', at(rest, 2, 0.5))], wheelOn(g29), true), null, 'a quarter press is not enough');
  assert.deepEqual(b.step([pad(g29, '', at(rest, 2, -0.2))], wheelOn(g29), true), { throttle: { padId: g29, axis: 2, idle: 1, full: -1 } });
  assert.deepEqual(b.step([pad(g29, '', at(rest, 5, -1))], wheelOn(g29), true), { brake: { padId: g29, axis: 5, idle: 1, full: -1 } });
  assert.deepEqual(b.step([pad(g29, '', at(rest, 1, -1))], wheelOn(g29), true), { clutch: { padId: g29, axis: 1, idle: 1, full: -1 } });
  assert.equal(pedalValue(1, { idle: 1, full: -1 }), 0);
  assert.equal(pedalValue(-1, { idle: 1, full: -1 }), 1);
  // A pedal first seen at the pressed end (reversed in G HUB, or held down) is left to Calibrate pedals
  const reversed = new DocumentedPedalBinder();
  const flipped = at(rest, 2, -1);
  reversed.step([pad(g29, '', flipped)], wheelOn(g29), true);
  assert.equal(reversed.step([pad(g29, '', at(flipped, 2, 1))], wheelOn(g29), true), null, 'released, it reads the rest end');
  assert.equal(reversed.step([pad(g29, '', flipped)], wheelOn(g29), true), null, 'and is never bound');
  // G920: Y throttle, Z brake, Rz clutch
  const g920 = 'G920 Driving Force Racing Wheel (Vendor: 046d Product: c262)';
  const g920Rest = [0, 1, 1, 0, 0, 1];
  const b920 = new DocumentedPedalBinder();
  b920.step([pad(g920, '', g920Rest)], wheelOn(g920), true);
  assert.deepEqual(b920.step([pad(g920, '', at(g920Rest, 1, -1))], wheelOn(g920), true), { throttle: { padId: g920, axis: 1, idle: 1, full: -1 } });
  // Thrustmaster pedals on the base: Y brake, Rz throttle, Slider clutch
  const t300 = 'Thrustmaster T300RS Racing wheel (Vendor: 044f Product: b66e)';
  const tmRest = [0, 1, 0, 0, 0, 1, 1];
  const tm = new DocumentedPedalBinder();
  tm.step([pad(t300, '', tmRest)], wheelOn(t300), true);
  assert.deepEqual(tm.step([pad(t300, '', at(tmRest, 1, -1))], wheelOn(t300), true), { brake: { padId: t300, axis: 1, idle: 1, full: -1 } });
  assert.deepEqual(tm.step([pad(t300, '', at(tmRest, 5, -1))], wheelOn(t300), true), { throttle: { padId: t300, axis: 5, idle: 1, full: -1 } });
  assert.deepEqual(tm.step([pad(t300, '', at(tmRest, 6, -1))], wheelOn(t300), true), { clutch: { padId: t300, axis: 6, idle: 1, full: -1 } });
  // The TS-XW's brake and clutch are reported both ways round; a start-up id has no pedals in the browser
  assert.equal(new DocumentedPedalBinder().watches([pad('TS-XW (Vendor: 044f Product: b692)', '', tmRest)], true), false);
  assert.equal(new DocumentedPedalBinder().watches([pad('Thrustmaster FFB Wheel (Vendor: 044f Product: b65d)', '', tmRest)], true), false);
  // G PRO: Rx throttle, Ry brake, Rz clutch, released at −1; Z is a handbrake on the base
  const gpro = 'PRO Racing Wheel (Vendor: 046d Product: c272)';
  const proRest = [0, 0, -1, -1, -1, -1];
  const pro = new DocumentedPedalBinder();
  pro.step([pad(gpro, '', proRest)], wheelOn(gpro), true);
  assert.equal(pro.step([pad(gpro, '', at(proRest, 2, 1))], wheelOn(gpro), true), null, 'the handbrake is no pedal');
  assert.deepEqual(pro.step([pad(gpro, '', at(proRest, 3, 1))], wheelOn(gpro), true), { throttle: { padId: gpro, axis: 3, idle: -1, full: 1 } });
  // Only where Chrome numbers axes by usage, and never on a Fanatec (which pedal is which is not settled)
  const off = new DocumentedPedalBinder();
  off.step([pad(g29, '', rest)], wheelOn(g29), false);
  assert.equal(off.step([pad(g29, '', at(rest, 2, -1))], wheelOn(g29), false), null);
  assert.equal(new DocumentedPedalBinder().watches([pad('FANATEC Wheel (Vendor: 0eb7 Product: 0020)', '', rest)], true), false);
});
check('Linux D-pad: a hat read as the last two axes (−1 / 0 / +1, resting at 0) is captured, read, pre-bound and kept out of calibration', () => {
  assert.equal(browserSplitsHats('Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), true);
  assert.equal(browserSplitsHats('Mozilla/5.0 (X11; Linux x86_64; rv:144.0) Gecko/20100101 Firefox/144.0'), true);
  assert.equal(browserSplitsHats('Mozilla/5.0 (X11; CrOS x86_64 14541.0.0) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), true);
  assert.equal(browserSplitsHats('Mozilla/5.0 (Linux; Android 15) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Mobile Safari/537.36'), false);
  assert.equal(browserSplitsHats('Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Safari/537.36'), false);
  // A G29 under hid-lg4ff: steering, clutch, throttle, brake, then the hat's X and Y
  const G29 = 'Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)';
  const g29 = (hx = 0, hy = 0, pressed: number[] = [], throttle = 1): PadLike => pad(G29, '', [0, 1, throttle, 1, hx, hy], pressed);
  try {
    setSplitHatsForTests(false);
    assert.equal(splitHatAxisOf(g29()), undefined, 'Windows and macOS: no two-axis hats');
    setSplitHatsForTests(true);
    assert.equal(splitHatAxisOf(g29(0, -1)), undefined, 'not before both axes were seen at rest');
    assert.equal(splitHatAxisOf(g29()), 4);
    assert.equal(splitHatAxisOf(g29(1, 0)), 4);
    assert.deepEqual([...padHatDirections(g29(0, -1))], ['up']);
    assert.deepEqual([...padHatDirections(g29(1, 1))].sort(), ['down', 'right']);
    assert.equal(hasHatSwitch(g29()), true);
    // Axes that pass through other values are a stick or a pedal, for good
    const STICK = 'Some Joystick (Vendor: 1234 Product: 0001)';
    assert.equal(splitHatAxisOf(pad(STICK, '', [0, 0, 0])), 1);
    assert.equal(splitHatAxisOf(pad(STICK, '', [0, 0.4, 0])), undefined);
    assert.equal(splitHatAxisOf(pad(STICK, '', [0, 0, 0])), undefined, 'ruled out');
    assert.equal(splitHatAxisOf(pad('Xbox Controller', 'standard', [0, 0, 0, 0])), undefined, 'a standard pad has its D-pad as buttons');
    // Capture: one direction binds, a diagonal does not
    const rest = snapshotButtons([g29()]);
    assert.equal(anyButtonOrHatDown(rest), false);
    assert.deepEqual(newlyPressedButton(rest, [g29(0, -1)]), { padId: G29, button: -1, hat: { axis: 4, dir: 'up', split: true } });
    assert.deepEqual(newlyPressedButton(rest, [g29(-1, 0)]), { padId: G29, button: -1, hat: { axis: 4, dir: 'left', split: true } });
    assert.equal(newlyPressedButton(rest, [g29(1, 1)]), null);
    assert.equal(anyButtonOrHatDown(snapshotButtons([g29(1, 0)])), true);
    const held = snapshotButtons([g29(0, -1)]);
    assert.equal(newlyPressedButton(held, [g29(0, -1)]), null, 'a direction held from before is not a new press');
    // Reading
    const up = { padId: G29, button: -1, hat: { axis: 4, dir: 'up' as const, split: true } };
    assert.equal(buttonBindingDown(g29(0, -1), up), true);
    assert.equal(buttonBindingDown(g29(-1, -1), up), true, 'a diagonal holds both');
    assert.equal(buttonBindingDown(g29(0, 1), up), false);
    assert.equal(buttonBindingDown(g29(), up), false);
    assert.equal(sameButtonBinding(up, { ...up, hat: { axis: 4, dir: 'up' } }), false, 'a one-axis hat on the same index is another input');
    // Saved and loaded
    const saved = parsePlayerSettings({ wheel: { buttons: { mfdUp: up, camera: { padId: G29, button: -1, hat: { axis: 9, dir: 'up' } } } } });
    assert.deepEqual(saved.wheel.buttons.mfdUp, up);
    assert.equal(saved.wheel.buttons.camera?.hat?.split, undefined);
    // Auto-setup pre-binds the D-pad on the two axes
    const auto = autoConfigureWheel([g29()], DEFAULT_WHEEL_SETTINGS)?.buttons;
    assert.deepEqual(auto?.mfdUp, up);
    assert.deepEqual(auto?.mfdNext, { padId: G29, button: -1, hat: { axis: 4, dir: 'right', split: true } });
    assert.deepEqual(auto?.shiftUp, { padId: G29, button: 4 });
    // Calibration: pressing the D-pad never takes a pedal's place; the throttle still does
    const base = snapshotAxes([g29()]);
    assert.equal(strongestAxisChange(base, [g29(0, -1)])?.delta, 0, 'the hat axes moved, nothing else');
    assert.equal(strongestAxisChange(base, [g29(0, -1, [], -1)])?.axis, 2);
  } finally {
    setSplitHatsForTests(null);
    resetObservedHatAxesForTests();
  }
});
check('Android: a controller Chrome lays out without the standard mapping (a handheld\'s own) is a controller, not a wheel; sim gear stays as reported', () => {
  const ANDROID = 'Mozilla/5.0 (Linux; Android 13; AYN Odin2 Portal) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Mobile Safari/537.36';
  assert.equal(browserLaysOutPads(ANDROID), true);
  assert.equal(browserLaysOutPads('Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Safari/537.36'), false);
  assert.equal(browserLaysOutPads('Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Safari/537.36'), false);
  assert.equal(browserLaysOutPads('Mozilla/5.0 (Windows NT 10.0; Win64; x64; Xbox; Xbox Series X) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Safari/537.36 Edg/142.0.0.0'), false);
  // A handheld's built-in pad, laid out with the triggers at 6 and 7 but no mapping: as reported it was a wheel
  const odin = pad('Odin Controller', '', [0.3, 0, 0, 0], [0], { 7: 0.6, 6: 0.2 });
  assert.equal(isLikelyWheel(odin), true, 'as reported');
  const laid = withBrowserLayout(odin, true);
  assert.equal(laid.mapping, 'standard');
  assert.equal(laid.id, odin.id);
  assert.equal(laid.axes, odin.axes);
  assert.equal(laid.buttons, odin.buttons);
  assert.equal(isLikelyWheel(laid), false);
  assert.equal(withBrowserLayout(odin, false), odin, 'elsewhere the layout is the device\'s own');
  // Read as a controller: the stick through the steering assist, the triggers, the player's own buttons
  const f = new DeviceInputReader().read([laid], { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS }, 1 / 60);
  assert.equal(f.source, 'controller');
  near(f.padSteer!, 0.3);
  assert.equal(f.analogSteer, undefined);
  near(f.throttle, 0.6);
  assert.ok(f.boostHeld, 'A boosts in the bumper layout');
  // Wheels, pedals and short devices keep what the browser said
  const g29 = pad('Logitech G29 Driving Force Racing Wheel', '', [0, 1, 1, 1]);
  assert.equal(withBrowserLayout(g29, true), g29);
  const pedals = pad('Heusinkveld Sim Pedals Sprint', '', [0, 0, 0]);
  assert.equal(withBrowserLayout(pedals, true), pedals);
  const short = { ...odin, buttons: odin.buttons.slice(0, 12) };
  assert.equal(withBrowserLayout(short, true), short);
  const std = pad('Xbox Wireless Controller', 'standard', [0, 0, 0, 0]);
  assert.equal(withBrowserLayout(std, true), std);
  // connectedPads applies it from the user agent
  const had = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  const navWith = (userAgent: string) =>
    Object.defineProperty(globalThis, 'navigator', { configurable: true, value: { userAgent, getGamepads: () => [odin, null] } });
  try {
    navWith(ANDROID);
    assert.equal(connectedPads()[0]?.mapping, 'standard');
    navWith('Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Safari/537.36');
    assert.equal(connectedPads()[0], odin);
  } finally {
    if (had) Object.defineProperty(globalThis, 'navigator', had);
    else delete (globalThis as { navigator?: unknown }).navigator;
  }
});
check('nothing plugged in: connectedPads builds no list, and two of a kind still get their own ids', () => {
  const had = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  const DESKTOP = 'Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/142.0.0.0 Safari/537.36';
  const navWith = (getGamepads: () => (unknown | null)[]) =>
    Object.defineProperty(globalThis, 'navigator', { configurable: true, value: { userAgent: DESKTOP, getGamepads } });
  try {
    // Four empty slots, as Chrome reports them with nothing attached: an empty list, and a fresh one each call
    navWith(() => [null, null, null, null]);
    const none = connectedPads();
    assert.deepEqual(none, []);
    assert.notEqual(none, connectedPads(), 'no caller is ever handed a list another one holds');
    // A pad the browser says has gone is not attached either
    navWith(() => [{ ...pad('Xbox Wireless Controller', 'standard', [0, 0]), connected: false }]);
    assert.deepEqual(connectedPads(), []);
    // One pad comes through as it is, two of a kind get " #2"
    const one = pad('Xbox Wireless Controller', 'standard', [0, 0]);
    navWith(() => [one, null]);
    assert.equal(connectedPads().length, 1);
    assert.equal(connectedPads()[0], one, 'a lone pad keeps the object and the id the browser gave it');
    navWith(() => [one, null, one]);
    const two = connectedPads();
    assert.equal(two.length, 2);
    assert.equal(two[0]?.id, 'Xbox Wireless Controller');
    assert.equal(two[1]?.id, 'Xbox Wireless Controller #2');
  } finally {
    if (had) Object.defineProperty(globalThis, 'navigator', had);
    else delete (globalThis as { navigator?: unknown }).navigator;
  }
});
check('a reader fills its sets again without the frame before it losing what it was handed', () => {
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: rebindPadButton(DEFAULT_PAD_BUTTONS, 'boost', 0) };
  const reader = new DeviceInputReader();
  const boost = pad('Xbox Wireless Controller', 'standard', [0, 0], [0]);
  const nothing = pad('Xbox Wireless Controller', 'standard', [0, 0]);
  // A press is a press once: the set the frame before it was handed is what the edge is measured against
  const first = reader.read([boost], settings, 1 / 60);
  assert.ok(first.pressed.has('boost'));
  assert.ok(first.held?.has('boost'));
  const second = reader.read([boost], settings, 1 / 60);
  assert.ok(second.held?.has('boost'));
  assert.ok(!second.pressed.has('boost'), 'held down is not pressed again');
  assert.notEqual(first.held, second.held, 'a frame never fills the set the frame before it was handed');
  assert.ok(first.held?.has('boost'), 'and that set still reads as it did');
  const third = reader.read([nothing], settings, 1 / 60);
  assert.ok(!third.held?.has('boost'));
  assert.ok(!third.pressed.has('boost'));
  // The drive clears the presses itself when the headset took one: the frame after it still sees a new press
  const fourth = reader.read([boost], settings, 1 / 60);
  assert.ok(fourth.pressed.has('boost'));
  fourth.pressed.clear();
  const fifth = reader.read([nothing], settings, 1 / 60);
  assert.equal(fifth.pressed.size, 0);
  assert.ok(reader.read([boost], settings, 1 / 60).pressed.has('boost'), 'a press after a release is a press again');
});
check('a reader keeps the trigger hysteresis across frames with its sets filled again', () => {
  // RT bound to an action: down past PAD_TRIGGER_PRESS, held until under PAD_TRIGGER_RELEASE, which the frame before
  // it has to remember
  const settings = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: rebindPadButton(DEFAULT_PAD_BUTTONS, 'boost', PAD_THROTTLE_BUTTON) };
  const reader = new DeviceInputReader();
  const trigger = (value: number) => pad('Xbox Wireless Controller', 'standard', [0, 0], [], { [PAD_THROTTLE_BUTTON]: value });
  assert.ok(reader.read([trigger(0.9)], settings, 1 / 60).boostHeld, 'a full pull is down');
  const between = (PAD_TRIGGER_RELEASE + PAD_TRIGGER_PRESS) / 2;
  assert.ok(reader.read([trigger(between)], settings, 1 / 60).boostHeld, 'it holds between the two points once down');
  assert.ok(!reader.read([trigger(0.01)], settings, 1 / 60).boostHeld, 'and lets go under the release point');
  assert.ok(!reader.read([trigger(between)], settings, 1 / 60).boostHeld, 'a pull that never passed the press point is not down');
  assert.ok(reader.read([trigger(0.9)], settings, 1 / 60).boostHeld);
});

check('auto-setup leaves a bound wheel alone; belt wheels get their defaults', () => {
  const bound = { ...DEFAULT_WHEEL_SETTINGS, steer: { padId: 'x', axis: 2, center: 0, invert: true } };
  assert.equal(autoConfigureWheel([pad(MOZA_BASE, '', [0])], bound), null);
  const g29 = autoConfigureWheel([pad('Logitech G29 Driving Force Racing Wheel', '', [0.6])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g29?.type, 'belt_gear');
  assert.equal(g29?.rotationDeg, 900);
  assert.equal(g29?.steer?.center, 0, 'a rim held off-centre is not taken as the centre');
});
check('auto-setup: a Logitech WebHID cannot drive starts on the bridge, others on WebHID; CSL Elite is belt-driven, CSL DD direct', () => {
  const g923 = autoConfigureWheel([pad('G923 Racing Wheel for Xbox One and PC (Vendor: 046d Product: c26e)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g923?.hidFfb, true, 'a HID++ wheel the browser drives (G923 for Xbox) starts on WebHID');
  assert.equal(g923?.ffbEnabled, true);
  assert.equal(g923?.type, 'belt_gear');
  const g920 = autoConfigureWheel([pad('Logitech USB device (Vendor: 046d Product: c262)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g920?.hidFfb, true, 'a G920 known only by its USB ids is a wheel, on WebHID');
  assert.equal(g920?.type, 'belt_gear');
  const g923ps = autoConfigureWheel([pad('G923 Racing Wheel for PlayStation 4 and PC (Vendor: 046d Product: c266)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g923ps?.hidFfb, true, 'the G923 for PlayStation in PC mode (c266) takes the classic Logitech commands: it starts on WebHID');
  assert.equal(g923ps?.type, 'belt_gear');
  const g923psMode = autoConfigureWheel([pad('G923 Racing Wheel for PlayStation and PC (Vendor: 046d Product: c267)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g923psMode?.hidFfb, false, 'the G923 for PlayStation in PlayStation mode (c267) WebHID refuses: the bridge instructions show from the start');
  const gpro = autoConfigureWheel([pad('PRO Racing Wheel (Vendor: 046d Product: c272)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(gpro?.hidFfb, false, 'the G PRO WebHID refuses');
  const g29 = autoConfigureWheel([pad('Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(g29?.hidFfb, true, 'a classic Logitech starts on WebHID, with no bridge to install');
  const pxn = autoConfigureWheel([pad('PXN-V99 Wheel (Vendor: 11ff Product: 3245)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(pxn?.hidFfb, true);
  assert.equal(pxn?.type, 'belt_gear');
  assert.equal(autoConfigureWheel([pad(MOZA_BASE, '', [0])], DEFAULT_WHEEL_SETTINGS)?.hidFfb, true);
  assert.equal(autoConfigureWheel([pad('FANATEC CSL Elite Wheel Base', '', [0])], DEFAULT_WHEEL_SETTINGS)?.type, 'belt_gear');
  assert.equal(autoConfigureWheel([pad('FANATEC CSL DD', '', [0])], DEFAULT_WHEEL_SETTINGS)?.type, 'direct_drive');
});
check('a listed Logitech wheel without "wheel" in its name is recognised by its USB ids (Chrome and Firefox ids)', () => {
  for (const id of ['Driving Force GT (Vendor: 046d Product: c29a)', '046d-c29a-Driving Force GT']) {
    const dfgt = autoConfigureWheel([pad(id, '', [0])], DEFAULT_WHEEL_SETTINGS);
    assert.equal(dfgt?.steer?.padId, id);
    assert.equal(dfgt?.type, 'belt_gear');
    assert.equal(dfgt?.hidFfb, true);
  }
  assert.equal(autoConfigureWheel([pad('Logitech Dual Action (Vendor: 046d Product: c216)', '', [0])], DEFAULT_WHEEL_SETTINGS), null, 'a Logitech gamepad is not a wheel');
});
check('#189 / #144: Thrustmaster TMX / T150 / T500RS are recognised by USB id (e.g. Windows "B67F") as belt wheels; the T150 and TMX start on WebHID, the T500RS on the bridge', () => {
  for (const [id, webHid] of [
    ['B67F (Vendor: 044f Product: b67f)', true],
    ['044f-b67f-B67F', true],
    ['Thrustmaster TMX Racing Wheel', true],
    ['Thrustmaster T150 (Vendor: 044f Product: b677)', true],
    ['Thrustmaster T500RS (Vendor: 044f Product: b65e)', false],
    ['Thrustmaster T500 RS Racing Wheel', false],
    ['Thrustmaster FFB Wheel (Vendor: 044f Product: b65d)', false],
  ] as const) {
    const patch = autoConfigureWheel([pad(id, '', [0])], DEFAULT_WHEEL_SETTINGS);
    assert.ok(patch, id);
    assert.equal(patch.steer?.padId, id, id);
    assert.equal(patch.type, 'belt_gear', id);
    assert.equal(patch.rotationDeg, 900, id);
    assert.equal(patch.hidFfb, webHid, webHid ? `${id} starts on WebHID` : `${id} starts on the bridge`);
  }
  const t300 = autoConfigureWheel([pad('B66E (Vendor: 044f Product: b66e)', '', [0])], DEFAULT_WHEEL_SETTINGS);
  assert.equal(t300?.type, 'belt_gear');
  assert.equal(t300?.hidFfb, true, 'a WebHID-supported Thrustmaster base (T300RS) still starts on WebHID');
  assert.equal(autoConfigureWheel([pad('T-LCM Pedals (Vendor: 044f Product: b371)', '', [0])], DEFAULT_WHEEL_SETTINGS), null, 'pedals are not a wheel');
});
check('Logitech G920 POV hat-switch D-pad: decoding, capture, rebinding, persistence, calibration safety, and auto-setup', () => {
  resetObservedHatAxesForTests();
  const G920_ID = 'Logitech G920 Driving Force Racing Wheel (Vendor: 046d Product: c262)';
  const g920Axes = (hatVal: number, steer = 0) => [steer, 1, 1, 1, 0, 0, 0, 0, 0, hatVal];
  const g920 = (hatVal: number, pressed: number[] = [], steer = 0): PadLike => ({
    id: G920_ID,
    index: 0,
    mapping: '',
    axes: g920Axes(hatVal, steer),
    buttons: Array.from({ length: 18 }, (_, i) => ({ pressed: pressed.includes(i), value: pressed.includes(i) ? 1 : 0 })),
  });

  // 1. Hat-switch rest sentinels and 8 compass positions
  assert.ok(isHatRestValue(3.285714) && isHatRestValue(1.285714) && !isHatRestValue(0) && !isHatRestValue(-1) && !isHatRestValue(1));
  assert.deepEqual(decodeHatDirections(3.285714), []);
  assert.deepEqual(decodeHatDirections(-1), ['up']);
  assert.deepEqual(decodeHatDirections(-5 / 7), ['up', 'right']);
  assert.deepEqual(decodeHatDirections(-3 / 7), ['right']);
  assert.deepEqual(decodeHatDirections(-1 / 7), ['down', 'right']);
  assert.deepEqual(decodeHatDirections(1 / 7), ['down']);
  assert.deepEqual(decodeHatDirections(3 / 7), ['down', 'left']);
  assert.deepEqual(decodeHatDirections(5 / 7), ['left']);
  assert.deepEqual(decodeHatDirections(1), ['up', 'left']);
  assert.equal(decodeHatCardinal(-1), 'up');
  assert.equal(decodeHatCardinal(-5 / 7), null, 'diagonals do not bind ambiguously during capture');
  assert.equal(decodeHatCardinal(1 / 7), 'down');

  // 2. Auto-detects hat axis at rest and remembers it while pressed; capture detects cardinal press & release
  const restPad = g920(3.285714);
  assert.deepEqual(hatAxesOf(restPad), [9]);
  const prev = snapshotButtons([restPad]);
  assert.equal(anyButtonOrHatDown(prev), false);
  const upPad = g920(-1);
  assert.deepEqual(hatAxesOf(upPad), [9], 'hat axis stays known while held inside [-1, 1]');
  const hit = newlyPressedButton(prev, [upPad]);
  assert.deepEqual(hit, { padId: G920_ID, button: -1, hat: { axis: 9, dir: 'up' } });
  const heldSnap = snapshotButtons([upPad]);
  assert.equal(anyButtonOrHatDown(heldSnap), true);
  assert.equal(newlyPressedButton(heldSnap, [upPad]), null, 'held hat direction does not re-trigger');

  // 3. Rebinding & collision handling + settings persistence round-trip
  let btns = rebindWheelButton(DEFAULT_WHEEL_SETTINGS.buttons, 'mfdUp', hit!);
  assert.ok(sameButtonBinding(btns.mfdUp, hit));
  btns = rebindWheelButton(btns, 'camera', hit!);
  assert.equal(btns.mfdUp, null, 'moving a hat direction clears the old action');
  assert.deepEqual(btns.camera, hit);
  const saved = parsePlayerSettings(JSON.parse(JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, wheel: { ...DEFAULT_WHEEL_SETTINGS, buttons: btns } })));
  assert.deepEqual(saved.wheel.buttons.camera, hit, 'hat binding survives save/load');
  assert.equal(parsePlayerSettings({ wheel: { buttons: { camera: { padId: G920_ID, button: -1, hat: { axis: 9, dir: 'diagonal' } } } } }).wheel.buttons.camera, null, 'invalid hat dir rejected');

  // 4. DeviceInputReader reads hat-bound actions (including diagonals activating both cardinals)
  const auto = autoConfigureWheel([restPad], DEFAULT_WHEEL_SETTINGS);
  assert.ok(auto && auto.buttons);
  assert.deepEqual(auto.buttons.shiftUp, { padId: G920_ID, button: 4 }, 'G920 right paddle');
  assert.deepEqual(auto.buttons.shiftDown, { padId: G920_ID, button: 5 }, 'G920 left paddle');
  assert.deepEqual(auto.buttons.mfdUp, { padId: G920_ID, button: -1, hat: { axis: 9, dir: 'up' } }, 'G920 D-pad auto-bound to MFD');
  assert.deepEqual(auto.buttons.mfdNext, { padId: G920_ID, button: -1, hat: { axis: 9, dir: 'right' } });
  const g920Wheel = { ...DEFAULT_WHEEL_SETTINGS, ...auto };
  const reader = new DeviceInputReader();
  reader.read([restPad], { wheel: g920Wheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  const fUp = reader.read([g920(-1)], { wheel: g920Wheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  assert.ok(fUp.pressed.has('mfdUp') && !fUp.pressed.has('mfdDown'));
  const fDiag = reader.read([g920(3 / 7)], { wheel: g920Wheel, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
  assert.ok(fDiag.pressed.has('mfdDown') && fDiag.pressed.has('mfdPrev'), 'SW diagonal activates down + left');
  assert.ok(buttonBindingDown(g920(-3 / 7), { padId: G920_ID, button: -1, hat: { axis: 9, dir: 'right' } }));

  // 5. Calibration ignores hat-switch axes so bumping D-pad never hijacks steering/pedal calibration
  const base = snapshotAxes([restPad]);
  const calHit = strongestAxisChange(base, [g920(-1, [], 0.2)]);
  assert.equal(calHit?.axis, 0, 'steering axis wins over hat-switch jump from 3.28 to -1');
  resetObservedHatAxesForTests();
});

check('FFB gain and minimum force: continuous through zero, monotonic, sign kept', () => {
  const w = { ffbGain: 1.5, ffbMinForce: 0.1 };
  near(shapeFfbForce(0, w), 0);
  near(shapeFfbForce(0.4, { ffbGain: 1.5, ffbMinForce: 0 }), 0.6);
  near(shapeFfbForce(-0.4, w), -(0.1 + 0.9 * 0.6));
  assert.ok(Math.abs(shapeFfbForce(1e-5, w)) < 1e-3, 'no notch at the centre');
  let prev = 0;
  for (let t = 0.001; t <= 0.7; t += 0.001) {
    const f = shapeFfbForce(t, w);
    assert.ok(f >= prev - 1e-12, `monotonic at ${t}`);
    prev = f;
  }
});
check('FFB force curve: linear at 1, lifts or holds back light forces, leaves |force| > 1 for the clip meter', () => {
  for (const f of [-1.4, -0.7, -0.05, 0, 0.3, 1, 1.6]) assert.equal(applyFfbCurve(f, 1), f);
  // No setting (an older caller) is linear too
  near(shapeFfbForce(0.4, { ffbGain: 1, ffbMinForce: 0 }), shapeFfbForce(0.4, { ffbGain: 1, ffbMinForce: 0, ffbCurve: 1 }));
  near(applyFfbCurve(0.5, 2), 0.25);
  near(applyFfbCurve(-0.5, 2), -0.25);
  near(applyFfbCurve(0.1, 0.5), 1 - 0.9 ** 2);
  near(applyFfbCurve(1.3, 0.5), 1.3);
  near(applyFfbCurve(-2, 2), -2);
  for (const g of [0.5, 0.7, 1.4, 2]) {
    near(applyFfbCurve(1, g), 1);
    // Finite slope at the centre below 1: no notch across zero
    assert.ok(Math.abs(applyFfbCurve(1e-4, g)) < 1e-3, `no notch at ${g}`);
    let prev = 0;
    for (let a = 0.001; a <= 1; a += 0.001) {
      const y = applyFfbCurve(a, g);
      assert.ok(y >= prev - 1e-12, `monotonic at ${a}, curve ${g}`);
      prev = y;
      near(unapplyFfbCurve(y, g), a, 1e-9);
    }
  }
  // Curve before minimum force: the minimum force still lifts the curved value
  near(shapeFfbForce(0.5, { ffbGain: 1, ffbMinForce: 0.1, ffbCurve: 2 }), 0.1 + 0.9 * 0.25);
});
check('FFB soft knee: none up to 100 % strength, then linear to the knee and eased into full force, never past it', () => {
  // Up to 100 % nothing changes, to the bit
  for (const g of [0.5, 1]) {
    assert.equal(ffbKneeStart(g), 1);
    for (const f of [-1, -0.4, 0, 0.3, 0.99, 1]) assert.equal(applyFfbKnee(f, g), f);
    // As shaped before the knee: the curve, then the minimum force
    for (const t of [-1, -0.37, 0.05, 0.61, 1]) {
      const f = applyFfbCurve(t * g, 0.7);
      const u = Math.min(1, Math.abs(f) / 0.02);
      const before = Math.sign(f) * (0.05 * u * u * (3 - 2 * u) + 0.95 * Math.abs(f));
      assert.equal(shapeFfbForce(t, { ffbGain: g, ffbMinForce: 0.05, ffbCurve: 0.7 }), before);
    }
  }
  near(ffbKneeStart(1.25), 0.85);
  near(ffbKneeStart(1.5), FFB_KNEE_FLOOR);
  near(ffbKneeStart(2), FFB_KNEE_FLOOR);
  for (const g of [1.05, 1.5, 2]) {
    const k = ffbKneeStart(g);
    // Below the knee as it was; above it under 1 and still rising, so a bigger load pulls harder (no flat wall)
    near(applyFfbKnee(k * 0.9, g), k * 0.9);
    let prev = 0;
    for (let t = 0.001; t <= 1; t += 0.001) {
      const f = shapeFfbForce(t, { ffbGain: g, ffbMinForce: 0 });
      assert.ok(f < 1, `under full force at ${t}, ${g}`);
      assert.ok(f > prev, `still rising at ${t}, ${g}`);
      prev = f;
      near(unapplyFfbKnee(f, g), t * g, 1e-6);
      near(-shapeFfbForce(-t, { ffbGain: g, ffbMinForce: 0 }), f, 1e-12);
    }
  }
  // 200 %: a GT3 at 0.61 of full at 1 g was a wall from ~0.5 g; now 1 g and 0.5 g differ
  assert.ok(shapeFfbForce(0.61, { ffbGain: 2, ffbMinForce: 0 }) - shapeFfbForce(0.3, { ffbGain: 2, ffbMinForce: 0 }) > 0.05);
});
check('FFB force curve slider: + lifts light forces, the saved exponent keeps its feel and only its number flips', () => {
  assert.equal(ffbCurveSliderValue(1), 0);
  assert.equal(Object.is(ffbCurveSliderValue(1), -0), false, 'no minus zero');
  // A save at the old "+50" (exponent 2: light forces lighter) now reads −50
  assert.equal(ffbCurveSliderValue(2), -50);
  assert.equal(ffbCurveSliderValue(0.5), 50);
  near(ffbCurveFromSlider(50), 0.5);
  near(ffbCurveFromSlider(-50), 2);
  for (let v = -50; v <= 50; v += 5) assert.equal(ffbCurveSliderValue(ffbCurveFromSlider(v)), v);
  // + lifts a light force
  assert.ok(applyFfbCurve(0.1, ffbCurveFromSlider(30)) > 0.1);
  assert.ok(applyFfbCurve(0.1, ffbCurveFromSlider(-30)) < 0.1);
  const curve = ffbFineTuning.find((r) => r.id === 'ffbCurve')!;
  let settings = { ...DEFAULT_PLAYER_SETTINGS, wheel: { ...DEFAULT_PLAYER_SETTINGS.wheel, ffbCurve: 2 } };
  const env = { settings, vehicleModel: 'amg-gt3', update: (fn: (s: typeof settings) => typeof settings) => void (settings = fn(settings)) } as unknown as SettingsEnv;
  assert.equal(curve.read(env), -50);
  curve.write(env, 25 as never);
  near(settings.wheel.ffbCurve, 2 ** -0.5);
});
check('a car with its own strength: Strength and Minimum force edit its own values, the global ones stay; without one they edit the global', () => {
  let settings: PlayerSettings = { ...DEFAULT_PLAYER_SETTINGS, wheel: { ...DEFAULT_PLAYER_SETTINGS.wheel, ffbGain: 0.8, ffbMinForce: 0.03, ffbPerCar: { 'bmw-m1-procar': { gain: 1.4, minForce: 0.06 } } } };
  const env = (vehicleModel: string) =>
    ({ get settings() { return settings; }, vehicleModel, update: (fn: (s: typeof settings) => typeof settings) => void (settings = fn(settings)) }) as unknown as SettingsEnv;
  const minForce = ffbFineTuning.find((r) => r.id === 'ffbMinForce')!;
  const m1 = env('bmw-m1-procar');
  assert.equal(ffbStrength.read(m1), 1.4);
  assert.equal(minForce.read(m1), 0.06);
  ffbStrength.write(m1, 1.6);
  minForce.write(m1, 0.08 as never);
  assert.deepEqual(settings.wheel.ffbPerCar['bmw-m1-procar'], { gain: 1.6, minForce: 0.08 });
  assert.equal(settings.wheel.ffbGain, 0.8, 'the global strength stays');
  assert.equal(settings.wheel.ffbMinForce, 0.03);
  assert.ok(String(typeof ffbStrength.hint === 'function' ? ffbStrength.hint(m1) : '').includes('80%'), 'the hint names the global one');
  assert.deepEqual(ffbStrengthFor(settings.wheel, 'bmw-m1-procar'), { ffbGain: 1.6, ffbMinForce: 0.08 }, 'what the car drives with');
  const gt3 = env('amg-gt3');
  assert.equal(ffbStrength.read(gt3), 0.8);
  ffbStrength.write(gt3, 1.1);
  assert.equal(settings.wheel.ffbGain, 1.1);
  assert.equal(settings.wheel.ffbPerCar['amg-gt3'], undefined, 'no car of its own is made');
  assert.equal(ffbStrength.hint === undefined || typeof ffbStrength.hint !== 'function' ? undefined : ffbStrength.hint(gt3), undefined);
});
check('a belt or gear wheel starts with 5 % minimum force; one the player set stays across a type change', () => {
  assert.equal(WHEEL_TYPE_MIN_FORCE.belt_gear, 0.05);
  assert.equal(WHEEL_TYPE_MIN_FORCE.direct_drive, 0);
  assert.equal(wheelTypePatch(DEFAULT_WHEEL_SETTINGS, 'belt_gear').ffbMinForce, 0.05);
  assert.equal(wheelTypePatch({ ...DEFAULT_WHEEL_SETTINGS, type: 'belt_gear', ffbMinForce: 0.05 }, 'direct_drive').ffbMinForce, 0);
  assert.equal(wheelTypePatch({ ...DEFAULT_WHEEL_SETTINGS, ffbMinForce: 0.12 }, 'belt_gear').ffbMinForce, 0.12);
  const g29: PadLike = { id: 'Logitech G29 Driving Force Racing Wheel', index: 0, mapping: '', axes: [0, 0, 0], buttons: [] };
  assert.equal(autoConfigureWheel([g29], DEFAULT_WHEEL_SETTINGS)?.ffbMinForce, 0.05, 'a G29 set up by its id');
  assert.equal(autoConfigureWheel([g29], { ...DEFAULT_WHEEL_SETTINGS, ffbMinForce: 0.1 })?.ffbMinForce, 0.1);
  const dd: PadLike = { id: 'Simucube 2 Pro', index: 0, mapping: '', axes: [0], buttons: [] };
  assert.equal(autoConfigureWheel([dd], DEFAULT_WHEEL_SETTINGS)?.ffbMinForce, 0, 'a direct drive base');
});
check('rev LEDs: off below the range, one more per fifth, all five flashing from the shift point', () => {
  const r: [number, number] = [6200, 7500];
  assert.equal(revLedMask(6000, r, 0), 0);
  assert.equal(revLedMask(6200, r, 0), 0b1);
  assert.equal(revLedMask(6200 + 1300 * 0.45, r, 0), 0b111);
  assert.equal(revLedMask(7499, r, 0), 0b11111);
  assert.equal(revLedMask(7500, r, 0), 0b11111);
  assert.equal(revLedMask(7600, r, 130), 0, 'the flash is off half the time');
  assert.equal(revLedMask(Number.NaN, r, 0), 0);
  assert.equal(revLedMask(9000, [8000, 8000], 0), 0, 'an empty range lights nothing');
});
check('FFB soft lock pushes back past the car steering lock only', () => {
  const half = CAR_WHEEL_LOCK_DEG / 2;
  assert.equal(softLockForce(half - 1), 0);
  assert.equal(softLockForce(-half + 1), 0);
  assert.ok(softLockForce(half + 2) < 0, 'turned right: force to the left');
  assert.ok(softLockForce(-half - 2) > 0);
  near(softLockForce(half + 50), -1);
});
check('per-car steering lock: 360° for Formula cars, 540° for AMG GT3 (steering & soft lock)', () => {
  assert.equal(carWheelLockDeg('lc26'), 360);
  assert.equal(carWheelLockDeg('f12026-car'), 360);
  assert.equal(carWheelLockDeg('amg-gt3'), 540);
  const binding = { padId: 'Simucube 2 Pro', axis: 0, center: 0, invert: false };
  // On a 900° wheel turned 180° right (raw = +0.4): full lock (+1.0) in F1, 180/270 = 0.667 in AMG GT3
  near(wheelSteerValue(0.4, binding, 900, 0, carWheelLockDeg('lc26')), 1);
  near(wheelSteerValue(0.4, binding, 900, 0, carWheelLockDeg('amg-gt3')), 180 / 270);
  // On a 360° wheel driving the 540° AMG GT3, full physical lock (raw = ±1) still reaches full rack travel (±1)
  near(wheelSteerValue(1.0, binding, 360, 0, carWheelLockDeg('amg-gt3')), 1);
  near(wheelSteerValue(-1.0, binding, 360, 0, carWheelLockDeg('amg-gt3')), -1);
  // Soft lock at 250° right: past lock in F1 (< 0), still inside the 270° half-lock in AMG GT3 (0)
  assert.ok(softLockForce(250, carWheelLockDeg('lc26')) < 0);
  assert.equal(softLockForce(250, carWheelLockDeg('amg-gt3')), 0);
  assert.ok(softLockForce(330, carWheelLockDeg('amg-gt3')) < 0);
});
check("a player's steering lock quickens the rack, never slows it, and loads from saved settings", () => {
  const binding = { padId: 'Simucube 2 Pro', axis: 0, center: 0, invert: false };
  const locks = { 'amg-gt3': 400 };
  assert.equal(carWheelLockDeg('amg-gt3', locks), 400);
  assert.equal(carWheelLockDeg('lc26', locks), 360);
  assert.equal(carWheelLockDeg('amg-gt3', { 'amg-gt3': 800 }), 540, 'slower than the real car: ignored');
  assert.equal(carWheelLockDeg('amg-gt3', { 'amg-gt3': 90 }), 540, 'below the minimum: ignored');
  // 200° right on a 900° wheel (raw 0.4444): full lock on the 400° GT3 rack, 200/270 on the real one
  near(wheelSteerValue(200 / 450, binding, 900, 0, carWheelLockDeg('amg-gt3', locks)), 1);
  near(wheelSteerValue(100 / 450, binding, 900, 0, carWheelLockDeg('amg-gt3', locks)), 0.5);
  const parsed = parsePlayerSettings({ wheel: { steerLockPerCar: { 'amg-gt3': 401, bogus: 'x' } } });
  assert.deepEqual(parsed.wheel.steerLockPerCar, { 'amg-gt3': 401 });
  assert.deepEqual(parsePlayerSettings({ wheel: {} }).wheel.steerLockPerCar, {});
});
check('speed-gated minimum force: zero at standstill (<= 1 km/h), full by 6 km/h', () => {
  const w = { ffbGain: 1, ffbMinForce: 0.2 };
  near(shapeFfbForce(0.05, w, 0), 0.05, 1e-6);
  near(shapeFfbForce(0.05, w, 1), 0.05, 1e-6);
  near(shapeFfbForce(0.05, w, 6), shapeFfbForce(0.05, w), 1e-6);
});
check('multi-device calibration prefers physical wheel over vJoy mirror, but binds vJoy-only axes when physical is at rest', () => {
  const vjoy: PadLike = { id: 'vJoy - Virtual Joystick', index: 0, mapping: '', axes: [0], buttons: [] };
  const sc2: PadLike = { id: 'Simucube 2 Pro', index: 1, mapping: '', axes: [0], buttons: [] };
  const base = snapshotAxes([vjoy, sc2]);
  // Both move together (vJoy mirroring physical wheel): physical wins
  const movedVjoy: PadLike = { ...vjoy, axes: [0.6] };
  const movedSc2: PadLike = { ...sc2, axes: [0.45] };
  assert.equal(strongestAxisChange(base, [movedVjoy, movedSc2])?.padId, 'Simucube 2 Pro');
  // vJoy-only pedal moves 0.8 while physical wheel has 0.01 resting noise: vJoy wins
  const vjoyPedal: PadLike = { ...vjoy, axes: [0.8] };
  const noisyWheel: PadLike = { ...sc2, axes: [0.01] };
  const picked = strongestAxisChange(base, [vjoyPedal, noisyWheel]);
  assert.equal(picked?.padId, 'vJoy - Virtual Joystick');
  near(picked!.delta, 0.8);
});
check('touch: a control knows when no finger left on the screen started on it (#287)', () => {
  const pedal = { id: 'pedal' } as unknown as EventTarget;
  const icon = { id: 'icon in the pedal' } as unknown as EventTarget;
  const steer = { id: 'steer' } as unknown as EventTarget;
  const onPedal = (t: EventTarget) => t === pedal || t === icon;
  assert.equal(fingerStillOn([{ target: steer }], onPedal), false, 'only the steering thumb left');
  assert.equal(fingerStillOn([{ target: steer }, { target: icon }], onPedal), true, 'a finger on the pedal');
  assert.equal(fingerStillOn([], onPedal), false, 'no fingers at all');
  assert.equal(fingerStillOn([{ target: null }], onPedal), false);
});
check('pedal calibration: a short-travel load cell (#290) locks and saves, a full pedal saves by itself, a brush waits for Save, a nudge or drift never locks', () => {
  /** The calibrator's pedal frames at 60 fps: what Save would bind (`locked`), and what saved by itself (`saved`) */
  const calibrate = (rest: PadLike[], frames: (ms: number) => PadLike[], untilMs: number) => {
    const base = snapshotAxes(rest);
    let hold: PedalHold | null = null;
    let locked: { padId: string; axis: number; base: number; peak: number } | null = null;
    for (let ms = 0; ms <= untilMs; ms += 16) {
      const pads = frames(ms);
      if (!locked) {
        const found = strongestAxisChange(base, pads);
        const step = pedalLockStep(found, hold, ms);
        hold = step.hold;
        if (found && step.lock) locked = { padId: found.padId, axis: found.axis, base: found.base, peak: found.value };
        continue;
      }
      const value = pads.find((p) => p.id === locked!.padId)!.axes[locked.axis];
      if (Math.abs(value - locked.base) > Math.abs(locked.peak - locked.base)) locked.peak = value;
      if (pedalReleased(locked.base, locked.peak, value)) {
        const saved = { padId: locked.padId, axis: locked.axis, idle: locked.base, full: locked.peak };
        return { locked: saved, saved };
      }
    }
    return { locked: locked && { padId: locked.padId, axis: locked.axis, idle: locked.base, full: locked.peak }, saved: null };
  };
  const pedals = (axes: number[]): PadLike => ({ id: 'Venym Atrax', index: 1, mapping: '', axes, buttons: [] });
  const base = (steer: number): PadLike => ({ id: 'VRS DirectForce Pro Wheel Base', index: 0, mapping: '', axes: [steer], buttons: [] });
  const rest = [base(0), pedals([-1, -1, -1])];
  // The reporter's throttle: rest −1, a full press only −0.85, held about a second, let go
  const press = (ms: number) => (ms < 200 ? -1 + 0.15 * (ms / 200) : ms < 1200 ? -0.85 : -1);
  const atraxRun = calibrate(rest, (ms) => [base(0.004), pedals([press(ms), -1, -1])], 2000);
  const atrax = atraxRun.locked;
  assert.ok(atrax, 'a 0.15 press locks');
  assert.equal(atraxRun.saved, null, 'and waits for Save');
  assert.equal(atrax.padId, 'Venym Atrax');
  assert.equal(atrax.axis, 0);
  near(atrax.full, -0.85, 1e-9);
  near(pedalValue(-0.85, atrax), 1, 1e-9);
  // A full-range pedal locks within a frame of passing 0.2, before any hold
  const full = (ms: number) => (ms < 160 ? -1 + 2 * (ms / 160) : ms < 400 ? 1 : -1);
  const fullHit = pedalLockStep(strongestAxisChange(snapshotAxes(rest), [base(0), pedals([-1, full(32), -1])]), null, 32);
  assert.ok(fullHit.lock, '0.4 of travel locks at once');
  const fullCal = calibrate(rest, (ms) => [base(0), pedals([-1, full(ms), -1])], 1000).saved;
  assert.equal(fullCal?.axis, 1, 'saves by itself');
  near(fullCal!.full, 1, 1e-9);
  // A full-range pedal only brushed (0.08 for 400 ms) locks but does not save a range that ends 4 % into its travel;
  // pressed all the way after that, it saves its whole range
  const brush = (ms: number) => (ms < 400 ? -0.92 : -1);
  const brushed = calibrate(rest, (ms) => [base(0), pedals([-1, brush(ms), -1])], 1000);
  assert.equal(brushed.locked?.axis, 1);
  assert.equal(brushed.saved, null, 'a brush is not saved');
  const thenFull = calibrate(rest, (ms) => [base(0), pedals([-1, ms < 1000 ? brush(ms) : full(ms - 1000), -1])], 2500).saved;
  near(thenFull!.full, 1, 1e-9);
  // An unbound wheel nudged 0.1 for 200 ms, then back: shorter than the hold, never locks
  const nudge = calibrate(rest, (ms) => [base(ms > 100 && ms < 300 ? 0.1 : 0), pedals([-1, -1, -1])], 1500);
  assert.equal(nudge.locked, null);
  assert.ok(200 < PEDAL_HOLD_MS);
  // Two noisy axes that take turns being strongest at 0.07: never held on one axis, never locks
  const drift = calibrate(rest, (ms) => [base(0), pedals(Math.floor(ms / 16) % 2 ? [-0.93, -0.95, -1] : [-0.95, -0.93, -1])], 1500);
  assert.equal(drift.locked, null);
  // Under the least travel nothing starts a hold
  assert.equal(pedalLockStep({ padId: 'p', axis: 0, base: -1, value: -0.97, delta: 0.03 }, null, 0).hold, null);
});

console.log('Saved settings');
check('corrupt or foreign saves fall back to the defaults', () => {
  assert.deepEqual(parsePlayerSettings(null), DEFAULT_PLAYER_SETTINGS);
  assert.deepEqual(parsePlayerSettings('nope'), DEFAULT_PLAYER_SETTINGS);
  const partial = parsePlayerSettings({ device: 'joystick', assistPreset: 'pro', wheel: { rotationDeg: 99999, steer: { padId: 'x' } } });
  assert.equal(partial.device, 'keyboard');
  assert.equal(partial.assistPreset, 'pro');
  assert.equal(partial.wheel.rotationDeg, 2520);
  assert.equal(partial.wheel.steer, null);
});
check('force feedback and FOV settings are clamped; FOV null means the car default', () => {
  const s = parsePlayerSettings({ cockpitFovDeg: 400, wheel: { ffbEnabled: true, ffbGain: 9, ffbMinForce: -1, ffbKerb: 2, ffbAbs: 'x', ffbInvert: 1 } });
  assert.equal(s.cockpitFovDeg, 90);
  assert.equal(s.wheel.ffbEnabled, true);
  assert.equal(s.wheel.ffbGain, 2);
  assert.equal(s.wheel.ffbMinForce, 0);
  assert.equal(s.wheel.ffbKerb, 1);
  assert.equal(s.wheel.ffbAbs, DEFAULT_WHEEL_SETTINGS.ffbAbs);
  assert.equal(s.wheel.ffbInvert, DEFAULT_WHEEL_SETTINGS.ffbInvert);
  assert.equal(parsePlayerSettings({ cockpitFovDeg: null }).cockpitFovDeg, null);
  assert.equal(parsePlayerSettings({ cockpitFovDeg: 'wide' }).cockpitFovDeg, null);
  assert.equal(parsePlayerSettings({ cockpitFovDeg: 54.6 }).cockpitFovDeg, 55);
});
check('round trip through JSON', () => {
  const s = {
    ...DEFAULT_PLAYER_SETTINGS,
    device: 'wheel' as const,
    keys: rebindKey(DEFAULT_KEY_BINDINGS, 'camera', 0, 'KeyF'),
    wheel: { ...DEFAULT_WHEEL_SETTINGS, steer: { padId: 'Moza R9', axis: 0, center: 0.01, invert: true } },
    liveryId: 'papaya_apex',
    camera: 'cockpit' as const,
    cockpitFovDeg: 48,
  };
  s.wheel = { ...s.wheel, ffbEnabled: true, ffbGain: 0.8, ffbMinForce: 0.05, ffbKerb: 0.6, ffbAbs: 0, ffbInvert: true };
  assert.deepEqual(parsePlayerSettings(JSON.parse(JSON.stringify(s))), s);
});
check('browser library: favourites / recents validated, de-duplicated and capped; older saves get empty lists', () => {
  assert.deepEqual(parsePlayerSettings({}).library, { favorites: { cars: [], circuits: [] }, recent: { cars: [], circuits: [] } });
  assert.deepEqual(parsePlayerSettings({ library: 'x' }).library, DEFAULT_PLAYER_SETTINGS.library);
  const lib = parsePlayerSettings({
    library: {
      favorites: { cars: ['amg-gt3', 'amg-gt3', 7, '', 'bad id', '<x>', 'a'.repeat(65), 'bmw-m4-gt3'], circuits: 'monaco' },
      recent: { cars: Array.from({ length: 40 }, (_, i) => `car${i}`), circuits: ['okayama', null] },
    },
  }).library;
  assert.deepEqual(lib.favorites, { cars: ['amg-gt3', 'bmw-m4-gt3'], circuits: [] });
  assert.equal(lib.recent.cars.length, LIBRARY_RECENT_MAX);
  assert.deepEqual(lib.recent.circuits, ['okayama']);
  const many = parsePlayerSettings({ library: { favorites: { cars: Array.from({ length: 999 }, (_, i) => `c${i}`) } } }).library;
  assert.equal(many.favorites.cars.length, LIBRARY_FAVORITES_MAX);
  // A venue starred through one layout comes off through any of them
  let l = toggleLibraryFavorite(DEFAULT_PLAYER_SETTINGS.library, 'circuits', ['okayama_piper', 'okayama']);
  assert.deepEqual(l.favorites.circuits, ['okayama_piper']);
  l = toggleLibraryFavorite(l, 'circuits', ['okayama', 'okayama_piper']);
  assert.deepEqual(l.favorites.circuits, []);
  // Recents: newest first, no repeats, same object when nothing changes
  let r = pushLibraryRecent(DEFAULT_PLAYER_SETTINGS.library, 'cars', 'amg-gt3');
  r = pushLibraryRecent(r, 'cars', 'bmw-m4-gt3');
  r = pushLibraryRecent(r, 'cars', 'amg-gt3');
  assert.deepEqual(r.recent.cars, ['amg-gt3', 'bmw-m4-gt3']);
  assert.equal(pushLibraryRecent(r, 'cars', 'amg-gt3'), r);
  const s = { ...DEFAULT_PLAYER_SETTINGS, library: r };
  assert.deepEqual(parsePlayerSettings(JSON.parse(JSON.stringify(s))), s);
});
console.log('Steering assist settings');
check('every assist slider is clamped to its range on load, and a broken value takes its default', () => {
  for (const tuningKey of ['padTuning', 'keyboardTuning'] as const) {
    const low = parsePlayerSettings({ [tuningKey]: Object.fromEntries(ASSIST_SLIDERS.map((s) => [s.key, s.min - 100])) })[tuningKey];
    const high = parsePlayerSettings({ [tuningKey]: Object.fromEntries(ASSIST_SLIDERS.map((s) => [s.key, s.max + 100])) })[tuningKey];
    const broken = parsePlayerSettings({ [tuningKey]: Object.fromEntries(ASSIST_SLIDERS.map((s) => [s.key, 'x'])) })[tuningKey];
    for (const s of ASSIST_SLIDERS) {
      assert.equal(low[s.key], s.min, `${tuningKey}.${s.key} low`);
      assert.equal(high[s.key], s.max, `${tuningKey}.${s.key} high`);
      assert.equal(broken[s.key], s.default, `${tuningKey}.${s.key} broken`);
      assert.equal(DEFAULT_DEVICE_ASSIST_TUNING[s.key], s.default);
    }
  }
  // The assist reads the same ranges: a value past a slider's end works as the end
  const past = sanitizeAssistTuning({ maxSelfSteerAngleDeg: 90, slipLimitMargin: 1 });
  assert.equal(deviceAssistTuning(past, 'controller').maxSelfSteerAngleDeg, 30);
  assert.deepEqual(deviceAssistTuning({ ...DEFAULT_DEVICE_ASSIST_TUNING, maxSelfSteerAngleDeg: 90 }, 'keyboard'), deviceAssistTuning({ ...DEFAULT_DEVICE_ASSIST_TUNING, maxSelfSteerAngleDeg: 30 }, 'keyboard'));
});
check('steerAssistLevel is gone: a save with it loads the per-device sliders as they are, or their defaults', () => {
  const old = parsePlayerSettings({ steerAssistLevel: 0.9 });
  assert.equal('steerAssistLevel' in old, false);
  assert.deepEqual(old.padTuning, DEFAULT_PLAYER_SETTINGS.padTuning);
  assert.deepEqual(old.keyboardTuning, DEFAULT_PLAYER_SETTINGS.keyboardTuning);
  const own = parsePlayerSettings({ steerAssistLevel: 0.1, keyboardTuning: { selfSteerStrength: 0.7 } });
  assert.equal(own.keyboardTuning.selfSteerStrength, 0.7);
  assert.equal(own.keyboardTuning.dampingStrength, DEFAULT_DEVICE_ASSIST_TUNING.dampingStrength);
});
check("the cars' default assist is the game's for the default settings", () => {
  assert.deepEqual(DEFAULT_STEERING_ASSIST, steeringAssistSettings(DEFAULT_PLAYER_SETTINGS.padTuning, DEFAULT_PLAYER_SETTINGS.keyboardTuning));
  // and the keyboard's default ramp times are the assist's reference ones
  assert.equal(DEFAULT_STEERING_ASSIST.keyboard.riseScale, 1);
  assert.equal(DEFAULT_STEERING_ASSIST.keyboard.returnScale, 1);
});
check('each settings card resets exactly the fields it shows', () => {
  const assistKeys = ASSIST_SLIDERS.map((s) => s.key);
  const moved = (t: object, skip: readonly string[] = []) =>
    Object.fromEntries(Object.entries(t).map(([k, v]) => [k, skip.includes(k) ? v : typeof v === 'boolean' ? !v : v + 0.01]));
  const pad = moved(DEFAULT_PAD_TUNING) as typeof DEFAULT_PAD_TUNING;
  const fine = resetPadTuning(pad, PAD_FINE_TUNING_FIELDS, 'sharp');
  for (const k of Object.keys(pad) as (keyof typeof pad)[]) {
    const inCard = (PAD_FINE_TUNING_FIELDS as readonly string[]).includes(k);
    const want = k === 'steeringRate' || k === 'deadzone' ? PAD_SENSITIVITY.sharp[k] : inCard ? DEFAULT_PAD_TUNING[k] : pad[k];
    assert.equal(fine[k], want, `pad fine tuning ${k}`);
  }
  const pausePad = resetPadTuning(pad, PAUSE_PAD_FIELDS, 'smooth');
  assert.equal(pausePad.steeringRate, PAD_SENSITIVITY.smooth.steeringRate);
  assert.equal(pausePad.deadzone, pad.deadzone);
  for (const k of assistKeys) assert.equal(pausePad[k], pad[k]);
  const kb = moved(DEFAULT_KEYBOARD_TUNING) as typeof DEFAULT_KEYBOARD_TUNING;
  for (const fields of [KEYBOARD_FEEL_FIELDS, KEYBOARD_PEDAL_HELP_FIELDS, PAUSE_KEYBOARD_FIELDS]) {
    const r = resetKeyboardTuning(kb, fields);
    for (const k of Object.keys(kb) as (keyof typeof kb)[]) {
      assert.equal(r[k], (fields as readonly string[]).includes(k) ? DEFAULT_KEYBOARD_TUNING[k] : kb[k], `keyboard ${k}`);
    }
  }
  // No card but the assist card owns an assist slider
  for (const fields of [PAD_FINE_TUNING_FIELDS, PAUSE_PAD_FIELDS, KEYBOARD_FEEL_FIELDS, KEYBOARD_PEDAL_HELP_FIELDS, PAUSE_KEYBOARD_FIELDS]) {
    for (const k of fields) assert.ok(!(assistKeys as readonly string[]).includes(k), `${k} belongs to the assist card`);
  }
});
check('presets sit in the sliders\' ranges, match themselves only, and describe their own numbers', () => {
  for (const p of ASSIST_PRESETS) {
    assert.deepEqual(sanitizeAssistTuning(p.tuning), p.tuning, `${p.id} in range`);
    assert.equal(matchingAssistPreset(p.tuning)?.id, p.id);
    for (const s of ASSIST_SLIDERS) {
      const nudged = { ...p.tuning, [s.key]: p.tuning[s.key] + (p.tuning[s.key] + s.step <= s.max ? s.step : -s.step) };
      assert.notEqual(matchingAssistPreset(nudged)?.id, p.id, `${p.id} nudged on ${s.key}`);
    }
    const grip = Math.round(deviceAssistTuning(p.tuning, 'controller').targetSlip * 100);
    assert.ok(assistPresetDetail(p.tuning).includes(`${grip} %`), `${p.id}: ${assistPresetDetail(p.tuning)}`);
  }
  assert.ok(assistPresetDetail(ASSIST_PRESETS[0].tuning, 19.3).endsWith('full lock'));
  assert.ok(assistPresetDetail({ ...DEFAULT_DEVICE_ASSIST_TUNING, maxSelfSteerAngleDeg: 8 }, 19.3).endsWith('8°'));
});
check('pre-fix ffbInvert: true save is reset once on load; post-v2 ffbInvert: true is preserved', () => {
  const store = new Map<string, string>();
  const g = globalThis as unknown as { localStorage?: Storage };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => void store.set(k, v),
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  try {
    const legacy = {
      ...DEFAULT_PLAYER_SETTINGS,
      wheel: { ...DEFAULT_WHEEL_SETTINGS, ffbInvert: true },
    };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(legacy));
    const migrated = loadPlayerSettings();
    assert.equal(migrated.wheel.ffbInvert, false, 'pre-v2 ffbInvert reset to false');
    assert.equal(store.get(FFB_POLARITY_V2_KEY), '1', 'polarity v2 flag stamped');
    savePlayerSettings({ ...migrated, wheel: { ...migrated.wheel, ffbInvert: true } });
    assert.equal(loadPlayerSettings().wheel.ffbInvert, true, 'post-v2 ffbInvert kept');
  } finally {
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
});
check('automatic quality on by default (30 Nov 2026): a desktop save from before moves to on once, a later off is kept, a touch off is kept', () => {
  const store = new Map<string, string>();
  const g = globalThis as unknown as { localStorage?: Storage; window?: unknown };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => void store.set(k, v),
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  try {
    const old = { ...DEFAULT_PLAYER_SETTINGS, graphics: { ...DEFAULT_PLAYER_SETTINGS.graphics, autoQuality: false, quality: 'ultra' as const } };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(old));
    const migrated = loadPlayerSettings();
    assert.equal(migrated.graphics.autoQuality, true, 'a desktop save from before: on');
    assert.equal(migrated.graphics.quality, 'ultra', 'the rest of the graphics kept');
    assert.equal(JSON.parse(store.get(SETTINGS_STORAGE_KEY)!).graphics.autoQuality, true, 'the move is stored');
    assert.equal(store.get(AUTO_QUALITY_ON_V2_KEY), '1', 'the flag is stamped');
    savePlayerSettings({ ...migrated, graphics: { ...migrated.graphics, autoQuality: false } });
    assert.equal(loadPlayerSettings().graphics.autoQuality, false, 'turned off after the move: kept');
    store.clear();
    g.window = { matchMedia: (q: string) => ({ matches: q === '(pointer: coarse)' }) };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(old));
    assert.equal(loadPlayerSettings().graphics.autoQuality, false, 'a touch save with it off (its default was on): kept');
  } finally {
    delete g.window;
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
});
check('belt or gear wheel minimum force (4 Dec 2026): a save still at 0 % moves to 5 % once, a later 0 is kept, direct drive is left alone', () => {
  const store = new Map<string, string>();
  const g = globalThis as unknown as { localStorage?: Storage };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => void store.set(k, v),
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  try {
    const belt = { ...DEFAULT_PLAYER_SETTINGS, wheel: { ...DEFAULT_PLAYER_SETTINGS.wheel, type: 'belt_gear' as const, ffbMinForce: 0, ffbGain: 0.9 } };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(belt));
    const migrated = loadPlayerSettings();
    assert.equal(migrated.wheel.ffbMinForce, 0.05);
    assert.equal(migrated.wheel.ffbGain, 0.9, 'the rest of the wheel kept');
    assert.equal(JSON.parse(store.get(SETTINGS_STORAGE_KEY)!).wheel.ffbMinForce, 0.05, 'the move is stored');
    assert.equal(store.get(FFB_BELT_MIN_FORCE_V1_KEY), '1');
    savePlayerSettings({ ...migrated, wheel: { ...migrated.wheel, ffbMinForce: 0 } });
    assert.equal(loadPlayerSettings().wheel.ffbMinForce, 0, 'set to 0 after the move: kept');
    store.clear();
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(DEFAULT_PLAYER_SETTINGS));
    assert.equal(loadPlayerSettings().wheel.ffbMinForce, 0, 'a direct drive save: left alone');
  } finally {
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
});
check('head movement (4 Dec 2026): Locked by default, a save still on Natural moves to Locked once, a later Natural is kept, the helmet cam keeps it', () => {
  assert.equal(DEFAULT_PLAYER_SETTINGS.hud.headMovement, 'static', 'a new player starts Locked');
  const store = new Map<string, string>();
  const g = globalThis as unknown as { localStorage?: Storage };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => void store.set(k, v),
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  try {
    const natural = { ...DEFAULT_PLAYER_SETTINGS, hud: { ...DEFAULT_PLAYER_SETTINGS.hud, headMovement: 'natural' as const, radar: false } };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(natural));
    const migrated = loadPlayerSettings();
    assert.equal(migrated.hud.headMovement, 'static');
    assert.equal(migrated.hud.radar, false, 'the rest of the HUD kept');
    assert.equal(JSON.parse(store.get(SETTINGS_STORAGE_KEY)!).hud.headMovement, 'static', 'the move is stored');
    assert.equal(store.get(HEAD_LOCKED_V1_KEY), '1');
    savePlayerSettings({ ...migrated, hud: { ...migrated.hud, headMovement: 'natural' } });
    assert.equal(loadPlayerSettings().hud.headMovement, 'natural', 'set to Natural after the move: kept');
    store.clear();
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify({ ...natural, hud: { ...natural.hud, helmetCam: true } }));
    assert.equal(loadPlayerSettings().hud.headMovement, 'natural', 'a save with the helmet cam on: left on Natural');
  } finally {
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
});
check('a touch screen starts on Medium graphics until the player picks; a saved preset is kept', () => {
  const store = new Map<string, string>();
  const g = globalThis as unknown as { localStorage?: Storage; window?: unknown };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => void store.set(k, v),
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  g.window = { matchMedia: (q: string) => ({ matches: q === '(pointer: coarse)' }) };
  try {
    assert.equal(defaultGraphicsSettings().quality, 'medium');
    assert.equal(loadPlayerSettings().graphics.quality, 'medium', 'first visit');
    assert.equal(parsePlayerSettings({}).graphics.quality, 'medium', 'a save without graphics');
    assert.equal(parsePlayerSettings({ graphics: { quality: 'epic', renderScale: 0.8 } }).graphics.quality, 'medium', 'an unknown preset');
    assert.equal(parsePlayerSettings({ graphics: { quality: 'ultra' } }).graphics.quality, 'ultra', 'a saved Ultra is kept');
    assert.equal(parsePlayerSettings({ graphics: { quality: 'high' } }).graphics.quality, 'high', 'a saved High is kept');
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify({ ...DEFAULT_PLAYER_SETTINGS, graphics: { ...DEFAULT_PLAYER_SETTINGS.graphics, quality: 'low' } }));
    assert.equal(loadPlayerSettings().graphics.quality, 'low', 'a saved Low is kept');
    assert.equal(resetAllSettings(loadPlayerSettings()).graphics.quality, 'medium', 'Reset all settings');
    assert.equal(DEFAULT_PLAYER_SETTINGS.graphics.quality, 'high', 'the prerendered defaults stay as they were');
    assert.equal(defaultGraphicsSettings().autoQuality, true, 'automatic quality is on for touch screens');
    assert.equal(defaultGraphicsSettings().fpsCap, 0, 'the frame rate is the screen\'s on touch screens too');
    assert.equal(parsePlayerSettings({ graphics: { quality: 'high' } }).graphics.autoQuality, true, 'a save from before it takes the device default');
    assert.equal(parsePlayerSettings({ graphics: { autoQuality: false, fpsCap: 30 } }).graphics.autoQuality, false, 'a saved off is kept');
    assert.equal(parsePlayerSettings({ graphics: { fpsCap: 30 } }).graphics.fpsCap, 30, 'a saved 30 fps is kept');
    assert.equal(parsePlayerSettings({ graphics: { fpsCap: 60 } }).graphics.fpsCap, 60, 'a saved 60 fps is kept');
    assert.equal(parsePlayerSettings({ graphics: { fpsCap: 90 } }).graphics.fpsCap, 90, 'a saved 90 fps is kept');
    assert.equal(parsePlayerSettings({ graphics: { fpsCap: 120 } }).graphics.fpsCap, 120, 'a saved 120 fps is kept');
    assert.equal(parsePlayerSettings({ graphics: { fpsCap: 45 } }).graphics.fpsCap, 0, 'an unknown cap is none');
  } finally {
    delete g.window;
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
  assert.equal(defaultGraphicsSettings().quality, 'high', 'no touch screen (or no window): High');
  assert.equal(defaultGraphicsSettings().autoQuality, true, 'no touch screen: automatic quality on too (30 Nov 2026)');
  assert.equal(DEFAULT_PLAYER_SETTINGS.graphics.autoQuality, true, 'the prerendered default: on');
});
check('automatic quality\'s Lowest resolution: 60% by default (the old floor), saved choices kept, odd values snapped', () => {
  const g = globalThis as unknown as { window?: unknown };
  g.window = { matchMedia: (q: string) => ({ matches: q === '(pointer: coarse)' }) };
  try {
    assert.equal(defaultGraphicsSettings().autoQualityMinScale, RENDER_SCALE_FLOOR, 'touch screens: the old floor');
    assert.equal(parsePlayerSettings({ graphics: { quality: 'medium' } }).graphics.autoQualityMinScale, 0.6, 'a touch save from before it');
  } finally {
    delete g.window;
  }
  assert.equal(RENDER_SCALE_FLOOR, 0.6);
  assert.equal(DEFAULT_PLAYER_SETTINGS.graphics.autoQualityMinScale, 0.6, 'the prerendered default');
  assert.equal(defaultGraphicsSettings().autoQualityMinScale, 0.6, 'desktops: the old floor');
  assert.equal(parsePlayerSettings({}).graphics.autoQualityMinScale, 0.6, 'a save without graphics');
  assert.equal(parsePlayerSettings({ graphics: { quality: 'high', autoQuality: true } }).graphics.autoQualityMinScale, 0.6, 'a save from before it');
  for (const v of AUTO_QUALITY_MIN_SCALES) {
    const kept = parsePlayerSettings(JSON.parse(JSON.stringify({ graphics: { autoQualityMinScale: v } }))).graphics.autoQualityMinScale;
    assert.equal(kept, v, `a saved ${v * 100}% is kept`);
  }
  assert.equal(parsePlayerSettings({ graphics: { autoQualityMinScale: 0.72 } }).graphics.autoQualityMinScale, 0.7, '72% snaps to 70%');
  assert.equal(parsePlayerSettings({ graphics: { autoQualityMinScale: 0.3 } }).graphics.autoQualityMinScale, 0.6, 'under the range: 60%');
  assert.equal(parsePlayerSettings({ graphics: { autoQualityMinScale: 4 } }).graphics.autoQualityMinScale, 1, 'over the range: 100%');
  assert.equal(parsePlayerSettings({ graphics: { autoQualityMinScale: '0.8' } }).graphics.autoQualityMinScale, 0.6, 'not a number: the default');
  assert.equal(parsePlayerSettings({ graphics: { autoQualityMinScale: Number.NaN } }).graphics.autoQualityMinScale, 0.6, 'NaN: the default');
});

check('direction test: right then left (left first inverted), zero in the gap and after', () => {
  near(directionTestForce(0.5, false), 0.25);
  near(directionTestForce(0.5, true), -0.25);
  near(directionTestForce(1.15, false), 0);
  near(directionTestForce(1.8, false), -0.25);
  near(directionTestForce(1.8, true), 0.25);
  assert.equal(directionTestForce(DIRECTION_TEST_S, false), 0);
  assert.equal(directionTestForce(-0.1, false), 0);
  for (let t = 0; t < DIRECTION_TEST_S; t += 0.01) assert.ok(Math.abs(directionTestForce(t, false)) <= 0.25 + 1e-9);
});
check('direction test goes through the WebHID sink while it is the output, else the bridge', () => {
  const client = new WheelFfbClient();
  assert.equal(client.test(false), false); // no bridge, no WebHID
  const sent: number[] = [];
  client.hidSink = (f) => sent.push(f);
  assert.equal(client.test(false), true);
  assert.equal(sent.length, 1);
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, ffbEnabled: true, hidFfb: true, ffbMinForce: 0, ffbFilterS: 0 };
  // the game force does not overwrite the test while it runs
  client.update({ speedKmh: 0, ffbTorqueNorm: 1 } as never, wheel, [], 1000, true);
  assert.equal(sent.length, 1);
  client.stop(); // cancels it and zeroes the wheel
  assert.equal(sent.at(-1), 0);
  client.update({ speedKmh: 0, ffbTorqueNorm: 0.5 } as never, wheel, [], 1016, true);
  near(sent.at(-1) as number, 0.5 * wheel.ffbGain, 1e-6);
  client.stop();
});
check('linkHidSink flips sign from WheelFfbClient (+ = right) to WebHidFfb.setForce (- = right in USB PID)', () => {
  const api: HidApiLike = {
    requestDevice: async () => [],
    getDevices: async () => [],
    addEventListener: () => {},
    removeEventListener: () => {},
  };
  const hid = new WebHidFfb(api);
  const hidForces: number[] = [];
  hid.setForce = (f: number) => {
    hidForces.push(f);
  };
  hid.status = { state: 'ready', device: 'MOZA R9 Base', message: null };
  const client = new WheelFfbClient();
  const unlink = linkHidSink(client, hid);
  assert.ok(client.hidSink, 'hidSink wired when ready');
  client.hidSink!(0.5);
  near(hidForces.at(-1) as number, -0.5, 1e-6);
  unlink();
});

check('clearing or rebinding the steering with the wheel plugged in is not an unplug', () => {
  const reader = new DeviceInputReader();
  const steer = { padId: 'DD base', axis: 0, center: 0, invert: false };
  const pads = [pad('DD base', '', [0.1, 0])];
  const bound = { wheel: { ...DEFAULT_WHEEL_SETTINGS, steer }, padButtons: BUMPER_SHIFT_BUTTONS };
  const withSteer = (s: typeof steer | null) => ({ ...bound, wheel: { ...bound.wheel, steer: s } });
  assert.equal(reader.read(pads, bound, 1 / 60).wheelLost, undefined);
  assert.equal(reader.read(pads, withSteer({ ...steer, axis: 1 }), 1 / 60).wheelLost, undefined, 'rebound to another axis');
  assert.equal(reader.read(pads, withSteer(null), 1 / 60).wheelLost, undefined, 'steering cleared');
  assert.equal(reader.read(pads, withSteer({ ...steer, padId: 'Other base' }), 1 / 60).wheelLost, undefined, 'bound to an absent device');
  assert.equal(reader.read(pads, bound, 1 / 60).wheelLost, undefined, 'bound again');
  assert.equal(reader.read([], bound, 1 / 60).wheelLost, true, 'then unplugged: lost');
});
check('a button already held on the device the input switches to is not a press; pressing it again is', () => {
  const reader = new DeviceInputReader();
  const settings = { wheel: { ...DEFAULT_WHEEL_SETTINGS, steer: { padId: 'DD base', axis: 0, center: 0, invert: false } }, padButtons: BUMPER_SHIFT_BUTTONS };
  const xboxHeld = pad('Xbox', 'standard', [0, 0], [5]);
  assert.equal(reader.read([pad('DD base', '', [0]), xboxHeld], settings, 1 / 60).source, 'wheel');
  const switched = reader.read([xboxHeld], settings, 1 / 60);
  assert.equal(switched.source, 'controller');
  assert.ok(!switched.pressed.has('shiftUp'), 'held across the switch: no press');
  reader.read([pad('Xbox', 'standard', [0, 0])], settings, 1 / 60);
  assert.ok(reader.read([xboxHeld], settings, 1 / 60).pressed.has('shiftUp'), 'pressed again: a press');
  // A pad that only appears with a press (the browser hides it until then) still counts from no device at all
  const fresh = new DeviceInputReader();
  const pads = { wheel: DEFAULT_WHEEL_SETTINGS, padButtons: BUMPER_SHIFT_BUTTONS };
  assert.equal(fresh.read([], pads, 1 / 60).source, null);
  assert.ok(fresh.read([xboxHeld], pads, 1 / 60).pressed.has('shiftUp'), 'first press of a pad that just appeared');
});
check('the polarity reset is stored with its flag: a load that no save follows does not lose it', () => {
  const store = new Map<string, string>();
  let failSettingsWrite = false;
  const g = globalThis as unknown as { localStorage?: Storage };
  const prevStorage = g.localStorage;
  g.localStorage = {
    getItem: (k: string) => store.get(k) ?? null,
    setItem: (k: string, v: string) => {
      if (failSettingsWrite && k === SETTINGS_STORAGE_KEY) throw new Error('quota');
      store.set(k, v);
    },
    removeItem: (k: string) => void store.delete(k),
    clear: () => store.clear(),
    key: () => null,
    length: 0,
  };
  try {
    const legacy = { ...DEFAULT_PLAYER_SETTINGS, wheel: { ...DEFAULT_WHEEL_SETTINGS, ffbInvert: true } };
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(legacy));
    assert.equal(loadPlayerSettings().wheel.ffbInvert, false);
    assert.equal(loadPlayerSettings().wheel.ffbInvert, false, 'a second load, with no save between, is still reset');
    assert.equal(JSON.parse(store.get(SETTINGS_STORAGE_KEY) as string).wheel.ffbInvert, false, 'the reset is stored');
    // The settings write failing leaves the flag unstamped, so the next load resets it again
    store.clear();
    store.set(SETTINGS_STORAGE_KEY, JSON.stringify(legacy));
    failSettingsWrite = true;
    assert.equal(loadPlayerSettings().wheel.ffbInvert, false);
    assert.equal(store.get(FFB_POLARITY_V2_KEY), undefined, 'no flag without the stored reset');
  } finally {
    if (prevStorage === undefined) delete g.localStorage;
    else g.localStorage = prevStorage;
  }
});
check('stop() forgets the rim angle and filter: the first frame after it has no damper kick', () => {
  const steer = { padId: 'Wheel', axis: 0, center: 0, invert: false };
  const w = { ...DEFAULT_WHEEL_SETTINGS, ffbEnabled: true, hidFfb: true, ffbMinForce: 0, ffbFilterS: 0, ffbDamping: 0.5, rotationDeg: 900, steer };
  const c = new WheelFfbClient();
  c.hidSink = () => {};
  c.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, w, [pad('Wheel', '', [0])], 1000, true);
  c.stop(); // e.g. the tab was hidden
  c.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, w, [pad('Wheel', '', [0.1])], 1020, true);
  const fresh = new WheelFfbClient();
  fresh.hidSink = () => {};
  fresh.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, w, [pad('Wheel', '', [0.1])], 1020, true);
  near(c.force, fresh.force);
  c.stop();
  fresh.stop();
});
check('the direction test takes the route update() takes: the bridge while WebHID FFB is off, even with the driver ready', () => {
  const c = new WheelFfbClient();
  const sent: number[] = [];
  c.hidSink = (f) => sent.push(f);
  c.update({ speedKmh: 0, ffbTorqueNorm: 0 } as never, { ...DEFAULT_WHEEL_SETTINGS, hidFfb: false }, [], 1000, false);
  sent.length = 0;
  assert.equal(c.test(false), false, 'bridge route (not connected here)');
  assert.equal(sent.length, 0, 'nothing went to the WebHID wheel');
  c.update({ speedKmh: 0, ffbTorqueNorm: 0 } as never, { ...DEFAULT_WHEEL_SETTINGS, hidFfb: true }, [], 1016, false);
  assert.equal(c.test(false), true, 'WebHID route once it is on');
  c.stop();
});
check('bridge socket: replaced is final until FFB goes off and on; a retry after a failure stays "unreachable"', () => {
  const made: FakeSocket[] = [];
  class FakeSocket {
    static OPEN = 1;
    readyState = 0;
    closed = false;
    onopen: (() => void) | null = null;
    onmessage: ((e: { data: unknown }) => void) | null = null;
    onclose: (() => void) | null = null;
    constructor(readonly url: string) {
      made.push(this);
    }
    send() {}
    close() {
      this.closed = true;
      this.readyState = 3;
    }
    open() {
      this.readyState = 1;
      this.onopen?.();
    }
    message(m: object) {
      this.onmessage?.({ data: JSON.stringify(m) });
    }
    drop() {
      this.readyState = 3;
      this.onclose?.();
    }
  }
  const g = globalThis as unknown as { WebSocket?: unknown };
  const prevWs = g.WebSocket;
  g.WebSocket = FakeSocket;
  try {
    const c = new WheelFfbClient();
    const on = { ...DEFAULT_WHEEL_SETTINGS, ffbEnabled: true, hidFfb: false };
    const tick = (ms: number, w = on) => c.update({ speedKmh: 0, ffbTorqueNorm: 0 } as never, w, [], ms, false);
    tick(1000);
    assert.equal(made.length, 1);
    assert.equal(c.status.connection, 'connecting');
    made[0].open();
    assert.equal(c.status.connection, 'connected');
    made[0].message({ type: 'replaced' });
    assert.equal(c.status.connection, 'replaced');
    assert.ok(made[0].closed, 'the replaced socket is let go of');
    made[0].message({ type: 'status', ok: true, device: 'Wheel' });
    made[0].drop();
    assert.equal(c.status.connection, 'replaced', 'a late status or close from it changes nothing');
    tick(7000);
    assert.equal(made.length, 1, 'no new attempt while replaced');
    tick(7016, { ...on, ffbEnabled: false });
    assert.equal(c.status.connection, 'off');
    tick(7032);
    assert.equal(made.length, 2);
    assert.equal(c.status.connection, 'connecting');
    made[1].drop();
    assert.equal(c.status.connection, 'unreachable');
    tick(13000);
    assert.equal(made.length, 3, 'retried after 5 s');
    assert.equal(c.status.connection, 'unreachable', 'the retry keeps the how-to-start help on screen');
    made[2].open();
    assert.equal(c.status.connection, 'connected');
    c.dispose();
    assert.equal(c.status.connection, 'off');
  } finally {
    g.WebSocket = prevWs;
  }
});

check('forces go to the bridge only while force feedback is on, and never while WebHID drives the wheel', () => {
  const sent: string[] = [];
  class FakeSocket {
    static OPEN = 1;
    readyState = 1;
    onopen: (() => void) | null = null;
    onmessage: ((e: { data: unknown }) => void) | null = null;
    onclose: (() => void) | null = null;
    constructor(readonly url: string) {}
    send(m: string) {
      sent.push(m);
    }
    close() {
      this.readyState = 3;
    }
  }
  const g = globalThis as unknown as { WebSocket?: unknown };
  const prevWs = g.WebSocket;
  g.WebSocket = FakeSocket;
  try {
    const c = new WheelFfbClient();
    const forces = () => sent.filter((m) => JSON.parse(m).t === 'f').length;
    const t = { speedKmh: 0, ffbTorqueNorm: 0 } as never;
    const telemetry = { ...DEFAULT_WHEEL_SETTINGS, ffbEnabled: false, telemetryOut: true, hidFfb: false };
    c.update(t, telemetry, [], 1000, false);
    c.update(t, telemetry, [], 1016, false);
    assert.equal(forces(), 0, 'a bridge kept for telemetry is sent no force, so it never opens the wheel');
    c.update(t, { ...telemetry, ffbEnabled: true }, [], 1032, false);
    assert.equal(forces(), 1, 'force feedback on, through the bridge: it gets the force');
    c.hidSink = () => {};
    c.update(t, { ...telemetry, ffbEnabled: true, hidFfb: true }, [], 1048, false);
    assert.equal(forces(), 1, 'WebHID drives the wheel: nothing for the bridge');
  } finally {
    g.WebSocket = prevWs;
  }
});

console.log('Install app');
check('an install is the Home Screen app or an app display mode; fullscreen counts only without a fullscreen element', () => {
  const facts = (modes: string[], extra: { standalone?: boolean; elementFullscreen?: boolean } = {}) => ({
    standalone: extra.standalone,
    displayMode: (mode: string) => modes.includes(mode),
    elementFullscreen: extra.elementFullscreen ?? false,
  });
  assert.equal(installedFrom(facts(['browser'])), false, 'a tab');
  assert.equal(installedFrom(facts(['browser'], { standalone: true })), true, 'iOS Home Screen app');
  assert.equal(installedFrom(facts(['browser'], { standalone: false })), false, 'iOS Safari tab');
  assert.equal(installedFrom(facts(['standalone'])), true);
  assert.equal(installedFrom(facts(['minimal-ui'])), true);
  assert.equal(installedFrom(facts(['fullscreen'])), true, 'Android fullscreen app');
  // The loading screen's tap takes a tab full screen, and Chrome then reports display-mode fullscreen
  assert.equal(installedFrom(facts(['fullscreen'], { elementFullscreen: true })), false, 'a tab the Fullscreen API made full screen');
  assert.equal(installedFrom(facts(['standalone'], { elementFullscreen: true })), true, 'an installed app with a fullscreen element');
});
check('Apple touch devices: iPhone, iPad, iPod, and iPadOS with its Mac user agent; never a Mac or an Android', () => {
  const iphone = 'Mozilla/5.0 (iPhone; CPU iPhone OS 18_0 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/18.0 Mobile/15E148 Safari/604.1';
  const iphoneChrome = 'Mozilla/5.0 (iPhone; CPU iPhone OS 18_0 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) CriOS/130.0.0.0 Mobile/15E148 Safari/604.1';
  const ipadOld = 'Mozilla/5.0 (iPad; CPU OS 12_4 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/12.1.2 Mobile/15E148 Safari/604.1';
  const mac = 'Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/18.0 Safari/605.1.15';
  const android = 'Mozilla/5.0 (Linux; Android 15; Pixel 9) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/130.0.0.0 Mobile Safari/537.36';
  assert.equal(isAppleTouchAgent(iphone, 5), true);
  assert.equal(isAppleTouchAgent(iphoneChrome, 5), true, 'Chrome on iOS installs through Share too');
  assert.equal(isAppleTouchAgent(ipadOld, 5), true);
  assert.equal(isAppleTouchAgent('Mozilla/5.0 (iPod touch; CPU iPhone OS 12_0 like Mac OS X)', 5), true);
  assert.equal(isAppleTouchAgent(mac, 5), true, 'iPadOS asks for the desktop site with a Mac user agent');
  assert.equal(isAppleTouchAgent(mac, 0), false, 'a Mac');
  assert.equal(isAppleTouchAgent(mac, 1), false, 'a Mac reporting one touch point');
  assert.equal(isAppleTouchAgent(android, 5), false);
});
check('Settings > Touch: touch style toggles between sliders and buttons, persists, and falls back on bad saves', () => {
  let settings = DEFAULT_PLAYER_SETTINGS;
  assert.equal(settings.touch.layout, 'sliders', 'default layout is sliders');
  const env = {
    get settings() { return settings; },
    update: (fn: (s: typeof settings) => typeof settings) => void (settings = fn(settings)),
  } as unknown as SettingsEnv;
  touchLayout.write(env, 'buttons');
  assert.equal(settings.touch.layout, 'buttons');
  const roundTripped = parsePlayerSettings(JSON.parse(JSON.stringify(settings)));
  assert.equal(roundTripped.touch.layout, 'buttons');
  const bad = parsePlayerSettings({ touch: { mode: 'on', layout: 'joystick' } });
  assert.equal(bad.touch.layout, 'sliders', 'unknown touch layout falls back to sliders');
  const legacy = parsePlayerSettings({ touch: { mode: 'on', tiltSteer: false, tiltRangeDeg: 30 } });
  assert.equal(legacy.touch.layout, 'sliders', 'older save without layout keeps sliders');
  settings = { ...settings, touch: { ...settings.touch, mode: 'off' } };
  assert.ok(touchLayout.off?.(env), 'touch style is disabled when touch controls are off');
});

/** Manual clock and timers for the WebHID driver and its writer */
function manualClock() {
  let t = 1000;
  let timers: { fn: () => void; at: number }[] = [];
  const deps: FfbDeps = {
    now: () => t,
    setTimer: (fn, ms) => {
      const h = { fn, at: t + ms };
      timers.push(h);
      return h;
    },
    clearTimer: (h) => {
      timers = timers.filter((x) => x !== h);
    },
    sleep: async () => {},
  };
  return {
    deps,
    advance(ms: number) {
      t += ms;
      const due = timers.filter((x) => x.at <= t);
      timers = timers.filter((x) => x.at > t);
      for (const d of due) d.fn();
    },
  };
}
const flush = () => new Promise<void>((resolve) => setImmediate(resolve));
const settle = async () => {
  for (let i = 0; i < 30; i++) await flush();
};

/** A Logitech G29's HID interface (lg4ff's 7-byte output report), its writes logged */
class FakeG29 implements HidDeviceLike {
  opened = false;
  vendorId = 0x046d;
  productId = 0xc24f;
  productName = 'G29';
  collections: readonly HidCollectionLike[] = [
    {
      usagePage: 0x01,
      usage: 0x04,
      outputReports: [
        {
          reportId: 0,
          items: [{ usages: [(0xff00 << 16) | 1], reportSize: 8, reportCount: 7, logicalMinimum: 0, logicalMaximum: 255, isArray: false, isConstant: false }],
        },
      ],
    },
  ];
  log: number[][] = [];
  failSends = false;
  async open() {
    this.opened = true;
  }
  async close() {
    this.opened = false;
  }
  async sendReport(_id: number, data: Uint8Array) {
    this.log.push([...data]);
    if (this.failSends) throw new Error('device vanished');
  }
  async sendFeatureReport() {}
  async receiveFeatureReport(): Promise<DataView> {
    throw new Error('no feature reports');
  }
}

function fakeHidApi(picked: HidDeviceLike[], granted: HidDeviceLike[] = []) {
  let connectListeners = 0;
  const api: HidApiLike = {
    requestDevice: async () => picked,
    getDevices: async () => granted,
    addEventListener: (t) => {
      if (t === 'connect') connectListeners++;
    },
    removeEventListener: (t) => {
      if (t === 'connect') connectListeners--;
    },
  };
  return { api, connectListeners: () => connectListeners };
}

console.log('Mouse buttons (#291)');
{
  const pedalsOn = { mode: 'buttons' as const, buttonShift: false };
  check('the buttons work only with mouse steering, as the pedals or else as the shifts', () => {
    assert.equal(mouseButtonUse(false, { mode: 'buttons', buttonShift: true }), 'none');
    assert.equal(mouseButtonUse(true, { mode: 'off', buttonShift: false }), 'none');
    assert.equal(mouseButtonUse(true, { mode: 'buttons', buttonShift: true }), 'pedals');
    assert.equal(mouseButtonUse(true, { mode: 'height', buttonShift: true }), 'shift');
    assert.equal(mouseButtonUse(true, { mode: 'off', buttonShift: true }), 'shift');
    assert.ok(isMousePedalMode('height') && !isMousePedalMode('pedals') && !isMousePedalMode(1));
  });
  /** MouseEvent.button / buttons */
  const L = 0;
  const R = 2;
  const MID = 1;
  const live = (m: MouseButtons, use: MouseButtonUse = 'pedals') => m.frame(use, true);
  check('pedals: left is the throttle and right the brake, a chord from a pointermove, each let go on its own', () => {
    const m = new MouseButtons();
    live(m);
    m.pointer(L, 1, true);
    let f = live(m);
    assert.ok(f.throttle && !f.brake && f.pedalPressed && !f.shiftUp && !f.shiftDown);
    // The right button pressed with the left held comes as a pointermove: button 2, both down
    m.pointer(R, 3, true);
    f = live(m);
    assert.ok(f.throttle && f.brake);
    m.pointer(-1, 3, true);
    f = live(m);
    assert.ok(f.throttle && f.brake && !f.pedalPressed, 'a plain move presses nothing new');
    m.pointer(L, 2, true);
    f = live(m);
    assert.ok(!f.throttle && f.brake);
    // Let go away from the view (over the HUD) still lets go
    m.pointer(R, 0, false);
    f = live(m);
    assert.ok(!f.throttle && !f.brake);
  });
  check('pedals: a press on the HUD, the middle button or one with the mouse not driving counts for nothing', () => {
    const m = new MouseButtons();
    live(m);
    m.pointer(L, 1, false);
    assert.ok(!live(m).throttle);
    m.pointer(L, 0, false);
    m.pointer(MID, 4, true);
    const f = live(m);
    assert.ok(!f.throttle && !f.brake && !f.pedalPressed);
    const idle = new MouseButtons();
    idle.frame('pedals', false);
    idle.pointer(L, 1, true);
    assert.ok(!idle.frame('pedals', true).throttle, 'a press made while paused never comes back as throttle');
    const none = new MouseButtons();
    none.frame('none', true);
    none.pointer(L, 1, true);
    assert.ok(!none.frame('pedals', true).throttle && !none.left);
  });
  check('pedals: held through a frame boundary the ramp is the throttle and brake keys\' ramp', () => {
    const m = new MouseButtons();
    const k = DEFAULT_KEYBOARD_TUNING;
    const dt = 1 / 60;
    live(m);
    m.pointer(L, 1, true);
    let throttle = 0;
    let key = 0;
    const frames = Math.round(k.throttleRiseS / dt);
    for (let i = 0; i < frames; i++) {
      const f = live(m);
      throttle = rampKeyPedal(throttle, f.throttle ? 1 : 0, dt, k.throttleRiseS, KEY_THROTTLE_FALL_S);
      key = rampKeyPedal(key, 1, dt, k.throttleRiseS, KEY_THROTTLE_FALL_S);
      if (i === Math.floor(frames / 2) - 1) near(throttle, 0.5, 0.05);
    }
    near(throttle, 1);
    assert.equal(throttle, key);
    m.pointer(L, 0, true);
    const one = rampKeyPedal(throttle, live(m).throttle ? 1 : 0, dt, k.throttleRiseS, KEY_THROTTLE_FALL_S);
    near(one, 1 - dt / KEY_THROTTLE_FALL_S);
    // The brake: its rise and its faster fall
    m.pointer(R, 2, true);
    near(rampKeyPedal(0, live(m).brake ? 1 : 0, dt, k.brakeRiseS, KEY_BRAKE_FALL_S), dt / k.brakeRiseS);
    near(rampKeyPedal(1, 0, dt, k.brakeRiseS, KEY_BRAKE_FALL_S), 1 - dt / KEY_BRAKE_FALL_S);
    // Unchanged for the keys: the old inline step (value + clamp(target − value, ±dt / time))
    near(rampKeyPedal(0.2, 0.25, dt, 0.25, 0.1), 0.25);
    near(rampKeyPedal(0, k.halfThrottle, dt, 0.25, 0.1), dt / 0.25);
  });
  check('shifts: left shifts down and right up, once a press, even a click shorter than a frame, never the pedals', () => {
    const m = new MouseButtons();
    live(m, 'shift');
    m.pointer(L, 1, true);
    m.pointer(L, 0, true);
    let f = live(m, 'shift');
    assert.ok(f.shiftDown && !f.shiftUp && !f.throttle && !f.brake && !f.pedalPressed);
    f = live(m, 'shift');
    assert.ok(!f.shiftDown && !f.shiftUp, 'one shift a press');
    m.pointer(R, 2, true);
    f = live(m, 'shift');
    assert.ok(f.shiftUp && !f.shiftDown && !f.brake);
    assert.ok(!live(m, 'shift').shiftUp, 'held, it shifts once');
    m.pointer(R, 0, true);
    m.pointer(R, 2, true);
    assert.ok(live(m, 'shift').shiftUp, 'a fresh press shifts again');
  });
  check('a pause lets go of both, and a held button needs a fresh press after it', () => {
    const m = new MouseButtons();
    live(m);
    m.pointer(L, 1, true);
    m.pointer(R, 3, true);
    assert.ok(live(m).throttle);
    const paused = m.frame('pedals', false);
    assert.ok(!paused.throttle && !paused.brake && !m.left && !m.right);
    m.pointer(-1, 3, true);
    let f = live(m);
    assert.ok(!f.throttle && !f.brake, 'still held after the pause: nothing');
    m.pointer(L, 2, true);
    m.pointer(L, 3, true);
    f = live(m);
    assert.ok(f.throttle && !f.brake);
    // The setting switched (pedals to shifts) lets go too
    f = live(m, 'shift');
    assert.ok(!f.throttle && !m.left && !f.shiftDown);
  });

  /** The window and the document, as the game listens to them */
  const fakePage = () => {
    const win = new EventTarget();
    const doc = Object.assign(new EventTarget(), { pointerLockElement: null as Element | null });
    const m = new MouseButtons();
    const stop = m.listen(win, doc, (t) => t === win);
    const fire = (target: EventTarget, type: string, props: Record<string, unknown> = {}) => {
      const e = Object.assign(new Event(type, { cancelable: true }), props);
      target.dispatchEvent(e);
      return e.defaultPrevented;
    };
    const mouse = (type: string, button: number, buttons: number, pointerType = 'mouse') =>
      fire(win, type, { button, buttons, pointerType });
    return { win, doc, m, stop, fire, mouse };
  };
  check('a window blur and a lost pointer lock let go of the buttons; a fresh press counts again', () => {
    const { win, doc, m, fire, mouse } = fakePage();
    live(m);
    mouse('pointerdown', L, 1);
    assert.ok(live(m).throttle);
    fire(win, 'blur');
    assert.ok(!m.left && !live(m).throttle);
    // Its mouseup went to another window: the move back in still says held, which is no press
    mouse('pointermove', -1, 1);
    assert.ok(!live(m).throttle);
    mouse('pointerdown', L, 1);
    assert.ok(live(m).throttle);
    doc.pointerLockElement = {} as Element;
    fire(doc, 'pointerlockchange');
    assert.ok(m.left, 'gaining the lock keeps it');
    doc.pointerLockElement = null;
    fire(doc, 'pointerlockchange');
    assert.ok(!m.left && !live(m).throttle);
    mouse('pointerdown', R, 2);
    mouse('pointercancel', R, 2);
    assert.ok(!m.right, 'a cancelled pointer lets go');
  });
  check('the context menu: swallowed only while the mouse drives, and for a right press it took (Windows opens it on release)', () => {
    const { win, m, fire, mouse } = fakePage();
    m.frame('pedals', false);
    assert.equal(fire(win, 'contextmenu'), false, 'paused or in a menu: the browser has it');
    live(m);
    assert.equal(fire(win, 'contextmenu'), true);
    mouse('pointerdown', R, 2);
    m.frame('pedals', false);
    mouse('pointerup', R, 0);
    assert.equal(fire(win, 'contextmenu'), true, 'the right press it took, released after a pause');
    assert.equal(fire(win, 'contextmenu'), false, 'and only that one');
    m.frame('none', true);
    assert.equal(fire(win, 'contextmenu'), false, 'the buttons doing nothing: the browser has it');
    // A taken right press whose menu never came (released outside the window), then a right-click on the pause menu
    live(m);
    mouse('pointerdown', R, 2);
    m.frame('pedals', false);
    mouse('pointerdown', R, 2);
    assert.equal(fire(win, 'contextmenu'), false, 'the stale owed menu is dropped by the next right press');
  });
  check('a taken press starts no text selection; a touch or pen pointer is no mouse; stopping removes every listener', () => {
    const { win, m, stop, mouse } = fakePage();
    live(m);
    mouse('pointerdown', L, 1);
    assert.equal(mouse('mousedown', L, 1), true);
    assert.equal(mouse('mousedown', R, 3), false, 'a press it did not take keeps its default');
    mouse('pointerup', L, 0);
    mouse('pointerdown', L, 1, 'touch');
    mouse('pointerdown', L, 1, 'pen');
    assert.ok(!m.left);
    stop();
    mouse('pointerdown', L, 1);
    assert.ok(!m.left);
  });
}

console.log('Mouse pedal settings (#291)');
check('an old save without a mouse pedal choice is Off, with no button shifts', () => {
  const s = parsePlayerSettings({ mouseSteer: true });
  assert.equal(s.mousePedals.mode, 'off');
  assert.equal(s.mousePedals.buttonShift, false);
  assert.equal(parsePlayerSettings({ mousePedals: { enabled: false } }).mousePedals.mode, 'off');
  assert.equal(DEFAULT_PLAYER_SETTINGS.mousePedals.mode, 'off');
});
check('a save from #229 with the height pedals on keeps them', () => {
  const s = parsePlayerSettings({ mouseSteer: true, mousePedals: { enabled: true, travel: 0.5 } });
  assert.equal(s.mousePedals.mode, 'height');
  assert.equal(s.mousePedals.travel, 0.5);
  assert.ok(!('enabled' in s.mousePedals), 'the old field is not carried on');
});
check('the choice and the shifts are kept, and a bad value falls back field by field', () => {
  const kept = parsePlayerSettings({ mousePedals: { mode: 'buttons', buttonShift: true, enabled: true } }).mousePedals;
  assert.equal(kept.mode, 'buttons');
  assert.equal(kept.buttonShift, true);
  const bad = parsePlayerSettings({ mousePedals: { mode: 'pedals', buttonShift: 'yes', travel: 9, deadzone: -1 } }).mousePedals;
  assert.equal(bad.mode, 'off');
  assert.equal(bad.buttonShift, false);
  assert.equal(bad.travel, 1);
  assert.equal(bad.deadzone, 0);
  assert.equal(parsePlayerSettings({ mousePedals: { mode: 'pedals', enabled: true } }).mousePedals.mode, 'height');
  assert.equal(parsePlayerSettings({ mousePedals: 'buttons' }).mousePedals.mode, 'off');
});

async function asyncChecks() {
  // Page load with WebHID saved on and no wheel granted: no prompt, no sink, the bridge keeps the force
  let prompted = 0;
  const api: HidApiLike = {
    requestDevice: async () => {
      prompted++;
      return [];
    },
    getDevices: async () => [],
    addEventListener: () => {},
    removeEventListener: () => {},
  };
  const hid = new WebHidFfb(api);
  const client = new WheelFfbClient();
  const unlink = linkHidSink(client, hid);
  assert.equal(await hid.reconnect(), null);
  assert.equal(prompted, 0);
  assert.equal(hid.status.state, 'idle');
  assert.equal(hid.status.message, PAIR_MESSAGE);
  assert.equal(client.hidSink, null);
  assert.equal(client.test(false), false); // bridge route (not connected here)
  unlink();
  passed++;
  console.log('  ok  load without a grant: no prompt, no WebHID sink, bridge fallback');

  // WebHID 150ms watchdog zeroes force when updates stop arriving (e.g. hidden tab or stalled loop)
  const watchdogClient = new WheelFfbClient();
  const watchdogSent: number[] = [];
  watchdogClient.hidSink = (f) => watchdogSent.push(f);
  const wheel = { ...DEFAULT_WHEEL_SETTINGS, ffbEnabled: true, hidFfb: true, ffbMinForce: 0, ffbFilterS: 0 };
  watchdogClient.update({ speedKmh: 50, ffbTorqueNorm: 0.6 } as never, wheel, [], 1000, true);
  assert.ok((watchdogSent.at(-1) ?? 0) > 0, 'non-zero force sent');
  await new Promise((r) => setTimeout(r, HID_WATCHDOG_MS + 40));
  assert.equal(watchdogSent.at(-1), 0, 'watchdog zeroed WebHID force after updates stopped');
  assert.equal(watchdogClient.force, 0);
  passed++;
  console.log('  ok  WebHID 150 ms watchdog zeroes force when frame updates stop');

  // WebHID plays the frame's 500 Hz physics samples out over the next frame, not one value per frame
  {
    const c = new WheelFfbClient();
    const out: number[] = [];
    c.hidSink = (f) => out.push(f);
    const w = { ...wheel, ffbGain: 1, ffbDamping: 0 };
    const samples = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8];
    c.update({ speedKmh: 50, ffbTorqueNorm: 0.8, ffbSubframeSamples: samples } as never, w, [], 1000, true);
    near(out[0], 0.1, 1e-4);
    await new Promise((r) => setTimeout(r, 30));
    c.stop();
    const played = out.slice(0, -1); // the stop's zero last
    assert.ok(played.length >= 4, `samples played out over time (${played.length} writes)`);
    near(played.at(-1) as number, 0.8, 1e-4);
    for (let i = 1; i < played.length; i++) assert.ok(played[i] >= played[i - 1] - 1e-9, 'played in order');
    passed++;
    console.log(`  ok  WebHID plays the 500 Hz samples out over the frame (${played.length} writes in 30 ms)`);
  }

  // The kerb buzz is made on the playback clock: 40 Hz on the wheel, not aliased by the 60 Hz frame rate
  {
    const c = new WheelFfbClient();
    const out: { t: number; f: number }[] = [];
    c.hidSink = (f) => out.push({ t: performance.now(), f });
    const w = { ...wheel, ffbGain: 1, ffbDamping: 0, ffbKerb: 1 };
    const t0 = performance.now();
    while (performance.now() - t0 < 600) {
      c.update({ speedKmh: 100, ffbTorqueNorm: 0.3, wheelSurfaces: ['kerb', 'kerb', 'asphalt', 'asphalt'] } as never, w, [], performance.now(), true);
      await new Promise((r) => setTimeout(r, 16));
    }
    c.stop();
    const v = out.slice(0, -1).filter((s) => s.t - t0 > 100);
    let crossings = 0;
    for (let i = 1; i < v.length; i++) if ((v[i].f - 0.3) * (v[i - 1].f - 0.3) < 0) crossings++;
    const hz = crossings / 2 / ((v.at(-1)!.t - v[0].t) / 1000);
    assert.ok(hz > 30 && hz < 50, `kerb buzz at ${hz.toFixed(1)} Hz`);
    passed++;
    console.log(`  ok  WebHID kerb buzz plays at ${hz.toFixed(1)} Hz (40 Hz synthesised), not aliased to the frame rate`);
  }

  // The grass rumble plays on a straight, with no steering torque to carry it
  {
    const c = new WheelFfbClient();
    const out: number[] = [];
    c.hidSink = (f) => out.push(f);
    const w = { ...wheel, ffbGain: 1, ffbDamping: 0, ffbKerb: 0.5, ffbAbs: 0.5 };
    c.update(
      {
        speedKmh: 80,
        ffbTorqueNorm: 0,
        wheelSurfaces: ['grass', 'asphalt', 'asphalt', 'asphalt'],
        tireSlipRatio: [1.6, 1.5, 0.2, 0.2],
        suspensionTravelMm: [10, 10, 15, 15],
      } as never,
      w,
      [],
      1000,
      true
    );
    await new Promise((r) => setTimeout(r, 20));
    c.update(
      {
        speedKmh: 80,
        ffbTorqueNorm: 0,
        wheelSurfaces: ['grass', 'asphalt', 'asphalt', 'asphalt'],
        tireSlipRatio: [1.6, 1.5, 0.2, 0.2],
        suspensionTravelMm: [25, 10, 15, 15],
      } as never,
      w,
      [],
      1020,
      true
    );
    await new Promise((r) => setTimeout(r, 20));
    c.stop();
    const nonZero = out.slice(0, -1).some((v) => Math.abs(v) > 0.005);
    assert.ok(nonZero, 'the grass rumble plays with no steering torque');
    passed++;
    console.log('  ok  WebHID grass rumble plays on a straight (no steering torque)');
  }

  // Hardware damper integration forwards speed-scaled damper and reduces software damping by 70%
  {
    const fakeApi: HidApiLike = {
      requestDevice: async () => [],
      getDevices: async () => [],
      addEventListener: () => {},
      removeEventListener: () => {},
    };
    const hwHid = new WebHidFfb(fakeApi);
    let lastHwDamper = -1;
    hwHid.hasHardwareDamper = () => true;
    hwHid.setDamper = (coeff: number) => {
      lastHwDamper = coeff;
    };
    hwHid.status = { state: 'ready', device: 'PID Wheel', message: null };

    const cHw = new WheelFfbClient();
    const unlink = linkHidSink(cHw, hwHid);
    const cSoft = new WheelFfbClient();
    cSoft.hidSink = () => {};

    const wDamp = {
      ...wheel,
      ffbGain: 1,
      ffbDamping: 0.5,
      rotationDeg: 900,
      steer: { padId: 'Wheel', axis: 0, center: 0, invert: false },
    };
    cHw.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0])], 1000, true);
    cSoft.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0])], 1000, true);
    cHw.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0.1])], 1020, true);
    cSoft.update({ speedKmh: 100, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0.1])], 1020, true);

    const at100 = lastHwDamper;
    assert.ok(at100 > 0, 'the wheel damps while driving');
    assert.ok(Math.abs(cHw.force) < Math.abs(cSoft.force), 'with the wheel damping, the software damper backs off');
    cHw.update({ speedKmh: 220, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0.1])], 1040, true);
    assert.ok(lastHwDamper > at100, 'the wheel damps more at speed (gyroscopic)');
    cHw.update({ speedKmh: 220, ffbTorqueNorm: 0 } as never, wDamp, [pad('Wheel', '', [0.1])], 1060, false);
    assert.equal(lastHwDamper, 0, 'no damping out of the car');
    cHw.stop();
    cSoft.stop();
    unlink();
    passed++;
    console.log('  ok  WebHID hardware damper: on while driving, rising with speed, off out of the car, software damper backs off');
  }

  // The watchdog zeroes the meter the shell polls along with the force
  {
    const c = new WheelFfbClient();
    c.hidSink = () => {};
    c.update({ speedKmh: 50, ffbTorqueNorm: 0.6 } as never, wheel, [], 1000, true);
    assert.ok(c.meter.force > 0);
    await new Promise((r) => setTimeout(r, HID_WATCHDOG_MS + 40));
    assert.equal(c.meter.force, 0, 'meter force zeroed with the wheel');
    assert.equal(c.meter.clipping, false);
    c.stop();
    passed++;
    console.log('  ok  WebHID watchdog: the polled meter reads zero once it has let go of the wheel');
  }

  // Thrustmaster T300RS (B66E, 1080°, belt/gear, invert ON, curve 0.75) + separate USB PRS 2 Sport pedals:
  // auto-config binds B66E (not pedals), reader merges both devices, and WheelFfbClient streams inverted force to B66E
  {
    const wheelId = 'B66E (Vendor: 044f Product: b66e)';
    const pedalsId = 'PRS 2 Sport Pedals (Vendor: 1209 Product: 9901)';
    const restPads: PadLike[] = [
      pad(pedalsId, '', [0, -1, 1]),
      pad(wheelId, '', [0]),
    ];
    const auto = autoConfigureWheel(restPads, DEFAULT_WHEEL_SETTINGS);
    assert.ok(auto, 'B66E auto-configures even when separate USB pedals appear first');
    assert.equal(auto.type, 'belt_gear');
    assert.equal(auto.ffbEnabled, true);
    assert.equal(auto.hidFfb, true);
    assert.equal(auto.steer?.padId, wheelId);

    const pads: PadLike[] = [
      pad(pedalsId, '', [0, 1, -1]),
      pad(wheelId, '', [0.15]),
    ];

    const wheelSettings = {
      ...DEFAULT_WHEEL_SETTINGS,
      ...auto,
      rotationDeg: 1080,
      throttle: { padId: pedalsId, axis: 1, idle: -1, full: 1 },
      brake: { padId: pedalsId, axis: 2, idle: 1, full: -1 },
      ffbInvert: true,
      ffbCurve: 0.75,
      ffbKerb: 0.35,
      ffbAbs: 0.2,
      ffbSlip: 1,
      ffbDamping: 0,
      ffbFilterS: 0,
      ffbCollisionGuard: true,
    };
    const reader = new DeviceInputReader();
    const frame = reader.read(pads, { wheel: wheelSettings, padButtons: DEFAULT_PAD_BUTTONS }, 1 / 60);
    assert.equal(frame.source, 'wheel');
    assert.ok(frame.analogSteer !== undefined && frame.analogSteer > 0, 'steering read from B66E');
    near(frame.throttle, 1);
    near(frame.brake, 1);

    const b66eWrites: { id: number; data: number[] }[] = [];
    const b66eHid: HidDeviceLike = {
      opened: false,
      vendorId: 0x044f,
      productId: 0xb66e,
      productName: 'B66E',
      collections: [
        {
          usagePage: 0x01,
          usage: 0x04,
          outputReports: [{ reportId: 0x60, items: [{ usages: [0xff000060], reportSize: 8, reportCount: 63, logicalMinimum: 0, logicalMaximum: 255, isArray: false, isConstant: false }] }],
        },
      ],
      async open() {
        this.opened = true;
      },
      async close() {
        this.opened = false;
      },
      async sendReport(id, data) {
        b66eWrites.push({ id, data: [...data] });
      },
      async sendFeatureReport() {},
      async receiveFeatureReport() {
        return new DataView(new ArrayBuffer(0));
      },
    };
    const clock = manualClock();
    const hid = fakeHidApi([b66eHid], [b66eHid]);
    const ffb = new WebHidFfb(hid.api, clock.deps);
    const client = new WheelFfbClient();
    const unlink = linkHidSink(client, ffb);
    assert.equal(await ffb.connect(), 'B66E');
    assert.equal(ffb.status.state, 'ready');
    b66eWrites.length = 0;
    client.update(
      { speedKmh: 120, ffbTorqueNorm: 0.5, rpm: 9000, gear: 3, throttle: 1 } as Parameters<WheelFfbClient['update']>[0],
      wheelSettings,
      pads,
      1000,
      true,
      'lc26'
    );
    await flush();
    const updateWrite = b66eWrites.find((w) => w.id === 0x60 && w.data[0] === 0x00 && w.data[2] === 0x6a && w.data[14] === 0x45);
    assert.ok(updateWrite, 'non-zero constant-force update streamed to B66E while driving with separate pedals');
    const level = (updateWrite.data[3] ?? 0) | ((updateWrite.data[4] ?? 0) << 8);
    const signedLevel = level >= 0x8000 ? level - 0x10000 : level;
    assert.ok(signedLevel > 0, `invert ON flips +0.5 torque through linkHidSink to +level on wire (got ${signedLevel})`);
    client.dispose();
    unlink();
    await ffb.dispose();
    passed++;
    console.log('  ok  T300RS B66E + separate USB PRS 2 Sport pedals: auto-config, input merge, and inverted WebHID FFB stream');
  }

  // ScreenWakeLock: acquires while driving & visible, releases in menus/pause/hidden, re-acquires on visibility, and cancels in-flight on dispose
  {
    assert.equal(shouldHoldWakeLock({ driving: true, visible: true }), true);
    assert.equal(shouldHoldWakeLock({ driving: false, visible: true }), false);
    assert.equal(shouldHoldWakeLock({ driving: true, visible: false }), false);
    let requests = 0;
    let releases = 0;
    let visState = 'visible';
    const docState: { visCb: (() => void) | null } = { visCb: null };
    const makeSentinel = (): WakeLockSentinelLike => {
      let released = false;
      let onRel: (() => void) | null = null;
      return {
        get released() {
          return released;
        },
        async release() {
          if (!released) {
            released = true;
            releases++;
            onRel?.();
          }
        },
        addEventListener(_t, fn) {
          onRel = fn;
        },
        removeEventListener(_t, fn) {
          if (onRel === fn) onRel = null;
        },
      };
    };
    const api = {
      async request() {
        requests++;
        return makeSentinel();
      },
    };
    const doc = {
      get visibilityState() {
        return visState;
      },
      addEventListener(_t: 'visibilitychange', fn: () => void) {
        docState.visCb = fn;
      },
      removeEventListener(_t: 'visibilitychange', fn: () => void) {
        if (docState.visCb === fn) docState.visCb = null;
      },
    };
    const lock = new ScreenWakeLock(api, doc);
    lock.setDesired(true);
    await Promise.resolve();
    assert.equal(requests, 1);
    assert.equal(lock.active, true);
    // Tab hidden releases lock; returning visible re-acquires it
    visState = 'hidden';
    docState.visCb?.();
    assert.equal(releases, 1);
    assert.equal(lock.active, false);
    visState = 'visible';
    docState.visCb?.();
    await Promise.resolve();
    assert.equal(requests, 2);
    assert.equal(lock.active, true);
    // Pause / menu releases lock; dispose detaches visibility listener
    lock.setDesired(false);
    assert.equal(releases, 2);
    assert.equal(lock.active, false);
    lock.dispose();
    assert.equal(docState.visCb, null);

    // Transient rejection and OS-initiated revocation recover cleanly after retry cooldown, and dispose cancels in-flight request
    let tNow = 10_000;
    let attempt = 0;
    const flakyState: {
      inFlightResolve: ((s: WakeLockSentinelLike) => void) | null;
      lastRevoke: (() => void) | null;
    } = { inFlightResolve: null, lastRevoke: null };
    let inFlightReleased = 0;
    const flakyApi = {
      request() {
        attempt++;
        if (attempt === 1) return Promise.reject(new Error('NotAllowedError'));
        if (attempt === 3) {
          return new Promise<WakeLockSentinelLike>((res) => {
            flakyState.inFlightResolve = res;
          });
        }
        let rel = false;
        let onRel: (() => void) | null = null;
        flakyState.lastRevoke = () => {
          rel = true;
          onRel?.();
        };
        return Promise.resolve({
          get released() {
            return rel;
          },
          async release() {
            rel = true;
            onRel?.();
          },
          addEventListener(_t: 'release', fn: () => void) {
            onRel = fn;
          },
        });
      },
    };
    const lock2 = new ScreenWakeLock(flakyApi, doc, () => tNow);
    lock2.setDesired(true); // attempt 1 rejects
    await Promise.resolve();
    await Promise.resolve();
    assert.equal(lock2.active, false);
    lock2.setDesired(true); // inside 2 s cooldown -> throttled
    assert.equal(attempt, 1);
    tNow += 2500;
    lock2.setDesired(true); // attempt 2 succeeds
    await Promise.resolve();
    assert.equal(attempt, 2);
    assert.equal(lock2.active, true);
    // OS revokes sentinel while visible & driving; cooldown expires and setDesired(true) starts attempt 3 (in-flight)
    flakyState.lastRevoke?.();
    assert.equal(lock2.active, false);
    tNow += 2500;
    lock2.setDesired(true);
    assert.equal(attempt, 3);
    // Dispose while attempt 3 is still in-flight -> late sentinel is immediately released
    lock2.dispose();
    flakyState.inFlightResolve?.({
      async release() {
        inFlightReleased++;
      },
      addEventListener() {},
    });
    await Promise.resolve();
    assert.equal(inFlightReleased, 1);

    passed++;
    console.log('  ok  ScreenWakeLock: holds screen awake while driving, recovers after rejection/revocation and cancels in-flight on dispose');
  }
  console.log(`\n${passed} checks passed`);
}
asyncChecks().catch((e) => {
  console.error(e);
  process.exit(1);
});
