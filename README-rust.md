# LibreCorsa — Rust + gpui edition

*Français plus bas.*

A port of LibreCorsa's simulation core to Rust, with a native desktop front end built on
[gpui](https://crates.io/crates/gpui), the UI framework behind the Zed editor. The browser game renders a 3D
scene with Three.js. This edition draws the circuit **from above** on a gpui canvas and keeps the menus, HUD and
visual language from `docs/DESIGN.md`.

![Title screen](crates/librecorsa-app/screenshots/title.png)
![Racing at Volt Club Ring](crates/librecorsa-app/screenshots/race.png)
![Race setup](crates/librecorsa-app/screenshots/setup.png)

## Build and run

```sh
cargo run --release -p librecorsa-app        # the game
cargo test  --release -p librecorsa-core     # 29 physics, AI, race and settings tests
cargo run   --release -p librecorsa-core --example ailap -- lc26 volt_club 60   # an AI lap, printed
```

You need a recent stable Rust toolchain. On Linux you also need the X11/Wayland, xkbcommon and Vulkan development
packages that gpui requires. Without a GPU, Mesa's lavapipe works:
`VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json`.

Settings and garage setups are saved to `$XDG_CONFIG_HOME/librecorsa/settings.json`.

Circuits: the four built-in layouts are always available. Any `track_data.json` found under `public/tracks/<id>/`
or `test-content/tracks/<id>/` (relative to the working directory, the executable, or `$LIBRECORSA_DATA`) is
loaded too.

### Controls (keyboard)

| Key | Action | Key | Action |
|---|---|---|---|
| W / ↑ | Throttle | S / ↓ | Brake |
| A D / ← → | Steer | F / G | Half throttle / half brake |
| E / Q | Shift up / down | C | Clutch |
| Space / Z | Overtake mode · DRS | M / ; | ERS mode |
| L / \\ | Pit limiter | 1 2 · 3 4 | TC − + · ABS − + |
| [ ] | Brake bias | V | Camera (chase / north up / wide) |
| - = | Zoom | R | Racing line |
| H · J | HUD · standings | O | Autopilot |
| Backspace | Restart | I | Controls overlay |
| Esc / P | Pause (reset car, restart, replay, quit) | Enter | Results, once you have finished |

In menus, ↑ ↓ move between rows, ← → change the value, Enter activates, Delete resets a row, Q / E switch car and
Esc goes back. The mouse works everywhere: hovering focuses a row, clicking activates it.

## What is in it

**`crates/librecorsa-core`** has no UI dependency. It holds the simulation:

- **Track model**: samples with width, kerbs, run-off, gravel, walls, banking, grip and racing line. Supports
  projection, surfaces, sectors, straight-mode/DRS zones, grid and pit lane. Also a JSON loader for
  `track_data.json`, a racing-line optimiser and four built-in circuits generated from blueprints.
- **Vehicle physics** following `src/lib/f1-physics-2026.ts`, at 500 Hz with 4 sub-steps:
  - Chassis: body with heave, pitch and roll on four hubs; progressive springs, bump rubbers, droop, anti-roll bars,
    heave element, plank contact; roll centres from the suspension hardpoints.
  - Tyres: Magic Formula fit, carcass relaxation, a 9-node thermal model with the inflation gas, wear, flat spots
    and rain compounds.
  - Aero: ground-effect tables, floor stall, yaw, wake and 2026 Z/X-mode active aero.
  - Power unit and transmission: turbo engine with boost, gearbox with seamless shifts, rev matching, clutch and
    launch control, limited-slip differential.
  - Energy and brakes: ERS with the 2026 speed-dependent deploy limit, a per-lap harvest cap and brake-by-wire
    blending. Carbon and steel brake discs with temperature.
  - Driver aids and track contact: TC, ABS, surface grip and drag, walls, damage.
- **Cars**: the LC26 2026 open-wheeler uses the full `lc26-data.ts` data set. Three cars use estimated data: a GT3,
  a 1979 Procar and a road car.
- **AI**:
  - per-car grip envelope built with load transfer, and a speed profile (forward and backward passes, brake limit);
  - pure-pursuit steering with countersteer and slip limits;
  - racecraft against neighbours, lap-by-lap learning, recovery when stuck, and pit stops in long races.
- **Race sessions**:
  - race, qualifying, time trial and practice;
  - start lights with jump-start penalties, timing checkpoints, sectors and live delta, track-limit warnings and
    penalties;
  - yellow, blue and chequered flags, overtake-mode detection, car-to-car contact, ghost, replay buffer.
- Persistent **settings** and **unit** formatting.

**`crates/librecorsa-app`** is the gpui application:

- **Title screen**, with an AI demo race running behind the menu.
- **Race setup**: car and circuit browsers with live map thumbnails, plus session, laps, opponents, AI skill, grid
  slot, weather, temperature and assists.
- **Garage**: a full setup per car (compound, pressures, camber, aero package, wing trim, ride heights, springs,
  ARBs, differential, brake bias and pressure, ABS, TC, fuel, ERS mode). It shows live downforce, drag and balance
  at 250 km/h.
- **Settings**: driver code, units, keyboard steering curves and ramps, HUD parts, camera.
- **Driving view**: rotating chase camera, north-up and wide cameras. The circuit is drawn with grass, gravel,
  run-off, striped kerbs, edge lines, DRS zones, pit lane, walls, start chequers and sector marks. Cars are drawn
  in their liveries (wheels that steer, wings, cockpit, brake lights, overtake light), with skid marks, a ghost
  and car labels.
- **HUD** (Blade layout):
  - Top left: position, lap and race clock, penalty badge, and standings with gaps, compounds and pit markers.
  - Top right: lap time, delta, last, best and fastest lap, and sector tiles in purple, green or amber.
  - Top centre: start lights, flags, wrong way, race events.
  - Bottom centre: shift-light rev bar, speed, gear tile, pedals, steering, and TC / ABS / limiter / overtake /
    X-mode states.
  - Bottom right: tyres with three bands, core temperature, wear and pressure; brake temperatures; ERS charge,
    deploy and harvest; fuel with laps remaining; brake bias, TC, ABS and damage.
  - Elsewhere: g-meter, input trace, minimap, telemetry panel, controls overlay.
- **Pause menu**, **results** (classification, your laps with sectors) and a **replay viewer** (follow any car,
  scrub, 0.25× to 4×).

## What is not (yet) ported

This is a port of the core and a new 2D front end, not a line-by-line translation of the 440,000-line TypeScript
project. Not ported:

- the Three.js 3D renderer, car models, liveries editor and camera system;
- audio;
- multiplayer and the online services (Cloudflare workers, accounts, leaderboards);
- gamepads, wheels, force feedback, touch controls;
- the website, docs site, Android/Apple shells and launcher;
- the other HUD layouts and the layout editor;
- championship and career modes;
- weather that changes during a session;
- track editor;
- the hosted circuit catalogue. Those circuits load if their `track_data.json` is present locally.

The GT3, Procar and road car use estimated data rather than the TS files' full parameter sets.

---

# LibreCorsa — édition Rust + gpui

Portage du cœur de simulation de LibreCorsa en Rust, avec une interface native construite sur
[gpui](https://crates.io/crates/gpui), le framework d'interface de l'éditeur Zed. Le jeu web affiche une scène 3D
avec Three.js. Cette édition dessine le circuit **vu de dessus** sur un canvas gpui et reprend les menus, le HUD et
la charte de `docs/DESIGN.md`.

## Compiler et lancer

```sh
cargo run --release -p librecorsa-app        # le jeu
cargo test  --release -p librecorsa-core     # 29 tests (physique, IA, course, réglages)
```

Il faut une chaîne Rust stable récente. Sous Linux, il faut aussi les paquets de développement X11/Wayland,
xkbcommon et Vulkan nécessaires à gpui. Sans carte graphique, lavapipe (Mesa) fonctionne :
`VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json`.

Les réglages et les setups du garage sont enregistrés dans `$XDG_CONFIG_HOME/librecorsa/settings.json`.

## Contenu

- **`librecorsa-core`** (sans interface) :
  - modèle de circuit, chargeur `track_data.json` et 4 circuits intégrés ;
  - physique du véhicule à 500 Hz d'après `f1-physics-2026.ts` : suspension, pneus thermiques, aéro à effet de sol
    et mode X 2026, moteur turbo, boîte, embrayage, ERS 2026, freins, aides au pilotage ;
  - quatre voitures, dont la LC26 avec ses données complètes ;
  - IA : profil de vitesse, poursuite pure, apprentissage, arrêts aux stands ;
  - sessions course, qualifs, contre-la-montre et essais, avec feux, pénalités, drapeaux, contacts, fantôme et
    replay ;
  - réglages persistants.
- **`librecorsa-app`** (gpui) : écran titre avec démo IA, préparation de course, garage, réglages, vue de conduite
  avec caméra de poursuite, HUD complet, menu pause, résultats et lecteur de replay. Clavier et souris partout.

## Non porté

Rendu 3D Three.js, audio, multijoueur et services en ligne, manettes, volants et retour de force, contrôles
tactiles, site web, applications mobiles, autres dispositions du HUD, modes championnat et carrière, météo
évolutive, éditeur de circuits, catalogue de circuits hébergés (chargeables s'ils sont présents localement). La GT3,
la Procar et la voiture de route utilisent des données estimées.
