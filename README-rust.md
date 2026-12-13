# LibreCorsa — Rust + gpui edition

*Français plus bas.*

A port of LibreCorsa's simulation core to Rust, with a native desktop front end built on
[gpui](https://crates.io/crates/gpui), the UI framework behind the Zed editor. Like the browser game, it renders
the race in **3D from the cockpit** (or a T-cam or chase camera), with the game's golden-hour lighting, and keeps
the menus, HUD and visual language from `docs/DESIGN.md`. A top-down map view is still there as well.

![Cockpit view](crates/librecorsa-app/screenshots/cockpit.jpg)
![Chase camera](crates/librecorsa-app/screenshots/chase3d.jpg)
![Title screen](crates/librecorsa-app/screenshots/title.png)
![Top-down map view at Volt Club Ring](crates/librecorsa-app/screenshots/race.png)
![Race setup](crates/librecorsa-app/screenshots/setup.png)

## Build and run

```sh
cargo run --release -p librecorsa-app        # the game
cargo test  --release --workspace           # physics, AI, race, settings and 3D geometry tests
cargo run   --release -p librecorsa-core --example ailap -- lc26 volt_club 60   # an AI lap, printed
cargo run   --release -p librecorsa-render3d --example shot -- gt3 highland_sprint 10 /tmp/gt3
                                             # 4 AI cars, 10 s in, rendered to PNG (cockpit, T-cam, chase, side)
```

You need a recent stable Rust toolchain. On Linux you also need the X11/Wayland, xkbcommon and Vulkan development
packages that gpui requires. Without a GPU, Mesa's lavapipe works:
`VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json`.

Settings and garage setups are saved to `$XDG_CONFIG_HOME/librecorsa/settings.json`.

The 3D view picks Vulkan, Metal, DirectX 12 or OpenGL. `WGPU_BACKEND=gl` (or `vulkan`, `metal`, `dx12`) forces
one, and `LIBRECORSA_MSAA=1` turns antialiasing off on slow GPUs. If no GPU adapter can be opened, the game falls
back to the map view. On lavapipe (software rendering) it runs at about 12–16 fps at 1600×900.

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
| [ ] | Brake bias | V | Camera: cockpit → T-cam → chase → map (turning / north up / wide) |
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
- **Settings**: driver code, units, keyboard steering curves and ramps, HUD parts, camera, 3D view on/off, 3D
  resolution (50–100 %) and shadows.
- **3D driving view** (cockpit, T-cam and chase cameras), drawn by `librecorsa-render3d` under the gpui HUD. The
  head moves with the g-forces. On the title screen the AI demo runs in 3D behind the menu.
- **Map view**: turning, north-up and wide top-down cameras. The circuit is drawn with grass, gravel, run-off,
  striped kerbs, edge lines, DRS zones, pit lane, walls, start chequers and sector marks. Cars are drawn in their
  liveries (wheels that steer, wings, cockpit, brake lights, overtake light), with skid marks, a ghost and car
  labels.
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
  scrub, 0.25× to 4×; in 3D too).

**`crates/librecorsa-render3d`** is the 3D renderer, the counterpart of the game's Three.js scene. It is written
on [wgpu](https://wgpu.rs) (WebGPU's native implementation, which runs on Vulkan, Metal, DirectX 12 or OpenGL):

- **How it reaches the screen**: gpui cannot host a foreign GPU surface. The renderer therefore has its own wgpu
  device and draws each frame off screen, reads it back and hands it to gpui as an image, under the HUD. This
  costs a copy per frame, but it keeps the two independent.
- **Pipeline**:
  - HDR (Rgba16Float) with 4× MSAA and reversed-Z depth;
  - a 2048 px sun shadow map with PCF;
  - a procedural sky with clouds and a sun disc, and exponential fog;
  - a post pass with the game's GT7 tone curve (`gt7-curve.ts`), bloom, vignette, sRGB and dither.
- **Lighting**: the game's golden hour (sun at 14°, warm key, sky and ground fill, exposure 1.15). Materials use
  GGX speculars with a sky environment term; car paint has a clearcoat.
- **Circuit**, built from the same track model as the physics:
  - surfaces: asphalt with a rubbered racing line and edge lines, crowned kerbs, painted run-off, gravel, mown
    grass. Their detail comes from the game's surface textures (`public/surface`), embedded in the binary;
  - trackside: barriers and catch fences, start line, grid boxes, DRS lines, pit lane with garages, start gantry
    with working lights, grandstand with crowd, braking boards, trees and hills.
- **Cars**, procedural meshes:
  - the open-wheeler follows the game's `car-builder-2026` (body sections, sidepods, halo, wings, diffuser,
    airbox, mirrors, wishbones, driver);
  - the GT3, Procar and road car share a parametric closed body with greenhouse, interior and, for the GT3, a
    wing (a prototype style is there for future cars);
  - all of them have tyres with the compound's band, wheels that spin and steer, brake lights, and a DRS flap that
    opens;
  - the steering wheel turns, with the driver's forearms, shift lights and gear and speed on its screen.

## What is not (yet) ported

This is a port of the core and a new 2D front end, not a line-by-line translation of the 440,000-line TypeScript
project. Not ported:

- the game's GLB car models and hand-built circuit scenery. Cars and trackside here are procedural meshes,
  close in proportions but simpler in detail;
- in 3D: mirrors that reflect, environment reflections from a real cube map, rain spray, tyre smoke, damage
  shown on the car, night lighting and changing time of day;
- liveries editor;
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
[gpui](https://crates.io/crates/gpui), le framework d'interface de l'éditeur Zed. Comme le jeu web, elle affiche la
course **en 3D depuis le cockpit** (ou en T-cam, ou en caméra de poursuite) avec l'éclairage de fin de journée du
jeu, et reprend les menus, le HUD et la charte de `docs/DESIGN.md`. La vue carte de dessus est toujours là.

## Compiler et lancer

```sh
cargo run --release -p librecorsa-app        # le jeu
cargo test  --release --workspace           # tests physique, IA, course, réglages et géométrie 3D
cargo run   --release -p librecorsa-render3d --example shot -- gt3 highland_sprint 10 /tmp/gt3   # rendus PNG
```

La touche V change de caméra : cockpit → T-cam → poursuite → carte (tournante / nord en haut / large).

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
- **`librecorsa-app`** (gpui) : écran titre avec démo IA en 3D, préparation de course, garage, réglages (dont vue
  3D, résolution 3D et ombres), vue de conduite 3D ou carte, HUD complet, menu pause, résultats et lecteur de
  replay. Clavier et souris partout.
- **`librecorsa-render3d`** (wgpu), l'équivalent de la scène Three.js :
  - **Affichage** : gpui ne sait pas accueillir une surface GPU externe. Le moteur a donc son propre device wgpu.
    Il rend chaque image hors écran, la relit et la passe à gpui comme une image, sous le HUD.
  - **Rendu** :
    - HDR avec MSAA 4× ;
    - ombres du soleil, ciel procédural et brouillard ;
    - courbe de tons GT7 du jeu, bloom et vignettage.
  - **Circuit** : piste avec trajectoire gommée, vibreurs, dégagements, graviers, gazon tondu, barrières et
    grillages, stands, portique de départ avec feux, tribune, panneaux de freinage, arbres et collines.
  - **Voitures** :
    - monoplace d'après `car-builder-2026` (halo, ailerons, pilote) ;
    - carrosserie fermée paramétrique pour les autres ;
    - roues qui tournent et braquent, feux stop, volet DRS ;
    - volant animé avec leds et écran.

## Non porté

Modèles GLB et décors faits main du jeu (ici voitures et décors sont procéduraux, plus simples) ; en 3D :
rétroviseurs, reflets d'environnement réels, gerbes d'eau, fumée, dégâts visibles, nuit et heure qui change ;
éditeur de livrées, audio, multijoueur et services en ligne, manettes, volants et retour de force, contrôles
tactiles, site web, applications mobiles, autres dispositions du HUD, modes championnat et carrière, météo
évolutive, éditeur de circuits, catalogue de circuits hébergés (chargeables s'ils sont présents localement). La GT3,
la Procar et la voiture de route utilisent des données estimées.
