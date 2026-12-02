---
layout: default
title: Hall twin in the browser
---

[Back to all setups](index.html)

# Hall twin in the browser: from scan and photos to a walking robot

The [digital twin page](digital-twin.html) built a scene that is right about **shapes**: boxes and columns
where the walls and tables are. This page is the next step: a clean model of the same hall that also
**looks** like the room, checked against photos, exported to Isaac Sim, and shown in a web page where a
simulated **Unitree G1** walks around on command.

This page lists every tool used and what each one does. Everything here is built and running. It is a
browser animation and a simulation scene. Nothing on this page sends commands to a real robot.

**Try it:** [aivillage-hall-twin.vercel.app](https://aivillage-hall-twin.vercel.app) (works on a phone
too; the microphone button needs Chrome or Edge).

![The viewer from above: the hall with the robot panel on the right and the robot's head-camera view in the corner](img/hall-twin-overview.jpg)

Last updated: 2 December 2026.

---

## The building blocks at a glance

![The pipeline: inputs, the Blender build, and its three outputs](img/hall-twin-pipeline.svg)

| Step | Tool | What it does here |
|---|---|---|
| Measure | LiDAR map (see [navigation](navigation.html)) | Wall positions, roof heights, columns, stair, all in metres |
| Look | Hand-held photos of the room | Colours, decor, posters and signs; also used to check the result |
| Build | **Blender 5.2** run from Python (`bpy`) | One script builds the whole hall from a measurement file |
| Fix | Small JSON and Python files per area of the room | Corrections found by comparing renders with photos |
| Camera match | **OpenCV** `solvePnP` | Places a virtual camera exactly where each photo was taken |
| Textures | **Poly Haven** (CC0) material sets, plus crops of the photos | Concrete floor, painted walls, plaster; posters and signs |
| Export for simulation | **USD** with **UsdPhysics** colliders | The scene file Isaac Sim and Isaac Lab load |
| Check | **Isaac Lab** on a GPU server | Drops and throws balls to prove the colliders are where they should be |
| Render | **Isaac Sim 5.1 RTX** on a laptop with an RTX 4070 | Photo-matched renders, to compare with the photos |
| Export for the web | **glTF / GLB** | One file with the whole hall for the browser |
| Show | **three.js 0.160** | The 3D viewer in the browser |
| Publish | **Vercel** | Hosts the viewer as a static web site |
| Robot | Unitree G1 model (URDF, BSD-3 licence) converted to GLB in Blender | The robot that walks in the viewer |
| Move the robot | Occupancy grid, **A\*** path search, **pure pursuit** | Finds a way around furniture and follows it |
| Talk to it | **Web Speech API** (speech-to-text and text-to-speech in the browser) | Spoken or typed commands in English and German |

---

## 1. One script builds the hall

The whole room comes from one Blender script and one measurement file. Nothing is modelled by hand in the
Blender window. That way the hall can be rebuilt in a minute after any change, and every number is
written down in a file instead of hidden in a model.

* **The measurement file** (`shell_spec.json`) holds the hall in numbers: the outline, the roof profile
  as a list of (y, height) points, column positions, the gallery, the stair, doors and window openings,
  the ducts and the light rows. Most values come from the LiDAR map: wall lines were fitted to tall
  vertical structure (people and furniture stay below about 2 m, so they drop out), with straight-line
  search for the main walls and a **Hough transform** for walls at other angles.
* **The build script** (`build_shell_blend.py`) reads that file and creates every wall, slab and beam as
  a box or a pushed-out profile. Run it without a window:

  ```bash
  blender -b --python build_shell_blend.py -- shell_spec.json furniture.npz hall.blend renders/
  ```

* **Collections** keep the scene tidy: Shell (walls, columns, gallery, stair, roof), Glass, Furniture,
  Lights.
* **Glass** is see-through for cameras but solid for the robot, because a glass wall is a wall.

### Materials and light

| Word | What it is | Here |
|---|---|---|
| **PBR material** | A surface described by colour, roughness and metalness, so it reacts to light like the real thing | Every surface |
| **Texture set** | Matching images for colour, bumps (normal map) and roughness | Concrete, paint, plaster, roof panels from Poly Haven |
| **Box projection** | Laying a texture onto an object from six sides at once, in world metres | No hand-made UV unwrapping needed |
| **Emission** | A surface that gives off light | The neon sign; it glows in the viewer with a bloom effect |
| **Cycles** | Blender's path-tracing renderer | Quick check renders after each build |

Posters, signs and backdrops are cut straight out of the photos: four corners are picked in the photo
and **OpenCV** (`getPerspectiveTransform`) warps the patch into a flat, front-on image at a fixed number
of pixels per metre.

---

## 2. Comparing with photos, and fixing area by area

A model can be right in metres and still look wrong. So every part was compared with photos of the room.

**Matching the camera.** To compare a render with a photo, the virtual camera must stand exactly where the
photographer stood. Pick a handful of points you can see in the photo and know in the model (a column
foot, a door corner) and let OpenCV work out the camera:

```python
ok, rvec, tvec = cv2.solvePnP(points_3d, pixels_2d, K, None, flags=cv2.SOLVEPNP_SQPNP)
```

`K` holds the camera's focal length in pixels (here 1500 px for a 1500 × 2000 photo, about 53° wide).
The result is the camera's position and direction, which go into a small file (`photo_cams.json`) that the
build script turns into Blender cameras. The renders from those cameras line up with the photos.

**Fixing by area.** The room was split into six areas (structure, west, south, east, north, middle). Each
area has its own fix file in `fixes/`:

* `fixes/<area>.json` for simple changes: remove, hide, move or recolour an object, or patch a value in
  the measurement file.
* `fixes/<area>.py` for new objects, with a `build(ctx)` function.

The build runs every fix inside its own error guard, so one broken fix prints `FIX ERROR` and the rest
still build. A name prefix decides physics: `fixc_…` objects get a collider, `fixv_…` objects are
decoration only.

---

## 3. Into Isaac Sim, and proving the colliders

**USD** (Universal Scene Description) is the scene format Isaac Sim reads. The export script writes three
layers:

| File | What it holds |
|---|---|
| `hall_shell.usda` | Geometry, materials, lights and the photo cameras |
| `hall_shell_physics.usda` | On top of the first: every shell and glass mesh becomes a static collider (`PhysicsCollisionAPI`), with a class label for each object |
| `hall_<version>.usda` | The scene to load: both layers, the fitted furniture, and a sky light |

Keeping physics in its own layer means the look can change without touching the collision set-up, and
the other way round.

**The collider check** runs in Isaac Lab without a window on a GPU server. It does two kinds of test:

* **Drops:** a ball is dropped onto every walkable surface (floor, stage, gallery, stair landings). It must
  come to rest at the right height.
* **Throws:** a ball is thrown at glass walls, walls and doors. It must stay on the hall side.

There are 10 drops and 17 throws. All 27 pass.

**Photo-matched renders** come from Isaac Sim's **RTX** renderer on a laptop with an RTX 4070, from the
same cameras as the photos. Two gotchas from this step:

* Blender's light strengths come out far too dark in RTX. The render script multiplies them by a scale
  factor and tries several.
* Metal surfaces (the ducts) look black in RTX if they are fully metallic and there is little to reflect.
  A mix of metal and plain paint looks right.

---

## 4. The hall in a web page

The same Blender file is also exported as one **GLB** file (binary glTF, the "JPEG of 3D"). Textures are
shrunk to 1024 px so the file stays small enough for a phone.

The viewer is a single HTML page using **three.js**, loaded from a public CDN with an import map, so
there is no build step:

| Part | What it does |
|---|---|
| `GLTFLoader` | Loads the hall |
| `OrbitControls` | Drag to orbit, right-drag to pan, scroll to zoom |
| WASD movement | Fly through the room, or walk at the robot's eye height (1.3 m) |
| `UnrealBloomPass` | The glow around the neon sign |
| View buttons | Jump to fixed views, including the photo cameras |
| Roof toggle | Hides roof, trusses and lights to look in from above |

**Publishing:** the page and the GLB are a static site. Vercel serves it from its command-line tool:

```bash
npx vercel@latest deploy --prod --yes
```

A `vercel.json` sets the right content type for `.glb` files.

---

## 5. A G1 that walks on command

The robot in the viewer is an animation in the browser: no physics engine, no real robot. It has three
parts, built separately and then joined.

![The G1 walking to the stage on the command "geh zur Bühne", with the follow camera on; bottom right is what its head camera sees](img/hall-twin-follow.jpg)

### The robot model

* Source: Unitree's G1 **URDF** (the robot description with 29 body joints and hands), BSD-3 licence.
* A Blender script turns it into a GLB: one object per robot link, nested along the joint tree, with
  each joint's axis and limits stored on the object.
* In the browser a small **gait generator** swings hips, knees and ankles in a walking rhythm that speeds
  up with walking speed, turns on the spot, and can wave.
* The **head camera** sits where the real D435i depth camera is. Its view is drawn in a small window in
  the corner: three.js renders the scene a second time into a part of the screen (`setScissor`).

### Finding a way

| Word | What it is | Here |
|---|---|---|
| **Occupancy grid** | A top-down map of the floor split into cells: free or blocked | 5 cm cells. Every part of the hall between 3 cm and 1.6 m height blocks its cells |
| **Inflation** | Growing every obstacle by the robot's radius, so a path through free cells is wide enough for the robot | 0.32 m |
| **A\*** | The standard shortest-path search on a grid | Under 1 ms per path in the browser |
| **Pure pursuit** | A path follower: aim at a point a little way ahead on the path, steer towards it | Aims 0.55 m ahead, walks at up to 0.6 m/s, turns on the spot when the path bends more than 60°, and at the end turns to face the place's view direction |

There are 15 named places (stage, team table, kitchen, entrance, …), each with a position, a direction
to face and a short description in English and German.

### Talking to it

* **Commands** are typed or spoken: "go to the stage", "geh zur Küche", "what do you see?", "turn
  around", "come here", "tour", "stop".
* **The parser** has no language model. It uses word lists and **fuzzy matching** (edit distance) for
  place names, so typos and German spellings with or without umlauts still work. It decides the language
  from the words, and the robot answers in that language. 79 test sentences pass.
* **Speech** uses the browser's built-in **Web Speech API**: speech recognition for the microphone button,
  speech synthesis to read the answers aloud. Both run in the browser; Chrome sends the audio to its own
  speech service.
* **"What do you see?"** shoots a grid of rays from the head camera into the scene (`Raycaster`), counts
  which objects they hit and how far away, and turns the biggest ones into a sentence.
* **Tour:** the robot walks to the places one by one and says a line at each.

---

## How the work was split

The checking and fixing, and the robot, were done by several AI coding agents (Claude Code) working in
parallel, each on its own part:

* **Review:** one agent per area compared photos with renders and listed what did not match.
* **Fixes:** one agent per area wrote that area's fix files. Because every area has its own files, they
  never edited the same file.
* **Robot:** three agents built the robot model, the navigation and the commands at the same time,
  against an agreed interface (what each module takes and returns). The glue code that joins them was
  written last.

Every result was checked before it went in: the collider test in Isaac Lab, renders next to photos, and
the robot tested in a desktop and a phone-sized browser window.

---

## Limits

* The robot is an animation. It never falls, has no physics, and its walk is a generated rhythm, not the
  real controller.
* Some places cannot be reached: the robot is too wide for a narrow gap, so it stops in front and looks
  in.
* Furniture is fitted shapes, not scanned models. Chairs and tables that get moved in the real room stay
  where they were measured.
* Speech recognition depends on the browser. It works in Chrome and Edge, not in every browser.

## Gotchas, in one place

* A camera object and its camera data both have names. Delete both before making a new camera with the
  same name, or the export gets `_001` names.
* Blender light units do not carry over to Isaac Sim RTX. Scale them.
* Box-projected textures do not survive USD or glTF export. The export scripts create real UV
  coordinates at world scale first.
* A three.js scissor render after the main frame must switch scissor testing off again, or the next frame
  only draws into the small window.
* Newer Vercel projects reject old versions of the command-line tool. Use `npx vercel@latest`.
* Browsers and CDNs cache the GLB. Add a version query (`?v=…`) after changing it.
