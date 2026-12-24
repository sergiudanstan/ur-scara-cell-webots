# UR5e + Epson SCARA | Educational kitting-cell simulation

[![CI](https://github.com/sergiudanstan/ur-scara-cell-webots/actions/workflows/ci.yml/badge.svg)](https://github.com/sergiudanstan/ur-scara-cell-webots/actions/workflows/ci.yml)
[![CodeQL](https://github.com/sergiudanstan/ur-scara-cell-webots/actions/workflows/codeql.yml/badge.svg)](https://github.com/sergiudanstan/ur-scara-cell-webots/actions/workflows/codeql.yml)
[![OpenSSF Scorecard](https://api.scorecard.dev/projects/github.com/sergiudanstan/ur-scara-cell-webots/badge)](https://scorecard.dev/viewer/?uri=github.com/sergiudanstan/ur-scara-cell-webots)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Latest release](https://img.shields.io/github/v/release/sergiudanstan/ur-scara-cell-webots)](https://github.com/sergiudanstan/ur-scara-cell-webots/releases/latest)

**[Open the interactive 3D replay](https://sergiudanstan.github.io/ur-scara-cell-webots/) ·
[Download the source release](https://github.com/sergiudanstan/ur-scara-cell-webots/releases/latest)**

An educational Webots R2025a simulation of a collaborative industrial kitting
cell. An infeed conveyor supplies round parts, an Epson SCARA T6 model fills
six-pocket trays, and a UR5e model transfers full trays to an outfeed cart
and replaces them from a magazine. The simulated cycle includes cart
movement, operator activity and virtual interlock/scanner states.

> **Simulation only.** This project is not connected to physical robots or
> a real PLC. The simulated kinematics, cycle, stops, speed overrides,
> guard geometry and scanner fields are illustrative model assumptions.
> They are not validated hardware limits, risk assessments, standards
> compliance, certified safety functions or commissioning instructions.

The interactive browser page is a recorded Webots HTML5 replay, not an
interactive physics simulation or live digital twin. Orbit, pan, zoom and
scrub through one modeled cycle without installing Webots. The page loads
the upstream Cyberbotics viewer, so online playback depends on that service.

A previously published [cycle video](https://github.com/sergiudanstan/ur-scara-cell-webots/releases/tag/v1.0)
is attached to the v1.0 release.

![One cycle: the SCARA fills a tray, the UR5e swaps it, the cart is loaded](docs/cycle.gif)

| SCARA placing a part in the tray | UR5e taking the full tray |
|---|---|
| ![SCARA](docs/scara_place.jpg) | ![UR5e](docs/ur_swap.jpg) |
| **Tray on the outfeed cart** | **Operator in the scanner fields: protective stop** |
| ![cart](docs/ur_cart.jpg) | ![operator](docs/operator.jpg) |

## Quick start

### Browser replay

Open the [GitHub Pages replay](https://sergiudanstan.github.io/ur-scara-cell-webots/).
No Webots installation or hardware is required for viewing; the page loads
Cyberbotics' external HTML5 viewer and the recorded scene/animation assets.

### Local simulation

Use Webots R2025a and Python 3. From an extracted source release or checkout:

```bash
webots worlds/ur_scara_cell.wbt
```

This opens the **virtual** cell only. The Python simulation controllers use
the standard library and Webots' own controller API. The world references
upstream R2025a PROTO assets; first-time model loading may require network access.
No physical robot or PLC connection is part of this demo.

### Offline developer checks

Python and pytest suffice for the mathematical tests:

```bash
python3 -m pytest -q tests
python3 -m compileall -q controllers lib tools tests
```

Run these separately from Webots; no physical controller or simulator
launch is required.

## Layout

![Top view](docs/top.jpg)

The simulated layout parameters are centralised in [`lib/layout.py`](lib/layout.py);
the world generator and virtual controllers consume them. They describe this
model, not recommended dimensions for physical machinery.
The generator reproducibly creates the virtual world from those parameters.

| Item | Model |
|---|---|
| SCARA | `ScaraT6Cell` ([`protos/`](protos/ScaraT6Cell.proto)) derives from the upstream Webots Epson T6-602S model. The local PROTO has explicitly documented simulation modifications; see its header and [third-party notices](THIRD_PARTY_NOTICES.md). These are not verified manufacturer-approved hardware settings. |
| Cobot | `UR5e` (official Webots model), with a tray gripper built for this project: two fingers driven by simulated `LinearMotor` nodes. |
| SCARA tool | Bellows suction cup on the shaft |
| Parts / trays | Ø44 × 35 mm parts and 240 × 160 × 50 mm trays with 6 pockets. The parts and trays are pre-created pools, so the HTML5 export can contain them. |
| Cell | Aluminium work table, belt conveyor with side guides and an end stop, a feeder machine, a mesh guard fence with a door, a magazine for empty trays, an outfeed cart, an operator console, a stack light, and an area scanner. |

## Modeled cycle

The following describes the existing simulation sequence, not a PLC program for real equipment.

1. The **conveyor** carries parts at 0.3 m/s, and they queue up behind the end stop.
   **B1** detects a part at the stop. **B5** detects that the queue is full, which pauses the feeder.
2. The **SCARA** (when **B2** shows a tray at the station and the tray is not full) moves vertically down onto the part, turns the vacuum on, lifts it to the transfer height and places it in the next pocket.
   It then waits above the pick point, which keeps the station clear for the UR5e.
3. The **UR5e** (when the tray is full, **B7** shows the cart docked and the SCARA is clear) runs the tray swap:
   station → cart slot *k* → top of the magazine → station → home.
4. When the **cart is full**, it leaves through the opening.
   Outside the cell an operator empties the trays and refills the magazine, then the cart docks again.

## Modeled interlocks and scanner behavior

These virtual devices illustrate cell coordination and fault handling.

| Simulated device | Modeled behavior |
|---|---|
| Guard door | Virtual motion holds and the simulation latches a fault; closing the door and reset clears it. |
| Conveyor guard tunnel | Geometry represents guarding; no physical reach-distance or standards-compliance assessment is claimed. |
| Emergency-stop input | Virtual robot, belt and cart motion hold; reset is refused while the simulated input remains active. |
| Area scanner fields | A modeled warning region reduces virtual speed and a protective region holds the robots; the simulated sequence can resume after the field clears. |
| Stack light | Illustrates automatic, warning/stopped and fault states. |

The scanner, stop and restart behavior deliberately illustrate the simulator's
logic only. Do not copy the modeled settings or logic into a physical safety
controller or use the results to assess stopping distance or safe separation.

## Virtual controls (local Webots view only)

| Key | Action |
|---|---|
| `E` | Press / release the emergency stop |
| `D` | Open / close the guard door |
| `R` | Reset |
| `P` | Operator walks to the cart opening and back |
| `S` | End-of-cycle stop / restart |

These inputs belong to the virtual Webots scene, not a physical operator panel. The browser replay only plays recorded frames.

## Software architecture

```text
lib/layout.py -> tools/gen_world.py -> worlds/ur_scara_cell.wbt
       |                                     |
       v                                     v
virtual cell supervisor <-> virtual robot controllers (Webots radios)
       |                          |
       |                     pure Python kinematics/motion utilities
       v
simulated process events -> recorders -> site/ + docs/ captures
                                     |
                                     v
                               GitHub Pages replay
```

```text
lib/layout.py                     shared layout (single source of truth)
lib/motion.py                     virtual motion helper and model-level hold/override
controllers/cell_plc/             PLC (supervisor). CONTROL decisions use only the sensors (B1/B2/B5/B7, scanner) and
                                  robot events. PROCESS part simulates the belt, cart, door and magazine refill.
controllers/scara_robot/          SCARA controller + scara_kin.py (closed-form IK/FK read from the PROTO chain)
controllers/ur_robot/             UR5e controller + ur5e_kin.py (FK = PROTO chain, damped-least-squares IK, tool down)
controllers/operator/             walking operator (Pedestrian PROTO)
controllers/animation_recorder/   HTML5 export,   controllers/media_recorder/  stills and video
tools/gen_world.py                generates worlds/ur_scara_cell.wbt
tools/build_site.sh               HTML5 animation -> site/ (GitHub Pages, gh-pages branch)
tools/build_media.sh              stills -> docs/, video -> ~/Downloads/ur-scara-cell
tests/test_kinematics.py          offline: IK/FK round trips, reachability of every target, virtual UR swap sequence
tests/run_smoke.sh                headless Webots run of 330 s with scripted safety events (PASS/FAIL)
```

The virtual supervisor and virtual robots exchange JSON through simulated Webots Emitter/Receiver devices. No hardware communications driver is provided.

## Tests and verification

| Check | Scope |
|---|---|
| Offline pytest | Mathematical model round-trips, modeled target reachability and numerical replay of the virtual swap sequence; no Webots or hardware needed. |
| Python compile / restricted Ruff checks | Syntax and selected static defects in the controller and utility source. |
| World-generator comparison | Regenerates the static virtual world and compares it with the versioned file. |
| Optional headless Webots smoke test | End-to-end virtual cell cycle, virtual tray/cart states, modeled stop/restart events and simulator/model TCP consistency. Requires Webots; not part of CI. |

The offline checks are run by CI. The optional simulator smoke test has
been used in prior development but is a separate execution step; no fresh
end-to-end Webots run or physical hardware validation is claimed by this
documentation release. Numerical tolerances compare models inside the
simulation, not physical robot positioning accuracy.

See [CONTRIBUTING.md](CONTRIBUTING.md) for reproduction and release procedures,
[SECURITY.md](SECURITY.md) for private vulnerability reporting, and
[CHANGELOG.md](CHANGELOG.md) for version history.

## Releases, viewer privacy and provenance

- Source archives are created from the signed release tag and include
  GitHub-hosted Sigstore build provenance. Verify an archive using:

  ```bash
  gh attestation verify ur-scara-cell-webots-v1.1.1.tar.gz --repo sergiudanstan/ur-scara-cell-webots
  ```

- The GitHub Pages replay has no application backend, robot connection or
  account system. The host and the external Cyberbotics viewer receive
  ordinary asset/script requests. The upstream viewer is not bundled or
  pinned by hash here. Do not infer the browser replay is fully offline.
- License scope for original code and third-party models is explained in
  [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Credits

- The layout of the project was inspired by [NicolasBrochen/palletizer-cell-webots](https://github.com/NicolasBrochen/palletizer-cell-webots), which uses the same ideas: a parametric world generator, a PLC supervisor separating control from the simulated process, analytic IK, and an HTML5 export on Pages. The code in this repository was written from scratch.
- The robot and environment models reference Cyberbotics Webots R2025a assets. The derived `ScaraT6Cell.proto` retains its Apache-2.0 designation and modification header. The root MIT license applies to original code; see the [third-party notices](THIRD_PARTY_NOTICES.md) and [Apache-2.0 license copy](LICENSES/Apache-2.0.txt) for the separate model terms.
