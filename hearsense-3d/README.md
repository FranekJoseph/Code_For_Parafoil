# HearSense · Interactive 3D Model

A self-contained web app that renders the full **HearSense** wearable — the
directional sound-to-touch system for deaf and hard-of-hearing users — as an
interactive 3D scene you can orbit, zoom, explode and drive live.

![HearSense 3D preview](./preview.png)

## What it shows

The complete four-part platform described in the HearSense engineering specs:

| Component | In the model |
|-----------|--------------|
| **Ear-mic array** | Four ICS-43434 mics on ear hooks (front + rear per ear) — the 17 cm cross-ear and 2 cm same-ear baselines used for direction-of-arrival. |
| **Neckband compute unit** | Raspberry Pi CM5 pod that runs GCC-PHAT DOA + EfficientAT sound classification on-device. |
| **AR glasses (INMO Air3)** | Optional heads-up compass widget, shown as a live floating HUD. |
| **Haptic wristband (F5)** | Four C10-100 LRA motors at 12/3/6/9 o’clock driven by DRV2603 drivers — the star of the model. |

## Live directional demo

The app doesn’t just display the hardware — it runs the actual encoding logic:

- **Drag the compass dial** (or hit *Orbit sound*) to move an environmental
  sound around the wearer.
- The 4-mic array "estimates" the **azimuth** and **front/back hemisphere**,
  with a confidence value that peaks broadside and drops near endfire — matching
  the F4 DOA projections.
- The wrist renders the direction through **phantom sensation** using the exact
  Israr–Poupyrev energy model, `A = √(1−β)·Aᵥ`, `B = √β·Aᵥ`, so a source between
  two motors is felt as one point between them. Live per-motor amplitudes are
  shown as bars and as glow on the 3D motors.
- **Five tacton patterns** (Speech, Alert, Urgent, Environmental, Name-called)
  play with their real ON/OFF timing, driving the motor envelopes.
- A **signal-pipeline** panel and travelling BLE packets visualise the flow
  mic → DOA → classify → BLE → haptic.

## Controls

- **Drag** to orbit · **scroll** to zoom · **click any part** to inspect its specs.
- Scene tabs (top) fly the camera to the ear array, wristband or glasses.
- View toggles: component labels, exploded view, sound waves, signal packets,
  auto-rotate.

## Running it

It’s a static site with **no build step** and **no external dependencies** —
three.js is vendored locally under `vendor/`, so it works offline.

```bash
# from this folder, any static server works:
python3 -m http.server 8000
# then open http://localhost:8000
```

Opening `index.html` directly via `file://` may be blocked by the browser’s
ES-module / import-map security rules, so prefer a local server.

Requires a browser with WebGL (any modern desktop or mobile browser).

## Files

```
index.html   markup, panel UI, import map
styles.css   dark studio theme, responsive layout
main.js      three.js scene: geometry, demo logic, interaction
vendor/      three.js r160 (module build + OrbitControls)
```

The numbers and behaviour are drawn from the HearSense F5 Engineering Spec,
F4 DOA guide, Hardware v6.0 spec, and F5 Scientific Foundations. Values shown in
the inspector are illustrative of those documents, not measured device output.
