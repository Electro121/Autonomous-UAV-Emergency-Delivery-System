# Media

Every image and clip used in the docs and on the website is listed here with its source. All of
them come from my own FYDP photos and videos, screen recordings, or figures generated
from the data. Nothing is AI-generated or stock.

The originals are kept outside the repository (about 2 GB of 4K video). The web versions are
made from them by [`tools/prepare_media.sh`](../tools/prepare_media.sh), which only resizes,
crops, cuts and re-encodes. Nothing is retouched.

## Photos and video frames (`assets/img/photos/`)

| File | Source file | What it shows |
|---|---|---|
| `field-side.webp` | `IMG-20260807-WA0016.jpg` | The hexacopter on the grass, side view |
| `top-view.webp` | `IMG-20260807-WA0027.jpg` | Top view: Pi 5, GNSS mast, wiring |
| `field-low.webp` | `IMG-20260807-WA0012.jpg` | Low view on the field |
| `first-flight-below.webp` | `20260704_184305.jpg` | Early test flight, from below |
| `first-flight-field.webp` | `20260704_184300.jpg` | Early test flight on the field |
| `hover-payload-over-marker.webp`, `-sm` | `28 Aug/pagla ghora.mp4`, frame at 18 s | Aircraft with the payload container, hovering beside the marker |
| `payload-on-marker-after-drop.webp` | `28 Aug/delete.mp4`, frame at 3 s | Payload container on the marker, aircraft on the grass beside it |
| `payload-descent-over-marker.webp` | `28 Aug/delete(1).mp4`, frame at 29.5 s | Aircraft descending towards the marker with the payload container |
| `sim-gazebo-qgc.webp` | `Simulation/Multirotor/Multirotor_Precision_Landing.mp4`, 18 s | Gazebo and QGroundControl during a simulated landing |
| `gcs-dashboard.webp` | `GUI/Screencast from 2026-09-02 15-22-36.mp4`, 5 s | A web ground-station dashboard (its source code is not in this repository) |

`IMG-…-WA…` names are WhatsApp copies, so their dates are the date the file was shared, not
necessarily when it was taken.

## Clips (`assets/video/`)

| File | Source | Cut |
|---|---|---|
| `field-payload-hover.mp4` | `28 Aug/pagla ghora.mp4` | 8–20 s, 540p, no audio |
| `field-descent-14aug.mp4` | `Autonomous/Landing/VID-20260814-WA0014.mp4` | 94–110 s, 540p, no audio |
| `sim-precision-landing.mp4` | `Simulation/Multirotor/Multirotor_Precision_Landing.mp4` | 0–22 s, 600p, no audio |

None of these clips has a matching flight log (see [field tests](../docs/field-tests.md#videos)).

## Other images (`assets/img/`)

| File | Source |
|---|---|
| `field-flights.webp`, `flightA-offset.webp`, `flightB-offset.webp`, `log53-height.webp`, `gnss-baro-at-rest.webp`, `threshold-attainment.webp`, `tracking-loss.webp`, `sim-landings.webp` | Article figures in `figures/paper/`, made from the logs by `analysis/` |
| `sim-heatmap.webp`, `lateral-offset.webp`, `marker-centering.webp`, `sim-multirotor.webp`, `sos-app.webp` | Report figures in `figures/report/` |
| `hardware-wiring.webp` | Report Fig. 1.2, the hardware wiring diagram (`figures/report/fig1-2_system_architecture.png`), converted to WebP |
| `payload-endurance.webp`, `payload-range.webp` | Report Figs. 4.3 and 4.4. These are **model curves**, not measurements |
| `on-marker.webp`, `vehicle-top.webp` | Aircraft photos kept from the previous site: a video frame on the marker, and a top view with two text labels added |

## Diagrams (`assets/diagrams/`)

Eight SVG diagrams drawn by [`tools/diagrams/make_diagrams.py`](../tools/diagrams/make_diagrams.py)
from the code and the report. They show structure, not photographs. The wiring diagram follows
the report's text, because there is no wiring photo.

## YouTube

| Video | Link |
|---|---|
| Field flight | <https://youtu.be/2NkyTLXFUvY> |
| Simulation | <https://youtu.be/0DffBvsbjrU> |

## Not used

- `crashing.mp4`: the aircraft near netting and trees. I couldn't establish what happened, so it
  isn't shown or described.
- `3D Models/*.zip`: these look like third-party CAD downloads rather than the project's own
  design ([known issues D9](../docs/KNOWN_ISSUES.md)).
- The previous website's hero images (`hero.webp`, `hero-sm.webp`, `vehicle-side.webp` and the old
  `og-image.jpg`): no matching original could be found and they appear processed, so they were removed.
  The previous site's drawn diagrams (`landing-flowchart.webp` with clip-art, `architecture-flown`,
  `ros2-sim-architecture`, `landing-logic`, `power-architecture`, `system-workflow`) were replaced
  by the SVG diagrams. `og-image.jpg` (the link-preview image) is now a 1200 × 630 crop of
  `hover-payload-over-marker.webp`.
