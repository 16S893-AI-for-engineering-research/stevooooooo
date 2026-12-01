# Blender render of the inchworm crawl

Renders the validated AA-45 crawl cycle (`out/inchworm/timeline.jsonl`) from the
cell URDF, from the tube's point of view: the tube stays still (extended with
older printed sections) and the robot crawls one pitch along it. Storyline: the
DexArm finishes the final layer on the tube's newest face (during the 2 s
zoom-in), stows, the arms regrip-crawl one pitch, then the DexArm starts the next
section on the same face. The prints are pretend spiral beads followed by DexArm
position IK (visual only: no G-code, not collision-checked). Materials by function
(owner 2026-12-01, round 2): matte untextured white (#E8E8E4) on the tube,
print beads, both arms, camera mounts and the DexArm links; gold MLI foil
(amber #E7B562 / #C88A3C, creased near-mirror) on the frame, the fixed DexArm
base box and the bus; STS3215 servos near-black anodised (#1E1F22); grippers
(gripper links only) and the DexArm print head safety orange (#FF6A13). Lighting: one
hard sun key, very little ambient, faint blue Earth bounce from the left.
Spacecraft bus under the base (0.23 x 0.40 x 0.28 m, no longer than the base),
attached to it so it moves with the crawl: the same MLI foil as the frame on every face
including the top deck (gentle displacement, faint taped seams), white tiled radiators,
adapter ring, Rao-contour bell main engine and 4 canted bell RCS thrusters (bell outside and inside), star
trackers, patch antennas; two solar wings (MLI-wrapped drive stubs, 2x2 twill
carbon-fibre yoke + 3 panels of GaAs cells with cover glass, ribbed white backs) along +-X,
one toward the camera and one behind the robot, tilted to the sun. Visual only.
Fixed 3/4 side camera.
Backdrop: orbit (star map; Earth on the left lit by the same sun, cloud shell
15 km up casting shadows, 100 km Rayleigh + Mie scattering volume with
exponential falloff; small bloom). Renders with Cycles (OptiX GPU if present;
~25 s/frame on an RTX 3050 Ti, ~4 h for the 552-frame video; use `--samples` to trade
quality for time).

## Textures (not committed; download once into `out/blender/tex/`)

```bash
mkdir -p out/blender/tex && cd out/blender/tex
for f in 8k_earth_daymap.jpg 8k_earth_nightmap.jpg 8k_earth_clouds.jpg 8k_stars_milky_way.jpg; do
  curl -sSLO -A "Mozilla/5.0" "https://www.solarsystemscope.com/textures/download/$f"; done
cd ../../..
```

Source: Solar System Scope (CC BY 4.0, based on NASA imagery). Credit it if the
video is published.

## Render

```bash
cd robot
uv run python scripts/blender_crawl_export.py            # -> out/blender/crawl_*.{npz,json}
B="/mnt/c/Program Files/Blender Foundation/Blender 5.3/blender.exe"
"$B" -b --python "$(wslpath -w blender/blender_crawl_scene.py)" -- --data "$(wslpath -w out/blender)"
# -> out/blender/inchworm_crawl.blend + inchworm_crawl.mp4 (EEVEE 1280x720 30 fps, 13.4 s)
# --still N[,N...] renders PNG frames; --no-render only saves the .blend;
# --samples S (default 96, adaptive + denoised); --sun x,y,z (default 2,1,3);
# --earth-lat / --earth-lon (deg, default 12 / -25 = tropical Atlantic) choose the
# region shown next to the limb.
```
