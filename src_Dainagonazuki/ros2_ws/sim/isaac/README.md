# Isaac Sim (Windows) side of the Musashi 5v5 simulation

Isaac Sim 6.2.0 standalone in `C:\isaacsim`. Everything here runs with
`C:\isaacsim\python.bat` in a visible window (see `run_logged.ps1`).

## Robot model used for 5v5

Looks: the full CAD export (rollers included), referenced from the URDF import
with its Physics variant set to `none`. Physics: one rigid body per robot with
the CAD mass and centre of mass, primitive colliders fitted to the CAD outline,
three wheel-contact spheres; driven holonomically from cmd_vel (`fast_robot.py`).
The ball is a full 3D rigid body (size 5, 0.43 kg, CCD) so lofted kicks, bounces
and spin are simulated.

Simulating every roller (196 joints per robot) ran at about 2 frames/s for
10 robots on this laptop even with primitive collisions, 120 Hz and GPU physics,
so it is kept only for single-robot studies (`bench_10robots.py`).

## Steps

1. `python prepare_urdf.py` (and `--simple`): URDF copies with absolute mesh paths.
2. `python simplify_collision.py`: primitive-collision URDF (for the roller study).
3. `python make_turf_texture.py`: turf texture (colour from the team's field photo, with noise).
4. `C:\isaacsim\python.bat import_robot.py --model musashi_player_cad_rollers_merged --merge`
   (copy `assets/musashi_player_cad_rollers.urdf` to that name first).
5. `C:\isaacsim\python.bat bench_fast.py --model musashi_player_cad_rollers_merged --fabric --frame-rate 40`

`sample_load.py` logs CPU/RAM/GPU/VRAM once a second; `summarize_load.py <run>` joins it with a run.

## Measured (RTX 4060 Laptop 8 GB, Ryzen 9 7940HS, 16 GB RAM), 10 robots, 60 s

| Setup | FPS | sim/real | CPU | GPU | VRAM | Isaac RAM |
|---|---|---|---|---|---|---|
| Roller physics, CPU, 240 Hz | 1.7 | 0.03 | - | - | - | - |
| Roller physics, primitive collisions, 120 Hz, GPU | 2.2 | 0.04 | 28 % | 19 % | 1.9 GB | 5.4 GB |
| One body per robot, 120 Hz, Fabric, 1/40 s frames | 37.8 | 0.95 | 54 % | 34 % | 2.0 GB | 5.4 GB |

## Spectator stands (looks only)

`isaac_5v5.py --venue full|stands|off` (default `full`) adds RoboCup-style stands around the
field from `venue_builder.py`: no colliders, a few meshes, spectators as one PointInstancer.
`--crowd 0.3` thins the crowd. `python preview_venue.py` draws the layout without Isaac Sim.
Design notes (Japanese): `../../docs/観客席設計.md`.
