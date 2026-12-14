# 3D Traffic Simulator

A 3D traffic simulator written in C++ with OpenGL and freeglut. You drive a car on an endless city grid with AI traffic and traffic signals. Break the rules and you get a challan (fine) and lose licence points.

## Computer graphics algorithms

| Algorithm | Used for |
|-----------|----------|
| DDA | Dashed centre lines and thick stop lines |
| Bresenham | Solid road-edge lines and the car silhouette outline |
| Flood Fill | Fills the car silhouette on the billboard west of the start point |

## Features

- Endless road grid, with roads repeating in every direction
- AI cars that follow lanes, obey signals and keep a safe distance
- Time-based signals: green, yellow and an all-red gap
- Driving licence with 12 points and a challan system with fines in Rs.
- Crash effects: screen shake, red edge flash, sparks, slow motion on a hard hit, hazard lights, damage bar and smoke
- Four camera modes: Chase, Overview, Top-down and Driver

## Requirements

- A C++ compiler (g++)
- OpenGL and freeglut

## Build and run

Windows (MinGW or MSYS2):

```
g++ traffic.cpp -o traffic -lfreeglut -lopengl32 -lglu32
.\traffic.exe
```

In PowerShell you must type `.\` before the program name. If MinGW is missing freeglut, install it in MSYS2 with `pacman -S mingw-w64-x86_64-freeglut`.

Linux (Ubuntu/Debian):

```
sudo apt install freeglut3-dev
g++ traffic.cpp -o traffic -lglut -lGLU -lGL
./traffic
```

macOS: change `#include <GL/freeglut.h>` to `#include <GLUT/glut.h>`, remove the `glutMouseWheelFunc` line, then:

```
g++ traffic.cpp -o traffic -framework OpenGL -framework GLUT
./traffic
```

## Controls

| Key | Action |
|-----|--------|
| W / Up | Accelerate |
| S / Down | Brake, then reverse |
| A / Left | Steer left |
| D / Right | Steer right |
| Space | Handbrake |
| C | Change camera |
| + / - / mouse wheel | Zoom |
| P | Pause |
| R | Reset everything (also restarts after suspension) |
| Esc | Exit |

## Rules and penalties

| Offence | Fine | Licence points |
|---------|------|----------------|
| Jumping a red light | Rs. 1000 | -2 |
| Hitting another vehicle | Rs. 500 | -1 |
| Car wrecked (100% damage) | Rs. 1500 | -2 |

- You start with 12 points. At 0 points your licence is suspended and the car brakes to a stop. Press R to restart.
- A red-light violation triggers a white camera flash.
- Every offence shows a challan card, and the last 5 offences are listed on the HUD.
- Hitting the road edge only damages the car, with no fine.
- Damage rises with impact speed. Above 50% the car smokes, and at 100% it is wrecked and respawns at the start.
- The AI car you hit stops for a few seconds, and cars behind it queue up.

## Tuning

The constants near the top of `traffic.cpp` control the game:

- `MAX_LICENCE_POINTS`, `FINE_*` and `POINTS_*` set the licence and fine rules.
- `MAX_DAMAGE` and `SMOKE_DAMAGE` set the damage limits.
- `ROAD_PERIOD` sets the distance between roads. A bigger value means fewer intersections.
- `PHASE_TIME` sets the signal timings.
- `MAX_SPEED` and `PLAYER_ACCEL` set the car's performance.

Keep `ROAD1 = -ROAD_PERIOD / 2` and `ROAD2 = +ROAD_PERIOD / 2` if you change `ROAD_PERIOD`.

## Troubleshooting

- **`traffic.exe is not recognized` in PowerShell:** run `.\traffic.exe`.
- **`freeglut.dll` not found:** copy `freeglut.dll` next to `traffic.exe`, or add MinGW's `bin` folder to your PATH.
- **`cannot find -lfreeglut`:** freeglut is not installed for your compiler. See the Windows install command above.
- **Slow or choppy:** use the Chase or Driver camera. They draw less of the world than Overview and Top-down.

## Suggested .gitignore

```
*.exe
venv/
.vscode/
```
