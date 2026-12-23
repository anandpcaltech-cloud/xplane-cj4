# CJ4 systems for X-Plane

Aircraft systems for a study-level simulation of a CJ4 (Gen2) in X-Plane 11 and 12: a C++ library
that models the systems, and a plugin that connects it to the simulator.

This is an unofficial hobby project. It is not affiliated with or approved by Textron Aviation,
Collins Aerospace, Williams International or Laminar Research. Do not use it for real flight or
training.

## State of the project

| Part | State |
|---|---|
| Systems library | Complete first version, covered by automated tests |
| Plugin | Builds for Windows and Linux. Tested on Linux against a stand-in for X-Plane, **not yet in X-Plane itself** |
| Circuit breakers | 165 modelled, each with a real effect. **Labels, ratings and many bus assignments are provisional** until there are photos of the real panels |
| Aircraft (`.acf`), 3D model, cockpit displays, sounds | Not started. A text window stands in for the cockpit |

[docs/ASSUMPTIONS.md](docs/ASSUMPTIONS.md) lists what is estimated, simplified or missing. Read it
before relying on any number.

## What is modelled

- **Electrical**: battery, starter-generators, alternators, converters, buses, contactors, load
  shedding, external power, and every breaker with its load, heating and trip
- **Engines and fuel**: FADEC ratings and starts, ignition, oil, fire detection and bottles, tanks,
  hoppers, boost and ejector pumps, transfer, refuelling
- **Air**: bleed air, cooling, cabin zones, pressurization, oxygen
- **Hydraulics, gear and controls**: brakes with antiskid, emergency gear and brakes, steering,
  flaps, speedbrakes, spoilers, trims, rudder bias, stall warning
- **Ice and rain**: wing, inlet, tail, windshield, probes and drains
- **Avionics**: displays and reversion, air data, attitude, radios, flight guidance and autopilot,
  FMS with CDU, TAWS, TCAS, weather radar, crew alerting
- **Cabin**: lights, shades, entertainment, galley, lavatory, water, doors, baggage, seat belt signs
- **Failures** that can be switched on one by one

## Build

Needs CMake 3.16, a C++17 compiler, Python 3 and GoogleTest.

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build -j 4
```

For the plugin, download the X-Plane SDK (3.0.1 or later) from Laminar Research and point the build
at the folder that holds `CHeaders` and `Libraries`:

```sh
cmake -S . -B build -DXPLANE_SDK_DIR=/path/to/SDK
cmake --build build
```

To build the Windows plugin on Linux with MinGW-w64:

```sh
cmake -S . -B build-win -DCMAKE_TOOLCHAIN_FILE=cmake/mingw-w64.cmake \
      -DCJ4_BUILD_TESTS=OFF -DXPLANE_SDK_DIR=/path/to/SDK
cmake --build build-win
```

The build should also work with Visual Studio and on a Mac, but neither has been tried.

## Install

Copy `build/cj4_systems` into the `plugins` folder of a twin-jet aircraft, not into X-Plane's own
`Resources/plugins`: the plugin takes over the throttles, flaps, gear brakes and autopilot of
whatever aircraft is loaded. Use a copy of the aircraft.

In X-Plane, **Plugins > CJ4 systems** shows the window with the switches, breakers, failures, crew
alerting messages and CDU, and sets the aircraft cold and dark or ready to taxi. The plugin writes
the names of any X-Plane datarefs it could not find to `Log.txt`; please include those lines in a
bug report.

Cockpit builders can use the datarefs in [docs/DATAREFS.md](docs/DATAREFS.md). Commands start with
`cj4/` and appear in X-Plane's keyboard and joystick settings.

## Try it without X-Plane

```sh
printf 'cold\nset cj4/control/elec/battery 1\nrun 5\nget cj4/state/elec/batt_volts\ncas\n' \
  | build/cj4_sim data/breakers.csv
```

The commands are described at the top of `tools/cj4_sim.cpp`.

## Layout

| Folder | Content |
|---|---|
| `core/` | The systems. No X-Plane code, so it can be tested anywhere |
| `plugin/` | The X-Plane plugin and its test |
| `data/breakers.csv` | Every breaker: panel, bus, rating, load and where the data came from |
| `tests/` | Tests of the systems, of every breaker and of every failure |
| `tools/` | Scripted simulator, data checks, generator for the dataref list |

After changing `controls.h` or `state.h`, run `python3 tools/gen_registry.py`.
