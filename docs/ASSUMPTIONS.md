# Assumptions and gaps

"PTM" is the CJ4 pilot training manual. It is copyrighted and is not in this repository; the code
uses facts and figures from it and cites the chapter. "EST" in a code comment marks an estimate.

## Circuit breakers

The PTM names only 11 breakers or their panels. `data/breakers.csv` says for each of the 165 what
its entry is based on:

| Basis | Count | Meaning |
|---|---|---|
| `named` | 11 | The PTM names the breaker or its panel |
| `load` | 74 | The PTM puts this load on this bus |
| `inferred` | 80 | The circuit must exist, but its bus, label and panel are assumed |

No rating is a confirmed CJ4 rating. The only wiring manual available is for the first Citation, the
Model 500 of the 1970s, which is a different aircraft. Where a circuit is comparable, its rating is
a starting value, marked `M500`. The others are estimates. No CJ4 bus assignment comes from it.

**Needed:** clear photos of both cockpit breaker panels and the junction box panels, or the CJ4
wiring manual.

## Where the PTM disagrees with itself

| Subject | Choice |
|---|---|
| Fuel level low warning | Float switch at 200 lb per side; another passage says 240 lb |
| Fuel level low delay | 30 s for the panel light, 90 s for the crew alerting message |
| NO TAKEOFF turning red | At the cruise detent, as in the message table |
| Prepressurization | Needs both engines above 85% N2 and pitot heat on, combining two passages |

## Estimated figures

- **Throttle detents:** idle 0, cruise 40, climb 50 and takeoff 60 degrees.
- **Engines:** idle speeds, acceleration, temperatures, fuel flow, thrust trend, oil consumption and
  bleed pressure. Limits come from the PTM where it gives them.
- **Electrical:** internal resistances, battery heating and charging, and the load of each circuit.
  Contactors that the PTM does not describe on the ground are assumed closed.
- **Hydraulics:** pump pressure, flow and leak rates.
- **Pressurization:** maximum differential of 9.0 psi, relief at 9.1 psi, and rates of descent.
- **Oxygen:** full pressure and flow rates. The 50 cubic foot bottle and the 14,800 ft mask drop
  come from the PTM.
- **Speed limits:** VMO 260 kt below 8,000 ft and 305 kt above, MMO 0.77. The first is
  from the PTM and the others are published figures. Check them against the AFM.
- **Ice:** how fast it builds and sheds, and the time for a drain to freeze.
- **TAWS and TCAS:** generic envelopes, simplified.
- **Autopilot gains:** tuned on a simple point-mass model, not on the aircraft.

## The connection to X-Plane

- The plugin has never run in X-Plane. The X-Plane dataref names, units and signs were written from
  memory and must be checked in both versions. Missing names are logged.
- The control lock does not hold X-Plane's joystick axes.
- Weather radar and lightning do not read X-Plane's storm cells.
- X-Plane's own engine is steered to the fan speed that the FADEC model asks for. How well it
  follows depends on the engine in the aircraft file.
- One localizer dot is taken as 1 degree.

## Not included

- Airways, SIDs, STARs and published instrument approaches. The FMS has typed routes, `.fms` plan
  import, runways, holds, visual approaches and vertical paths.
- PFD, MFD and other display graphics. All the values they need are published as datarefs.
- The aircraft file, flight model, 3D model, textures and recorded sounds. Warnings use X-Plane's
  speech for now.
- V-speeds and performance tables for takeoff and landing.
- Saving the condition of the aircraft between flights.
- An open-source licence. The owner has not chosen one, so no permission to reuse is given.
