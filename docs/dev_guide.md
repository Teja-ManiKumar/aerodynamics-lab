# Aerodynamics Lab Developer Guide

The primary product is the standalone C++20 desktop in `apps/native`. Start with [WORKSPACE](WORKSPACE.md), [ROADMAP](ROADMAP.md) and the numbered [MASTER_PLAN](MASTER_PLAN.md). Qualification is complete. The web/API instructions below maintain legacy compatibility.

## Compare a native flight with measured altitude

Run a 6-DoF flight to completion. Choose **Verification → Run Twin % Source Comparison**. The comparison uses the recorded vertical position of the current flight. Editing the design invalidates that flight.

Supply a local UTF-8 JSON object of at most 4 MiB. Use only independently recorded measurements for the same configuration, coordinate origin, conditions and clock. The dialog can copy the current engineering hash for checking against the experiment record. Never relabel a mismatched recording to force a match.

| Field | Required value |
| --- | --- |
| `source_id` | Nonempty recording identifier |
| `engineering_input_sha256` | Engineering input digest recorded for the tested design |
| `kind`, `channel`, `unit` | `measured`, `z`, `m` |
| `frame`, `time_base` | `local_right_handed_z_up`, `flight_elapsed_s` |
| `t_s`, `values` | Equal-length arrays of at least two finite numbers. Times must strictly increase within the recorded flight. Heights are in meters. |
| `tolerance_abs`, `measurement_uncertainty_abs` | Positive predeclared tolerance and nonnegative measurement uncertainty in meters |

The worker interpolates the frozen flight at the measurement times and records the SHA-256 of the supplied file. The match is a DEVELOPMENT comparison. The software cannot independently authenticate the instrument, hardware or conditions. A match grants no physical acceptance or design pass probability.

## Reproduce a rotorcraft or weather screening

In **Flight**, select the matching design family before running a rotorcraft command. Read the verdict and revision under **Worker Status**. A completed job means the worker returned output. The verdict describes the simulated limits. All three checks remain unvalidated.

| Command | Inputs supplied by the native workbench | Limits |
| --- | --- | --- |
| `autorotation-sim` | Assembly mass, half the main rotor diameter, initial RPM and signed vertical speed (negative for descent) | Starts at 32 m with assumed rotor inertia, flares at 8 m and checks a 950 RPM floor. A 12 s run that ends airborne returns `INCONCLUSIVE` and a null touchdown sink. A known RPM or landing failure returns `FAIL`. |
| `vtol-transition` | Assembly mass, reference wing area, estimated static rotor thrust limit and outside air temperature | Prescribes a hover-to-cruise schedule from 90° to 0° independently of the design pose. Screens rotor lift and temperature. Cruise thrust capability remains untested. |
| `adverse-weather` | Rain rate and outside air temperature | Rain can be evaluated independently. The desktop lacks liquid water content and exposure duration, so its icing verdict remains `INCONCLUSIVE`. |

For a controlled icing example, run `python scripts/lab_project.py adverse-weather input.json output.json` in the locked environment with a fresh output path. Supply all three icing fields explicitly, including any known zeros. This synthetic example exercises the software only.

```json
{"rain_mm_h": 12, "oat_c": -3, "lwc_g_m3": 0.4, "exposure_s": 60}
```

## Environment

- Python 3.11+ (backend + physics), Node 20+/22+ (frontend), git.
- Backend deps: `cd apps/api && python -m pip install --require-hashes --only-binary=:all: -r requirements.lock`.
- Frontend deps: `cd apps/web && npm ci`.

## Running

```bash
# API
cd apps/api
python -m uvicorn app.main:app --reload --port 8000

# Web (proxies /api to 127.0.0.1:8000)
cd apps/web
npm run dev

# Simulation CLI
python scripts/run_simulation.py [design_snapshot.json]
```

## Testing

```bash
pytest                    # all python tests (pythonpath set in pyproject.toml)
pytest tests/physics -q   # physics only
cd apps/web && npm test   # Rstest
```

CI (`.github/workflows/ci.yml`) runs pytest and the web build+tests on every
push; a failing test or lint breaks the build.

## Code layout

- `packages/physics/*` — simulation core. Pure Python + NumPy/SciPy. No API
  or UI imports allowed (keeps the core usable headless).
- `packages/shared-schemas/aeroforge_schemas` — Pydantic models shared by
  API and physics: the design snapshot format.
- `apps/api` — FastAPI routes/services/persistence only; heavy lifting lives
  in packages.
- `apps/web` — React editor/viewer; talks to the API exclusively.

## Adding a component

1. Add a JSON file under `data/components/<category>/` using the category
   schema (motor, propeller, battery, frame, sensor, controller).
2. Every numeric datum needs a `source` and `uncertainty`; a datum without a
   source must be marked `estimated: true` and carries a large uncertainty —
   or the design cannot use it.
3. Add/extend a benchmark under `data/benchmarks/` if the component has
   published test data; wire the benchmark test in `tests/physics/`.

## Adding a physics model

1. Implement in the right subpackage with explicit assumptions in the
   docstring (fidelity level, validity domain).
2. Unit-test against analytical solutions where they exist.
3. Register the model's validation status in the credibility report
   (measured / theory / approximation + evidence).
4. Run the regression suite; save a new baseline only when the change is
   intentional and documented.

## Coding standards

- SI units everywhere; unit-bearing names (`mass_kg`, `length_m`) in schemas
  and data files.
- No magic numbers: constants come from `data/` or named module constants
  with sources.
- Fail closed: unknown data or out-of-envelope operating points produce
  explicit errors/flags, never default behavior that looks like success.
- Docstrings state assumptions and limits, not just purpose.
