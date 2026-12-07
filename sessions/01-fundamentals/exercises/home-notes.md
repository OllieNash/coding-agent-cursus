# Session 1 homework · OllieNash
## P01
Agent and version Claude 2.1.330
- Checker verdict (the first line and the summary):
- Contracts that failed on the way, and what the agent changed:

PASS
  recomputed objective = 835.520000
    cancellation penalties = 0.000000
    energy and degradation = 625.520000
    deadhead = 210.000000
  reported objective = 835.520000
  known optimum = 835.520000
  gap to known optimum = -0.000000 (-0.0000%)

  ##My Plan with Claude OPUS 5.5, high effort: 

  # P01 MILP on HiGHS (highspy) — plan

## Context
Homework P01 (`sessions/01-fundamentals/exercises/homework-p01/`): 40 legs, 10 EV trucks, 8 depots.
`p01_model.py` is an empty stub. Build it as a MILP on HiGHS via `highspy` (1.15.1, pinned by the
session), keep the stub API (`DATA_DIR`, `contract_status`, `solve(data_dir, time_limit=120.0)`,
`__main__` writing `solution.json`), and prove it with `p01_checker.py` (known optimum 835.52) and
`p01_contract.py`. Do not touch `data/`, `p01_checker.py`, `p01_contract.py`.

Style follows `exercises/p00-lab/p00_model.py` (csv.DictReader, `h.addVariable`, `h.qsum`,
`h.addConstr`, `mip_rel_gap = 0`).

## Sets and pre-computed data (pure Python, before HiGHS)
- Times in minutes 0..1440; slots `s ∈ {0, 30, …, 1410}`; `price(s)` from the tariff block holding `s`.
- Per vehicle v, a **time-feasible arc set** A_v on nodes `start_v`, trips, `end_v`:
  - `start→i`: deadhead home→o_i at 00:00, needs `dh_min(home,o_i) ≤ start_i`.
  - `i→j`: `end_i + dh_min(d_i,o_j) ≤ start_j` (implies j starts after i, so arcs follow start-time order as the checker replays).
  - `i→end`: `end_i + dh_min(d_i,home) ≤ 1440`.
  - `start→end`: idle truck (0 deadhead, waits at home all day).
  - **Maintenance pruning** (Rule 6): drop trip i for v if the leg `[start_i,end_i)` overlaps v's window; drop an arc if its deadhead interval (positive length only, as the checker) overlaps it.
- Each arc a defines exactly one **wait**: depot `dep(a)` (= o_j, or home for `→end`) and interval `[arrive(a), depart(a))`
  (`start→i`: `[dh, start_i)`; `i→j`: `[end_i+dh, start_j)`; `i→end`: `[end_i+dh, 1440)`; `start→end`: `[0,1440)`).
  `S(a)` = slots fully inside that wait and not overlapping v's maintenance window.
- Each arc/trip has a **drive end time** and energy; `k(τ) = ceil(τ/30)-1` is the slot interval `(30k, 30k+30]` the drive ends in.

## Decision variables
| Var | Type | Meaning |
|---|---|---|
| `x[v,a]`, a ∈ A_v | binary | truck v uses arc a |
| `z[i]` | binary | trip i cancelled |
| `y[v,s,d,k]` | binary | v charges in slot s at depot d on charger k ∈ {slow,fast}; only if `chargers_k(d) > 0` and some arc of v waits at d through s |
| `c[v,s,d,k]` | continuous ≥ 0 | kWh v receives |
| `soc[v,t]`, t = 0,30,…,1440 | continuous in `[min_soc_v, max_soc_v]` | SoC at slot boundary t |

`assign[v][i]` is the expression Σ x over arcs entering i (written raw, not rounded).

## Constraints, by rule
1. **coverage / integrality** — ∀i: Σ_v Σ_{a into i} x[v,a] + z[i] = 1. x, z binary.
2. **sequence** (a truck's day) — flow per vehicle: Σ_{a out of start_v} x = 1; ∀ trip i: inflow_v(i) = outflow_v(i); Σ_{a into end_v} x = 1. Timing/return-by-24:00 is enforced by arc construction; acyclic since arcs go forward in time.
3. **waiting** — no constraint; waits are implied by the arcs (used only to derive charging windows).
4. **charging-window / charging-power** — let `w[v,s,d] = Σ_{a∈A_v: dep(a)=d, s∈S(a)} x[v,a]` (0/1, since a truck's chosen waits are disjoint).
   - window + once per slot: ∀v,s,d: Σ_k y[v,s,d,k] ≤ w[v,s,d] (also gives Σ_{d,k} y ≤ 1).
   - power: c[v,s,d,k] ≤ 0.5·min(max_charge_kw_v, kw_k(d))·y[v,s,d,k].
5. **charger-capacity** — ∀d,s,k: Σ_v y[v,s,d,k] ≤ chargers_k(d).
6. **maintenance** — handled by pruning legs/arcs that drive in the window and excluding window-overlapping slots from S(a) (so no y/c exists there).
7. **soc** — soc[v,0] = initial_soc_v;
   ∀ interval n: soc[v,30(n+1)] = soc[v,30n] + Σ_{d,k} c[v,30n,d,k] − Σ (energy of legs/deadheads of v ending in (30n, 30n+30], as Σ energy·x or energy·inflow);
   bounds `min_soc ≤ soc ≤ max_soc` at every boundary; soc[v,1440] ≥ initial_soc_v.
   This is exact for the checker: a charge slot lies entirely in a wait so no drive ends inside it; in a non-charging interval SoC only falls, so the boundary value is the minimum after any drive in it; after a charge the SoC is the boundary value.

## Objective (minimise), three terms
- cancellations: Σ_i cancel_penalty_i · z[i]
- energy: Σ c[v,s,d,k] · (price(s) + degradation_cost_per_kwh)
- deadhead: Σ_{v,a} deadhead_cost_per_minute · dh_min(a) · x[v,a]

## Solve and output
- Options: `output_flag False`, `time_limit`, `mip_rel_gap 0` (the optimality contract allows only 1e-6 relative above 835.52).
- `contract_status(status, has_solution)`: no solution → `no_solution`; kOptimal → `optimal`; a stop with an incumbent (kTimeLimit, kIterationLimit, kSolutionLimit, kInterrupt) → `feasible`; anything else → `no_solution`.
  `has_solution` = `getInfo().primal_solution_status == kSolutionStatusFeasible`.
- Return dict: `status`, `objective` = HiGHS objective value (not recomputed, so the `objective` contract stays a real cross-check),
  `assign` = raw inflow values per vehicle/trip, `cancel` = raw z for all trips,
  `charge[v]` = entries `{slot: "HH:MM", charger, kwh}` for c > 1e-9 (depot not written),
  `solve_seconds`. On no solution: `objective None`, empty maps.

## Critical files
- Edit only: `sessions/01-fundamentals/exercises/homework-p01/p01_model.py`
- Writes: `.../homework-p01/solution.json`

## Verification (from `sessions/01-fundamentals/`)
1. `uv run python exercises/homework-p01/p01_model.py` → status/objective, writes solution.json.
2. `uv run python exercises/homework-p01/p01_checker.py` → must print PASS (objective ≈ 835.52).
3. `uv run pytest exercises/homework-p01/p01_contract.py` → all contract tests pass.
4. Iterate on the model with each failing contract line until PASS; show the checker output.
5. Import order: `uv run --project setup --locked ruff check --select I` on the file (from repo root).

Worked first time! No cancellation penalties. 