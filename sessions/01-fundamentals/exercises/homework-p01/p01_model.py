"""P01 model: EV linehaul scheduling and charging, a MILP solved with HiGHS through highspy.

Each truck's day is a path through a time-feasible arc network (home -> legs -> home);
charging is decided per 30-minute slot at the depot where the chosen arcs make the truck
wait, and the state of charge is tracked at every slot boundary. The rules are those of
PROBLEM.md. `python p01_model.py` writes solution.json in the format of README.md; prove it
with `uv run python exercises/homework-p01/p01_checker.py` and
`uv run pytest exercises/homework-p01/p01_contract.py` (from sessions/01-fundamentals).
"""

import csv
import json
import math
import time
from collections import defaultdict
from pathlib import Path

import highspy

DATA_DIR = Path(__file__).parent / "data"

SLOT = 30
DAY = 24 * 60
SLOTS = range(0, DAY, SLOT)
CHARGERS = ("slow", "fast")
START, END = "start", "end"  # the source and sink nodes of each truck's path

FEASIBLE_STOPS = {
    highspy.HighsModelStatus.kTimeLimit,
    highspy.HighsModelStatus.kIterationLimit,
    highspy.HighsModelStatus.kSolutionLimit,
    highspy.HighsModelStatus.kInterrupt,
}


def contract_status(model_status, has_solution):
    """Translate a HiGHS model status into 'optimal', 'feasible' or 'no_solution'.

    A proven optimum is 'optimal'. A stop on the time limit with an incumbent is
    'feasible', never 'optimal'. No primal solution is 'no_solution', whatever the status.
    """
    if not has_solution:
        return "no_solution"
    if model_status == highspy.HighsModelStatus.kOptimal:
        return "optimal"
    if model_status in FEASIBLE_STOPS:
        return "feasible"
    return "no_solution"


def _rows(path):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _minutes(value):
    hours, mins = value.split(":")
    return int(hours) * 60 + int(mins)


def _hhmm(minutes):
    return f"{minutes // 60:02d}:{minutes % 60:02d}"


def load(data_dir):
    data_dir = Path(data_dir)
    trips = {
        r["trip_id"]: {
            "origin": r["origin_depot"], "destination": r["destination_depot"],
            "start": _minutes(r["start_time"]), "end": _minutes(r["end_time"]),
            "energy": float(r["energy_kwh"]), "penalty": float(r["cancel_penalty"]),
        }
        for r in _rows(data_dir / "trips.csv")
    }
    vehicles = {
        r["vehicle_id"]: {
            "home": r["home_depot"], "min_soc": float(r["min_soc_kwh"]),
            "initial_soc": float(r["initial_soc_kwh"]), "max_soc": float(r["max_soc_kwh"]),
            "max_charge_kw": float(r["max_charge_kw"]),
            "maintenance": (
                (_minutes(r["maintenance_start"]), _minutes(r["maintenance_end"]))
                if r["maintenance_start"] else None
            ),
        }
        for r in _rows(data_dir / "vehicles.csv")
    }
    depots = {
        r["depot"]: {
            "count": {k: int(r["chargers_" + k]) for k in CHARGERS},
            "kw": {k: float(r[k + "_kw"]) for k in CHARGERS},
        }
        for r in _rows(data_dir / "depots.csv")
    }
    deadhead = {
        (r["from_depot"], r["to_depot"]): (float(r["minutes"]), float(r["energy_kwh"]))
        for r in _rows(data_dir / "deadhead_minutes.csv")
    }
    tariffs = [
        (_minutes(r["start_time"]), _minutes(r["end_time"]), float(r["price_per_kwh"]))
        for r in _rows(data_dir / "tariff_blocks.csv")
    ]
    parameters = {r["parameter"]: float(r["value"]) for r in _rows(data_dir / "parameters.csv")}
    return trips, vehicles, depots, deadhead, tariffs, parameters


def _overlaps(start, end, window):
    """Half-open [start, end) meets the window; a zero-length interval never does."""
    return window is not None and end > start and start < window[1] and end > window[0]


def build_arcs(vehicle, trips, deadhead):
    """Return the truck's time-feasible arcs, each with its deadhead, its drive and its wait.

    An arc (u, w) means: after node u (the start of day or the end of leg u) the truck
    deadheads to the origin of leg w (or home when w is END) and waits there until w
    departs (or until 24:00). Arcs and legs that drive in the maintenance window are left out.
    """
    home, window = vehicle["home"], vehicle["maintenance"]
    usable = [tid for tid, t in trips.items() if not _overlaps(t["start"], t["end"], window)]
    arcs = {}

    def add(u, w, leave, at):
        target = home if w == END else trips[w]["origin"]
        minutes, kwh = deadhead[at, target]
        arrive = leave + minutes
        depart = DAY if w == END else trips[w]["start"]
        if arrive > depart or _overlaps(leave, arrive, window):
            return
        arcs[u, w] = {
            "minutes": minutes, "kwh": kwh, "drive_end": arrive,
            "depot": target, "wait": (arrive, depart),
        }

    for w in usable:
        add(START, w, 0, home)
    for u in usable:
        for w in usable:
            if w != u and trips[w]["start"] >= trips[u]["end"]:
                add(u, w, trips[u]["end"], trips[u]["destination"])
        add(u, END, trips[u]["end"], trips[u]["destination"])
    add(START, END, 0, home)
    return arcs


def _interval(when):
    """Index n of the slot interval (30n, 30n + 30] in which a drive ending at `when` lands."""
    return math.ceil(when / SLOT) - 1


def solve(data_dir=DATA_DIR, time_limit=120.0):
    """Solve the instance in data_dir and return a JSON-serialisable solution dict.

    The dict has status, objective, assign, cancel and charge (see README.md), and
    optionally solve_seconds.
    """
    trips, vehicles, depots, deadhead, tariffs, parameters = load(data_dir)
    rate = parameters["deadhead_cost_per_minute"]
    wear = parameters["degradation_cost_per_kwh"]
    price = {s: next(p for a, b, p in tariffs if a <= s < b) for s in SLOTS}

    h = highspy.Highs()
    h.setOptionValue("output_flag", False)
    h.setOptionValue("time_limit", float(time_limit))
    h.setOptionValue("mip_rel_gap", 0.0)
    binary = highspy.HighsVarType.kInteger

    # Rule 1 (coverage): z[i] = 1 when leg i is cancelled, paying its penalty.
    z = {
        tid: h.addVariable(lb=0, ub=1, obj=t["penalty"], type=binary, name=f"cancel_{tid}")
        for tid, t in trips.items()
    }

    arcs, x = {}, {}
    covered_by = defaultdict(list)  # trip -> arc variables entering it, over all trucks
    y, c = {}, {}
    for vid, vehicle in vehicles.items():
        arcs[vid] = build_arcs(vehicle, trips, deadhead)
        # x[v, u, w] = 1 when truck v uses arc (u, w); it pays the deadhead minutes.
        for (u, w), arc in arcs[vid].items():
            x[vid, u, w] = h.addVariable(
                lb=0, ub=1, obj=rate * arc["minutes"], type=binary, name=f"x_{vid}_{u}_{w}"
            )
            if w != END:
                covered_by[w].append(x[vid, u, w])

        # Rule 2 (sequence): one path from the start of day to the end of day, legs in time order.
        out_of, into = defaultdict(list), defaultdict(list)
        for u, w in arcs[vid]:
            out_of[u].append(x[vid, u, w])
            into[w].append(x[vid, u, w])
        h.addConstr(h.qsum(out_of[START]) == 1)
        h.addConstr(h.qsum(into[END]) == 1)
        for tid in trips:
            if into[tid] or out_of[tid]:
                h.addConstr(h.qsum(into[tid]) - h.qsum(out_of[tid]) == 0)

        # Rules 3, 4 and 6 (waiting, charging-window, maintenance): the chosen arc whose wait
        # holds a whole slot, clear of the maintenance window, is where the truck may charge.
        waits_through = defaultdict(list)  # (slot, depot) -> arc variables
        for (u, w), arc in arcs[vid].items():
            arrive, depart = arc["wait"]
            for s in SLOTS:
                if arrive <= s and s + SLOT <= depart and not _overlaps(s, s + SLOT, vehicle["maintenance"]):
                    waits_through[s, arc["depot"]].append(x[vid, u, w])

        for (s, d), present in waits_through.items():
            here = []
            for k in CHARGERS:
                if depots[d]["count"][k] == 0:
                    continue
                y[vid, s, d, k] = h.addVariable(lb=0, ub=1, type=binary, name=f"y_{vid}_{s}_{d}_{k}")
                c[vid, s, d, k] = h.addVariable(lb=0, obj=price[s] + wear, name=f"c_{vid}_{s}_{d}_{k}")
                # Rule 4 (charging-power): at most min(max_charge_kw, charger kW) x 0.5 h.
                limit = min(vehicle["max_charge_kw"], depots[d]["kw"][k]) * SLOT / 60
                h.addConstr(c[vid, s, d, k] - limit * y[vid, s, d, k] <= 0)
                here.append(y[vid, s, d, k])
            # Rule 4 (charging-window): one charger, once per slot, only while waiting at d.
            if here:
                h.addConstr(h.qsum(here) - h.qsum(present) <= 0)

        # Rule 7 (soc): SoC at every slot boundary; drives land at their end, charges at slot end.
        used = defaultdict(list)  # interval n -> (kWh, variable) of drives ending in it
        for (u, w), arc in arcs[vid].items():
            if arc["kwh"] > 0:
                used[_interval(arc["drive_end"])].append((arc["kwh"], x[vid, u, w]))
            if w != END and trips[w]["energy"] > 0:  # the leg w itself, driven when w is entered
                used[_interval(trips[w]["end"])].append((trips[w]["energy"], x[vid, u, w]))
        soc = [
            h.addVariable(lb=vehicle["min_soc"], ub=vehicle["max_soc"], name=f"soc_{vid}_{n}")
            for n in range(len(SLOTS) + 1)
        ]
        h.addConstr(soc[0] == vehicle["initial_soc"])
        h.addConstr(soc[-1] >= vehicle["initial_soc"])
        for n, s in enumerate(SLOTS):
            charged = [c[key] for key in c if key[0] == vid and key[1] == s]
            drained = [kwh * var for kwh, var in used[n]]
            h.addConstr(soc[n + 1] - soc[n] - h.qsum(charged) + h.qsum(drained) == 0)

    # Rule 1 (coverage): every leg is covered by exactly one truck or cancelled.
    for tid in trips:
        h.addConstr(h.qsum(covered_by[tid]) + z[tid] == 1)

    # Rule 5 (charger-capacity): trucks per depot, slot and charger type.
    occupancy = defaultdict(list)
    for (vid, s, d, k), var in y.items():
        occupancy[s, d, k].append(var)
    for (s, d, k), users in occupancy.items():
        if len(users) > depots[d]["count"][k]:
            h.addConstr(h.qsum(users) <= depots[d]["count"][k])

    h.changeObjectiveSense(highspy.ObjSense.kMinimize)
    began = time.perf_counter()
    h.run()
    seconds = time.perf_counter() - began

    has_solution = h.getInfo().primal_solution_status == highspy.SolutionStatus.kSolutionStatusFeasible
    status = contract_status(h.getModelStatus(), has_solution)
    if status == "no_solution":
        return {"status": status, "objective": None, "assign": {}, "cancel": {}, "charge": {},
                "solve_seconds": seconds}

    values = h.getSolution().col_value

    def val(var):
        return float(values[var.index])

    assign = {}
    for vid in vehicles:
        inflow = defaultdict(float)
        for u, w in arcs[vid]:
            if w != END:
                inflow[w] += val(x[vid, u, w])
        assign[vid] = dict(inflow)
    charge = defaultdict(list)
    for (vid, s, d, k), var in c.items():
        kwh = val(var)
        if kwh > 1e-9:
            charge[vid].append({"slot": _hhmm(s), "charger": k, "kwh": kwh})
    return {
        "status": status,
        "objective": float(h.getInfo().objective_function_value),
        "assign": assign,
        "cancel": {tid: val(var) for tid, var in z.items()},
        "charge": {vid: sorted(entries, key=lambda e: e["slot"]) for vid, entries in charge.items()},
        "solve_seconds": seconds,
    }


if __name__ == "__main__":
    solution = solve()
    Path(__file__).with_name("solution.json").write_text(json.dumps(solution, indent=1), encoding="utf-8")
    print(f"status {solution['status']}, objective {solution['objective']}; wrote solution.json")
