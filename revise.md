# Flood Relief Supply Planner - Revision Notes

Quick-revision sheet. Read top to bottom in 10 minutes before a viva, demo or interview.

---

## 1. Problem: why are we doing this (beyond academics)

**Real-world story.** After a flood, roads are cut. Helicopters are the only way to
reach villages. You have a limited fleet, each helicopter has different capacity,
range and running cost, and every village needs food and basic supplies. Wrong
planning means some villages get nothing while others get too much, and fuel and
flight hours are wasted.

**Why this problem matters (the skills it builds):**

- It is a **Vehicle Routing Problem (VRP)** variant. The same family of problems is
  behind delivery apps, ambulance dispatch, drone delivery and warehouse logistics.
- It is **NP-hard**. You cannot try every plan, so you must learn to settle for a
  good answer instead of the perfect one. This is the daily reality of optimization
  engineering.
- It is an **anytime algorithm** problem: there is a hard wall-clock deadline, and
  returning something decent on time beats returning the optimum too late. Real
  systems (disaster response, trading, routing) work like this.
- It forces you to turn a messy real situation into **constraints + one objective
  number** (value delivered minus cost), which is the core of applied AI/OR work.
- It practises engineering hygiene: a separate checker program, file I/O contracts,
  time limits, and non-deterministic search that you still need to trust.

**One-line formal statement.** Choose, for every helicopter, a list of trips (what to
load, which villages to visit, how much to drop) to maximize

    Objective = Total Value Delivered - Total Trip Cost
    Trip cost = fixed_cost + alpha * trip_distance

subject to:

1. Pickup weight per trip <= helicopter weight_capacity.
2. Round-trip distance per trip <= helicopter distance_capacity.
3. Sum of all trip distances of one helicopter <= d_max (single value shared by all).
4. Drops from a trip <= what was picked up on that trip.
5. Value counts only up to village need: 9 * population food units (dry + perishable
   combined) and 1 * population units of other supplies.
6. Solver must return within time_limit_minutes, else score = 0.

---

## 2. High level architecture

```
 input.txt                                                    output.txt
    |                                                             ^
    v                                                             |
+-------------+   ProblemData   +-----------+   Solution   +--------------+
| io_handler  | --------------> |  solver   | -----------> | io_handler   |
| readInput   |                 |  solve()  |              | writeOutput  |
+-------------+                 +-----------+              +--------------+
       ^                              ^
       |                              |
       +------------- main.cpp -------+      format_checker.cpp
         (wires it up, enforces        (separate program: re-reads both files,
          the deadline)                 re-checks every rule, prints the score)
```

| File               | Role                                                                                                         |
| ------------------ | ------------------------------------------------------------------------------------------------------------ |
| structures.h       | Plain data types: Point, PackageInfo, Village, Helicopter, ProblemData, Drop, Trip, HelicopterPlan, Solution |
| io_handler.cpp/.h  | Parse the 6-line input; write the output blocks. Not modified.                                               |
| main.cpp           | Reads input, calls solve(), checks deadline, writes output. Not modified.                                    |
| solver.cpp/.h      | All the thinking. Our actual work.                                                                           |
| format_checker.cpp | Independent referee. The score it prints is the trusted one.                                                 |
| Makefile           | `make` -> main, `make checker` -> format_checker (g++ -std=c++17 -O2)                                    |

**Algorithm in one sentence:** repeated random-restart stochastic hill climbing
(a short greedy climb, then throw it away and restart), keeping a global best
("Champion") until time runs out.

```
Champion = empty plan, value 0
loop until time is up:
    current = randomSample()            # brand-new random state
    repeat up to 10 times:
        neighbour = randomNeighbor(current)
        if neighbour better than Champion -> Champion = neighbour
        if neighbour better than current  -> current  = neighbour
return Champion
```

**Core design idea: search on a compact representation, rebuild the detail.**
The search only changes two small things per helicopter:

1. the ordered list of villages it will serve (`heli_vill_map`)
2. how many trips it will fly (`heli_trip_map`)

A deterministic builder (`make_plan`) then turns those two maps into the full
trips and drops. This keeps most generated states feasible without repair code.

---

## 3. Low level design

### 3.1 Data

- `Solution = vector<HelicopterPlan>`; `HelicopterPlan` = id + vector`Trip` = three pickup counts + vector<Drop></drop>`Drop` = village_id + three amounts.
- `State` = problem + solution + `heli_vill_map` + `heli_trip_map`.
  (`heli_resource_allocation` exists but is unused - dead code.)
- IDs are 1-indexed everywhere (`problem.helicopters[id - 1]`).

### 3.2 Pipeline for one random state

1. **randomVillageAssign** - for each village, score each helicopter that can reach
   it (round trip <= distance_capacity):
   `score = (weight_cap / population) * (dist_cap / dist) / (fixed_cost + alpha * dist)`
   Pick one helicopter with `discrete_distribution` (better score = more likely, not
   certain). Any helicopter still empty gets one random village.
2. **randomTripAssign** - per helicopter, trips = uniform random in
   `[0, distance_capacity / (2 * nearest_village_dist)]`.
3. **resource_allocate** - total weight budget = trips * weight_capacity. Fill "other"
   first (up to need), then the lighter food type, then the heavier one.
4. **make_plan** - builds real trips:
   - Loads in bundles of 9 food + 1 other (matches the 9:1 village need).
   - Walks the village list using an index `curr_vill` that persists across trips.
   - For each village: drop other, then dry, then perishable; stop the trip if the
     return leg would break the per-trip limit or d_max; skip fully served villages;
     discard trips with zero drops.

### 3.3 Neighbour move (`randomNeighbor`)

Pick one random helicopter, then pick one of three moves with equal probability:

- 0: shuffle its village order
- 1: change its trip count by a random value in [-2, +2] (min 0)
- 2: both

Then rebuild everything with `make_plan`.

### 3.4 Scoring (`evaluateSolution`)

Replays the finished Solution from scratch. Returns `-1e9` on any rule violation
(bad ids, overweight, trip too long, dropped more than picked, d_max exceeded).
Otherwise returns sum of (capped value - trip cost). This is the only thing the
accept/reject logic trusts.

### 3.5 Time control

`solve()` checks the clock once per inner iteration and stops at
`time_limit_minutes * 50` seconds (i.e. 50 of every 60). The remaining ~17% is
safety margin so `main` does not see a deadline miss (which gives score 0).

### 3.6 Complexity (rough)

- One `make_plan` call: about O(H * (trips * drops + villages)), where H = helicopters.
- One restart = 1 sample + up to 10 neighbours, so about 11 `make_plan` calls plus
  11 `evaluateSolution` calls (each O(total drops)).
- Memory: O(villages + helicopters + total drops). Tiny.

---

## 4. Judgement: honest assessment

### 4.1 What is good

- Simple, readable, standard library only.
- Constructive generation means few wasted infeasible states.
- Two independent constraint checks (builder + evaluator) plus an external checker.
- Champion is tracked separately from the climb, so a good find is never lost.
- Time-safe: stops early on purpose.

### 4.3 Design decisions and why they were reasonable

| Decision                                  | Why                                   | Cost                                                    |
| ----------------------------------------- | ------------------------------------- | ------------------------------------------------------- |
| Hill climbing, not simulated annealing    | Fewer knobs, easy to explain and code | Gets stuck on plateaus                                  |
| Random restarts                           | Cheap diversity                       | No deep search anywhere                                 |
| Search on (villages, trips) not raw drops | Keeps states mostly valid             | Search space is narrower than reality                   |
| Rebuild whole plan every move             | Simple, no incremental bookkeeping    | Slow: all helicopters rebuilt for a 1-helicopter change |
| Strict`>` acceptance                    | Simple                                | No sideways moves                                       |
| Stop at 50/60 of the limit                | Avoid the score-0 penalty             | Wastes ~17% of the time                                 |

### 4.5 Where I could be challenged (likely questions and short answers)

- **"Is this simulated annealing?"** No. Strict-improvement hill climbing with random
  restarts. No temperature, no worse-state acceptance.
- **"Is it optimal?"** No guarantee. It is a heuristic; it has no bound on how far
  from optimal it is.
- **"Why not exact methods (MILP)?"** NP-hard, large instances (about 100 villages,
  20 helicopters), and a hard time limit. Heuristics scale; exact solvers do not.
- **"How do you know the output is valid?"** `evaluateSolution` inside, and the
  independent `format_checker` outside. The checker's score is authoritative.
- **"Why does `d_max` not appear per helicopter?"** It is a single instance-wide
  scalar applied to each helicopter's cumulative distance.
- **"What happens if time is exceeded?"** `main` prints TimeLimitExceeded, writes no
  file, score 0. That is why the solver stops at 50/60.
- **"Why 9:1 bundles?"** A village needs 9 food units per 1 other unit per person,
  so loading in 9:1 bundles matches need and wastes no capacity on over-supply.

---

## 5. Cheat sheet

**Run:**

```
make && make checker
./main SampleInputOutput/input3.txt out.txt
./format_checker SampleInputOutput/input3.txt out.txt
```

**Input (6 lines):** time_limit_min / d_max / `w_dry v_dry w_peri v_peri w_other v_other`
/ `N x y ...` cities / `M x y pop ...` villages / `H city W D F alpha ...` helicopters.

**Output per helicopter:** `id num_trips`, then per trip
`dry peri other num_drops (village dry peri other)*`, then `-1`.

**Numbers worth remembering**

- Need per village: 9 * population food, 1 * population other.
- Inner climb length: min(10, 3 * villages).
- Stop time: time_limit_minutes * 50 seconds.
- Invalid score sentinel: -1e9.
- Sample scores in inputSpecs.txt: 0 (input 2, d_max binding) up to the largest
  instance (reported as 2.19e8, notation unclear).

**Three sentences to say out loud:**

1. "It is a vehicle-routing-style problem solved with random-restart hill climbing
   over a compact village-order and trip-count representation."
2. "A deterministic builder expands that representation into trips, and an
   independent evaluator plus an external checker guard validity."
