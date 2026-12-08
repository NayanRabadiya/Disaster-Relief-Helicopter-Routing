# Flood Relief Supply Planner

A C++ solver that schedules helicopter trips carrying dry food, perishable
food, and other supplies from city depots to flood-affected villages, under
per-trip weight/distance limits and a per-helicopter cumulative distance
budget, so as to maximize a value-minus-cost objective within a wall-clock
time limit.

## 1. Problem Statement

The instance (`ProblemData` in `structures.h`) is built from six input lines:
a solver time budget `time_limit_minutes`, a global cumulative-distance cap
`d_max`, three `PackageInfo` records (`weight`, `value` for dry food,
perishable food and "other" supplies), a list of `cities` (2D `Point`
depots), a list of `Village` records (`id`, `coords`, `population`), and a
list of `Helicopter` records (`id`, `home_city_id`, `coords`,
`weight_capacity`, `distance_capacity`, `fixed_cost`, `alpha`).

Each helicopter starts and ends every trip at its home city. In a single
trip it can pick up some quantity of each package type (bounded by
`weight_capacity`), fly to a sequence of villages dropping supplies, and
return home; the round-trip flight distance for that one trip must not
exceed the helicopter's own `distance_capacity`. Across *all* of its trips,
a helicopter's summed flight distance must not exceed the shared,
instance-wide `d_max` — note `d_max` is a single scalar applied identically
to every helicopter, not a per-helicopter field.

Each village has a capped need: at most `9 * population` combined units of
dry + perishable food, and at most `1 * population` units of other
supplies; anything delivered beyond those caps earns no value. A
`HelicopterPlan` is the ordered list of `Trip`s for one helicopter, and each
`Trip` records how much of each package type was picked up plus a list of
`Drop`s (`village_id`, `dry_food`, `perishable_food`, `other_supplies`). The
full `Solution` is `vector<HelicopterPlan>`, one entry per helicopter. The
objective is `Total Value Delivered − Total Trip Cost`, where a trip's cost
is `fixed_cost + alpha * trip_distance`. The solver must return a solution
within `time_limit_minutes` (enforced by `main.cpp` at the process level);
exceeding it makes `main` report a score of 0 and skip writing output.

## 2. Approach / Algorithm

`solve()` in `solver.cpp` implements **repeated random-restart stochastic
hill climbing**. There is no temperature schedule, no probabilistic
acceptance of worse states, and no simulated annealing — every accept/reject
decision is a strict `>` comparison. This is a deliberately simple design:
instead of tuning a cooling schedule or a neighborhood-exhaustive local
search, the algorithm leans on cheap, structurally-valid random sampling
(`randomSample`) to generate diverse starting points, and uses a very short
greedy climb (at most 10 steps) to polish each one before discarding it and
trying again. Because `make_plan` (the routine that turns an assignment into
concrete trips) already enforces weight/distance feasibility while it
builds a trip, most sampled and neighboring states are feasible by
construction, so a pure greedy-accept hill climb is enough to make local
progress without needing to reason about infeasible intermediate states.

**Outer restart loop.** `solve()` first seeds a fallback `Champion`: 29
`HelicopterPlan` entries (ids 1–29, all with zero trips) with
`champ_value = 0`. This count is hard-coded and unrelated to the instance's
actual helicopter total — it exists purely so that if nothing ever beats a
score of 0, the function still has a well-formed "no helicopter flies"
solution to return. The `while (true)` loop then, on every iteration, calls
`randomSample(problem)` to build a completely new `State` from scratch
(new village assignment, new trip counts, new concrete plan) and evaluates
it as `curr_value`. There is no carry-over between restarts — each pass
starts cold, which is what gives the search its diversity, at the cost of
never deeply exploring any one region of the search space.

**Inner hill-climbing phase.** From that fresh sample, the loop runs
`loop_size = min(10, villages.size() * 3)` inner iterations. Each iteration
first checks the wall-clock budget (see below); if time remains, it calls
`randomNeighbor(current)` to mutate the current state, scores the result
with `evaluateSolution`, and applies two independent comparisons: (1) if
the neighbor beats `champ_value`, it becomes the new global `Champion`
regardless of whether the inner search keeps exploring from it; (2) if the
neighbor beats `curr_value`, `current` is replaced by the neighbor so the
climb continues from there. A neighbor that is merely equal or worse is
simply discarded — there is no sideways-move tolerance, so the climb can
stall on a plateau for the remainder of the inner loop. Because
`champ_value` tracking is decoupled from `curr_value`/`current`, a
transient high-scoring neighbor is never lost even if the hill-climb
subsequently wanders toward a worse `current` before the inner loop ends.

**Termination.** Elapsed time is measured once per inner-loop iteration
against `start` (captured at the very top of `solve`). When
`elapsed_seconds >= problem.time_limit_minutes * 50`, the code jumps via
`goto TIME_UP` straight out of both loops and returns `Champion`
immediately, mid-restart if necessary. Since `main.cpp` separately enforces
the real deadline at `time_limit_minutes * 60` seconds and only writes
output if `solve()` returned before that deadline, the `* 50` cutoff is a
deliberate early stop: it hands back roughly `10 * time_limit_minutes`
seconds of slack for `solve()` to unwind its call stack and for
`writeOutputData` to run before `main`'s own check would discard the run
entirely.

## 3. Data Structures & Representation

A solution is represented at two levels. The **output-level**
representation is `Solution = vector<HelicopterPlan>`— exactly what
`writeOutputData` serializes. The **search-level** representation is the
`State` class, which bundles the `ProblemData`, the current `Solution`, and
two maps that actually drive search: `heli_vill_map` (helicopter id → the
ordered list of `Village`s it visits) and `heli_trip_map` (helicopter id →
its trip count). This split matters: every search move (`randomNeighbor`)
mutates only `heli_vill_map`/`heli_trip_map`, never the `Trip`/`Drop` data
directly, and then calls `make_plan` to deterministically rebuild the full
`Solution` from those maps, recomputing every village's remaining need from
scratch. Mutating the compact high-level representation and re-deriving the
low-level one keeps every generated state constructively feasible instead
of requiring ad-hoc patching of trip/drop lists. A third `State` field,
`heli_resource_allocation`, is declared but never populated or read
anywhere — dead code left over from an earlier design.

Constraint checking happens twice, independently. `make_plan` enforces
feasibility *while building* a trip — it stops extending a trip once
projected distance would exceed either the helicopter's `distance_capacity`
or the fleet-wide `d_max`, and sizes pickups so they never exceed
`weight_capacity`. `evaluateSolution` then re-derives and re-checks every
constraint from the finished `Solution` alone (helicopter/village id bounds,
per-trip weight vs. `weight_capacity`, per-trip distance vs.
`distance_capacity`, drops not exceeding pickups, cumulative distance vs.
`d_max`), returning a sentinel `INVALID_SCORE = -1e9` on any violation. This
duplication makes `evaluateSolution` act as the sole source of truth for
scoring/acceptance, independent of whatever assumptions `make_plan` made.

## 4. Key Implementation Details

**Initial sampling.** `randomVillageAssign` scores each helicopter for each
village with a heuristic `(weight_capacity/population * distance_capacity/
dist) / (fixed_cost + alpha*dist)`, restricted to helicopters whose round
trip (`2*dist`) fits their `distance_capacity`, and picks one via a
weighted `discrete_distribution` (better-scoring helicopters are more
likely, not guaranteed — this is where most of the run-to-run randomness
enters). If no helicopter qualifies for a village, that village is left
unassigned for this sample. After each village is processed, the function
sweeps *all* helicopters and force-assigns any helicopter that still has an
empty village list one uniformly random village from the whole instance —
this check re-runs on every village iteration (an O(villages × helicopters)
pass embedded in the outer loop), which is redundant but guarantees every
helicopter ends up with at least one village by the time the function
returns. `randomTripAssign` then draws, per helicopter, a trip count
uniformly between 0 and `distance_capacity / (2 * nearest_village_dist)` —
a rough upper bound, not an exact feasibility count, so `make_plan` may
still cut a helicopter's trips short later.

**Resource allocation (`resource_allocate`).** Given a helicopter's total
weight budget across all trips (`trips * weight_capacity`) and its
villages' summed remaining need, it fills "other supplies" first up to need
or budget, then greedily fills whichever of dry/perishable food has the
lower per-unit weight as far as budget and need allow, only then filling
the other food type — a simple cheapest-first packing rule rather than an
optimal knapsack.

**Trip construction (`make_plan`).** Pickup quantities are built as
bundles: `peri_other_pairs` and `dry_other_pairs`, each representing units
of a 9-food-to-1-other ratio (mirroring villages' actual 9:1 need ratio),
bounded by weight capacity and remaining totals. The function then walks
the helicopter's village list from a *persistent* `curr_vill` index that is
declared once per helicopter and carried across trips — so trip 2 resumes
scanning from wherever trip 1 left off rather than restarting at the front
of the list. For each village it uses temporary copies (`tmp_dry_picked`,
`tmp_meal_need`, etc.) to tentatively compute a drop, checks whether the
resulting distance-plus-return-leg would exceed the per-trip or fleet-wide
budget, and rolls the tentative state back and breaks out of the trip early
if so; if a village's need is already fully met it is skipped without
consuming a drop slot; a trip that ends with zero drops is discarded rather
than appended to the plan.

**Neighbor generation (`randomNeighbor`).** Picks one random helicopter and
applies one of three uniformly chosen moves: (0) shuffle that helicopter's
village visiting order, (1) perturb its trip count by a random amount in
`[-2, +2]` (clamped at 0), or (2) both together. `make_plan` is re-run on
the mutated maps to produce the neighbor's `Solution`. `shuffleVillages`
swaps each element with a uniformly random index over the whole array —
not a strict Fisher–Yates, but sufficient to randomize order. Because only
one helicopter is perturbed per move, each neighbor differs from `current`
in a fairly small, local way, which is what makes the strict-improvement
hill climb able to make incremental progress at all.

**Randomness and a scoring nuance.** A single `mt19937 rng(random_device{}
())` seeds non-deterministically at startup, so runs are not reproducible.
Separately, `evaluateSolution` counts dry food toward a village's food cap
before perishable food, whereas `format_checker.cpp`'s independent scorer
counts perishable before dry — a minor discrepancy between the solver's
internal fitness function and the official external scorer that only
matters when a village's combined delivery overshoots its cap.

## 5. Input / Output Format

Per `io_handler.cpp` and the sample files in `SampleInputOutput/`, input is
six whitespace-separated lines read from a file (not stdin):

1. `time_limit_minutes` (float)
2. `d_max` (float) — shared cumulative distance cap
3. `w_dry v_dry w_peri v_peri w_other v_other` — weight and value per unit
   of each package type
4. `N x1 y1 x2 y2 ...` — N cities, 1-indexed
5. `M x1 y1 p1 x2 y2 p2 ...` — M villages (coords + population), 1-indexed
6. `H c1 W1 D1 F1 a1 ...` — H helicopters: home city id, weight capacity,
   per-trip distance capacity, fixed cost, alpha (cost per unit distance)

Output (`writeOutputData`) is written to a file, one block per helicopter:
a header line `<heli_id> <num_trips>`, then one line per trip —
`<dry_pickup> <perish_pickup> <other_pickup> <num_drops>` followed by
`<village_id> <dry_drop> <perish_drop> <other_drop>` repeated per drop —
and a trailing `-1` terminating the block. Helicopters with zero trips
still emit their header and a lone `-1`.

`format_checker.cpp` re-parses both files, independently replays every
constraint, computes the capped value per village and total trip cost, and
prints the final `Objective Score`, returning `-1` if any constraint was
violated anywhere in the output.

## 6. How to Build / Run

The `Makefile` builds two targets with `g++ -std=c++17 -Wall -O2`:

```
make          # builds ./main from main.cpp, io_handler.cpp, solver.cpp
make checker  # builds ./format_checker from format_checker.cpp + io_handler.o
make clean    # removes binaries and object files
```

Both programs take the input and output paths as command-line arguments
(not stdin/stdout):

```
./main <input_file> <output_file>
./format_checker <input_file> <output_file>
```

`main` prints how long the solver took and, if it ran past
`time_limit_minutes`, reports `TimeLimitExceeded` and exits without writing
output (implying a score of 0 for that run).

## 7. Results / Observations

`inputSpecs.txt` lists final objective scores the solver reached on 16
numbered test instances, ranging from 0 (on a distance-constrained
"DMax binding" instance, where the random-restart search never found a
positive-scoring feasible plan) up to roughly 2.19e8 on the largest instance
tested. No timing breakdowns or convergence data beyond these final scores
are recorded in the repository.

## Usage

This is a step-by-step walkthrough for building the solver, running it on an
instance, and validating the result, based solely on what `Makefile`,
`main.cpp`, `io_handler.cpp`, and `format_checker.cpp` actually do.

### Prerequisites (required)

- A `g++` capable of `-std=c++17` (the only flags the `Makefile` passes are
  `-std=c++17 -Wall -O2`; no version is pinned beyond that language
  standard).
- `make`, plus a shell providing `rm` for `make clean` — the `Makefile`'s
  `clean` rule calls `rm -f` directly, so on Windows you need a Unix-like
  environment that supplies both `make` and `rm` (e.g. MSYS2/MinGW-w64, Git
  Bash with `make` installed, or WSL). This is not verified by the code
  itself, just implied by the `Makefile`'s use of `rm -f`; if you build with
  MSVC/`cl.exe` directly instead of `make`+`g++`, you are on your own for
  compiling the three `.cpp` files with C++17 enabled.
- No external libraries — everything used (`<chrono>`, `<random>`,
  `<fstream>`, etc.) is standard library only.

### 1. Build (required)

From this directory:

```
make          # builds ./main (or ./main.exe) from main.cpp, io_handler.cpp, solver.cpp
```

This produces the `main` executable (`$(EXEC)` in the `Makefile`). Optional
extra targets:

```
make checker  # builds ./format_checker from format_checker.cpp + io_handler.o (optional, for verification — see step 3)
make clean    # removes main, format_checker, and all .o files
```

### 2. Run the solver (required)

`main.cpp` requires exactly two command-line arguments — an input file path
and an output file path — passed positionally, not via stdin/stdout or
flags:

```
./main <input_file> <output_file>
```

For example, using the smallest bundled sample,
`SampleInputOutput/input1.txt`:

```
./main "SampleInputOutput/input1.txt" my_output.txt
```

**Input file format** (six whitespace-separated lines, parsed by
`readInputData` in `io_handler.cpp`). Concrete example —
`SampleInputOutput/input3.txt`:

```
1
200
0.01 1 0.1 2 0.005 0.1
2 0 0 100 100
2 20 20 200 80 80 400
2 1 100 100 20 1  2 200 80 30 2
```

Read line by line, this means:

1. `time_limit_minutes` = `1` — wall-clock budget for the solver, in
   minutes.
2. `d_max` = `200` — the single, fleet-wide cumulative-distance cap shared
   by every helicopter.
3. `w_dry v_dry w_peri v_peri w_other v_other` = `0.01 1 0.1 2 0.005 0.1` —
   weight and value per unit of dry food, perishable food, and other
   supplies, in that fixed order.
4. `N x1 y1 x2 y2 ...` = `2 0 0 100 100` — `N=2` cities, 1-indexed, at
   `(0,0)` and `(100,100)`.
5. `M x1 y1 p1 x2 y2 p2 ...` = `2 20 20 200 80 80 400` — `M=2` villages,
   1-indexed: village 1 at `(20,20)` with population `200`, village 2 at
   `(80,80)` with population `400`.
6. `H c1 W1 D1 F1 a1 ...` = `2 1 100 100 20 1  2 200 80 30 2` — `H=2`
   helicopters: helicopter 1 is based at city `1`, with weight capacity
   `100`, per-trip distance capacity `100`, fixed cost `20`, alpha (cost per
   unit distance) `1`; helicopter 2 is based at city `2`, weight capacity
   `200`, distance capacity `80`, fixed cost `30`, alpha `2`.

There is no separate config file or CLI flag for time limit, `d_max`, or any
other parameter — every tunable value comes from these six input lines.

Other ready-to-use instances are in `SampleInputOutput/` (`input1.txt`
through `input13.txt`; `input14.txt` is an empty file and has no
corresponding output).

### 3. Read the output (informational)

`main` writes the solution to `<output_file>` via `writeOutputData`, one
block per helicopter, and also prints solver timing to stdout (e.g.
`Solver completed in X seconds.`). If the solver's wall-clock time exceeds
`time_limit_minutes * 60` seconds, `main` instead prints
`TimeLimitExceeded: ...` to stderr, prints
`This instance will receive a score of 0.` to stdout, and returns without
writing the output file at all — check for this before assuming
`<output_file>` was produced.

Corresponding output for `input3.txt` — `SampleInputOutput/output3.txt`:

```
1 3
100 100 30 2 1 75 50 20 2 25 50 10
50 150 40 2 1 25 100 20 2 25 50 20
50 200 0 1 1 50 200 0
-1
2 1
20 100 0 1 2 20 100 0
-1
```

Format, per helicopter block:

- Header line: `<helicopter_id> <num_trips>` (e.g. `1 3` — helicopter 1 took
  3 trips).
- One line per trip: `<dry_pickup> <perish_pickup> <other_pickup>
  <num_drops>` followed by `<num_drops>` repetitions of
  `<village_id> <dry_drop> <perish_drop> <other_drop>`, all on the same
  line. E.g. `100 100 30 2 1 75 50 20 2 25 50 10` is a trip that picked up
  100 dry / 100 perishable / 30 other units and made 2 drops: 75/50/20 at
  village 1, then 25/50/10 at village 2.
- A trailing `-1` line terminates each helicopter's block. A helicopter with
  zero trips still emits its header line followed immediately by a lone
  `-1` (see helicopter 2's `2 1` block above, which has exactly one trip
  before its `-1`; a genuinely zero-trip helicopter would instead show
  `<id> 0` followed directly by `-1`).

### 4. Verify the output (optional, recommended)

`format_checker.cpp` independently re-parses both the input and output
files, replays every constraint (weight capacity, per-trip distance
capacity, `d_max`, drops-not-exceeding-pickups, per-village value capping),
and prints a final objective score — or `-1` if any constraint is violated
anywhere in the output. Build and run it against the same two files you
used with `main`:

```
make checker
./format_checker <input_file> <output_file>
```

For instance, following on from step 2:

```
./format_checker "SampleInputOutput/input3.txt" "SampleInputOutput/output3.txt"
```

This prints `Total Value Gained`, `Total Trip Cost`, the computed
`Objective Score`, a `*** WARNING ...` line for every violated constraint
(if any), and a final `FINAL SCORE: <value>` line. Note the scoring
discrepancy already flagged in section 4 above: `format_checker`'s capping
order (perishable food counted before dry food) differs from
`evaluateSolution`'s internal order (dry before perishable) inside
`solver.cpp`, so `format_checker`'s score is the authoritative one to trust,
not necessarily the score `solve()` computed internally for the same
solution.

### Ambiguities not resolved by the code

- The `Makefile`'s `clean` target assumes a POSIX-style shell (`rm -f`);
  nothing in the repository specifies which build environment (native
  Linux, WSL, MSYS2/MinGW, Git Bash, etc.) is expected on Windows.
- Nothing in `main.cpp`, `io_handler.cpp`, or the `Makefile` supports
  reading from stdin/writing to stdout, an alternate config file, or
  command-line flags for `time_limit_minutes` / `d_max` — these are only
  ever set via the input file's first two lines, so there is no way to
  override them at invocation time.
- `SampleInputOutput/input14.txt` is a 0-byte file with no matching
  `output14.txt`, and `inputSpecs.txt` leaves the expected scores for
  instances 13–15 blank — these appear to be incomplete entries rather than
  documented edge cases.
