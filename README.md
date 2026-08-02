# Helicopter Supply Optimization

An AI optimization solver for scheduling helicopter trips to deliver supplies (dry food, perishable food, and other supplies) from cities to villages under capacity and distance constraints.

## Problem Description

Given a set of helicopters, cities (supply depots), and remote villages, the goal is to plan helicopter trips to maximize supply delivery value while respecting:
- Each helicopter's weight and distance capacity per trip
- Fixed and variable trip costs
- A global time limit for the solver

The problem is solved using a search/optimization algorithm that assigns villages to helicopters, allocates resources per trip, and maximizes a weighted objective score.

## Project Structure

```
Disaster-Relief-Helicopter-Routing/
├── main.cpp            # Entry point — connects I/O, solver, and timeout
├── structures.h        # Data structs: Helicopter, Village, Trip, Solution, State
├── io_handler.cpp/.h   # Input parsing and output formatting
├── solver.cpp/.h       # Core optimization logic (search algorithm)
├── format_checker.cpp  # Validates output and computes score
├── Makefile
├── inputSpecs.txt      # Input format specification
└── SampleInputOutput/  # Sample test cases
```

## Tech Stack

- **Language**: C++
- **Build**: GNU Make

## Build & Run

```bash
# Build solver and format checker
make

# Run solver on an input file
./solver < SampleInputOutput/input.txt > output.txt

# Validate and score output
./format_checker < output.txt
```

## Input Format

All data is provided on **6 lines** via stdin:

| Line | Format | Description |
|------|--------|-------------|
| 1 | `T` | Solver time limit in minutes (float) |
| 2 | `D_max` | Maximum cumulative travel distance allowed per helicopter across all its trips (float) |
| 3 | `w1 v1 w2 v2 w3 v3` | Package type specs — dry food (weight, value), perishable food (weight, value), other supplies (weight, value) |
| 4 | `N x1 y1 x2 y2 …` | N cities (supply depots) with 2D coordinates; cities are 1-indexed |
| 5 | `M x1 y1 p1 x2 y2 p2 …` | M villages with 2D coordinates and population; villages are 1-indexed |
| 6 | `H c1 W1 D1 F1 α1 …` | H helicopters, each: home city ID, weight capacity, per-trip distance capacity, fixed trip cost, variable cost per distance unit α |

**Example (input1.txt):**
```
0.1
100
0.01 1 0.1 2 0.005 0.1
1 0 0
2 10 0 100 20 0 300
1 1 50 100 10 1
```
→ 1 city at (0,0); 2 villages (pop 100 at (10,0), pop 300 at (20,0)); 1 helicopter based at city 1 with weight cap 50, distance cap 100, fixed cost 10, α=1.

## Output Format

Output is written to stdout. For each helicopter (in any order):

```
<heli_id> <num_trips>
<dry_pickup> <perish_pickup> <other_pickup> <num_drops> [<village_id> <dry_drop> <perish_drop> <other_drop>] …
… (one line per trip)
-1
```

- `heli_id num_trips` — helicopter ID and total number of trips on that line
- Each trip line lists quantities **picked up** from home city, then the number of drops, followed by each drop's village ID and quantities delivered
- `-1` terminates each helicopter's block
- Helicopters with 0 trips still appear as `<heli_id> 0\n-1`
- Drop quantities per trip must not exceed picked-up quantities
- Total per-trip weight `= Σ(qty × weight)` must not exceed the helicopter's weight capacity
- Per-trip flight distance (city → village₁ → … → villageₙ → city) must not exceed the helicopter's distance capacity
- Cumulative distance across all trips must not exceed `D_max`

## Objective / Scoring

```
Score = Total Value Delivered − Total Trip Costs
```

**Value delivered** to a village (capped by population need):
- Food cap: `9 × population` units total; perishable is counted/valued first (value=2/unit), then dry food (value=1/unit)
- Other supplies cap: `1 × population` units (value=0.1/unit)
- Deliveries beyond the cap earn zero value

**Trip cost** (only charged when a trip has at least one drop):
```
trip_cost = fixed_cost + α × trip_distance
```

The `format_checker` binary validates all constraints and prints the final score.
