#include "solver.h"
#include <iostream>
#include <chrono>
#include <unordered_map>
#include <random>

using namespace std;
using namespace std::chrono;

mt19937 rng(random_device{}());


int randomInt(int low, int high)
{
    uniform_int_distribution<int> dist(low, high);
    return dist(rng);
}

vector<Village> shuffleVillages(vector<Village> &villages)
{
    int n = villages.size();
    for (int i = 0; i < n; i++)
    {
        int rng_Index = randomInt(0, n - 1);
        swap(villages[i], villages[rng_Index]);
    }
    return villages;
}

double evaluateSolution(const ProblemData &problem, Solution &current)
{
    const double INVALID_SCORE = -1e9;
    double d_max = problem.d_max;
    double total_score = 0.0;

    double weight_dry_food = problem.packages[0].weight;
    double weight_perishable_food = problem.packages[1].weight;
    double weight_other_food = problem.packages[2].weight;

    double value_dry_food = problem.packages[0].value;
    double value_perishable_food = problem.packages[1].value;
    double value_other_food = problem.packages[2].value;

    if (problem.villages.empty() || problem.cities.empty() || problem.helicopters.empty())
        return INVALID_SCORE;

    vector<int> food_delivered(problem.villages.size(), 0);
    vector<int> other_delivered(problem.villages.size(), 0);

    for (const auto &plan : current)
    {

        int heli_id = plan.helicopter_id;

        if (heli_id <= 0 || heli_id > (int)problem.helicopters.size())
        {
            return INVALID_SCORE;
        }
        const Helicopter &heli = problem.helicopters[heli_id - 1];

        double heli_total_distance = 0.0; // across all trips for this helicopter
        for (const auto &trip : plan.trips)
        {

            double trip_pickup_weight = (trip.dry_food_pickup * weight_dry_food) + (trip.perishable_food_pickup * weight_perishable_food) + (trip.other_supplies_pickup * weight_other_food);

            if (heli.weight_capacity < trip_pickup_weight)
            {
                return INVALID_SCORE;
            }

            int home_city_idx = heli.home_city_id - 1;
            if (home_city_idx < 0 || home_city_idx >= (int)problem.cities.size())
            {
                return INVALID_SCORE;
            }
            double trip_distance = 0.0;
            Point last_pos = heli.coords;

            long total_drop_dry = 0;
            long total_drop_peri = 0;
            long total_drop_other = 0;
            double trip_value = 0.0;

            for (const auto &drop : trip.drops)
            {
                int village_id = drop.village_id; // 1-based in output format
                if (village_id <= 0 || village_id > (int)problem.villages.size())
                {

                    return INVALID_SCORE;
                }
                const Village &v = problem.villages[village_id - 1];

                trip_distance += distance(last_pos, v.coords);
                last_pos = v.coords;

                long max_food = v.population * 9;
                long remaining_food = max_food - food_delivered[village_id - 1];
                long dry_to_count = min(drop.dry_food, remaining_food);
                long peri_to_count = min(drop.perishable_food, remaining_food - dry_to_count);
                food_delivered[village_id - 1] += dry_to_count + peri_to_count;

                long max_other = v.population;
                long remaining_other = max_other - other_delivered[village_id - 1];
                long other_to_count = min(drop.other_supplies, remaining_other);
                other_delivered[village_id - 1] += other_to_count;


                total_drop_dry += drop.dry_food;
                total_drop_peri += drop.perishable_food;
                total_drop_other += drop.other_supplies;

                trip_value += dry_to_count * value_dry_food + peri_to_count * value_perishable_food + other_to_count * value_other_food;
            }

            trip_distance += distance(last_pos, heli.coords);

            if (trip_distance > heli.distance_capacity)
            {
                return INVALID_SCORE;
            }

            if (total_drop_dry > trip.dry_food_pickup)
            {
                return INVALID_SCORE;
            }
            if (total_drop_peri > trip.perishable_food_pickup)
            {
                return INVALID_SCORE;
            }
            if (total_drop_other > trip.other_supplies_pickup)
            {
                return INVALID_SCORE;
            }

            heli_total_distance += trip_distance;

            double trip_cost = heli.fixed_cost + heli.alpha * trip_distance;

            total_score += trip_value - trip_cost;
        }

        if (heli_total_distance > d_max)
        {
            return INVALID_SCORE;
        }
    }

    return total_score;
}

vector<long> needOfVillage(const Village &village)
{
    long meal_count = 9 * village.population;
    long other_count = village.population;

    return {meal_count, other_count};
}
vector<long> totalNeed(const vector<Village> &villages)
{
    long meal_count = 0;
    long other_count = 0;
    for (const Village &village : villages)
    {
        vector<long> needv = needOfVillage(village);
        meal_count += needv[0];
        other_count += needv[1];
    }
    return {meal_count, other_count};
}

vector<long> currNeed(const vector<Village> &villages, unordered_map<int, vector<long>> &village_needs)
{
    long meal_need = 0;
    long other_need = 0;
    for (auto &village : villages)
    {
        int id = village.id;
        meal_need += village_needs[id][0];
        other_need += village_needs[id][1];
    }
    return {meal_need, other_need};
}
long total_village_needs_for_this_helicopter(vector<Village> villages, unordered_map<int, vector<long>> &village_needs)
{
    long sum = 0;
    for (auto &village : villages)
    {
        int Vill_id = village.id;
        vector<long> needs = village_needs[Vill_id];
        sum += needs[0] + needs[1];
    }
    return sum;
}

double distance_to_nearest_village(const vector<Village> &villages, const Point &p)
{
    double shortest = 1e18;
    for (const auto &village : villages)
    {
        shortest = min(shortest, distance(village.coords, p));
    }
    return shortest;
}

unordered_map<int, vector<Village>> randomVillageAssign(const ProblemData &problem)
{
    unordered_map<int, vector<Village>> heli_vill_map;
    vector<Village> empty_data;
    for (auto &h : problem.helicopters)
    {
        heli_vill_map[h.id] = empty_data;
    }
    for (const auto &village : problem.villages)
    {
        vector<int> heli_ids;
        vector<double> weights;

        for (const auto &helicopter : problem.helicopters)
        {
            double dist = distance(helicopter.coords, village.coords);
            double weight_ratio = helicopter.weight_capacity / village.population;
            double distance_ratio = helicopter.distance_capacity / dist;
            double trip_cost = helicopter.fixed_cost + dist * helicopter.alpha;

            double heli_value = (weight_ratio * distance_ratio) / trip_cost;
            double roundTrip = 2 * dist;
            if (roundTrip <= helicopter.distance_capacity)
            {
                double w = heli_value;
                weights.push_back(w);
                heli_ids.push_back(helicopter.id);
            }
        }

        if (!weights.empty())
        {
            discrete_distribution<int> dist(weights.begin(), weights.end());
            int index = dist(rng);
            heli_vill_map[heli_ids[index]].push_back(village);
        }

        for (auto &h : problem.helicopters)
        {
            if (heli_vill_map[h.id].empty())
            {
                // pick a random village from the whole list
                int v_idx = randomInt(0, (int)problem.villages.size() - 1);
                heli_vill_map[h.id].push_back(problem.villages[v_idx]);
            }
        }
    }
    return heli_vill_map;
}

unordered_map<int, int> randomTripAssign(const ProblemData &problem, const unordered_map<int, vector<Village>> &heli_vill_map)
{
    // lookup table for helicopter data
    unordered_map<int, Helicopter> heliMap;
    unordered_map<int, int> heli_trips;
    for (const auto &h : problem.helicopters)
    {
        heliMap[h.id] = h;
        heli_trips[h.id] = 0;
    }

    for (const auto &entry : heli_vill_map)
    {
        int heli_id = entry.first;
        const vector<Village> &villages = entry.second;
        Helicopter helicopter = heliMap[heli_id];

        vector<long> needs = totalNeed(villages);

        double shortest = distance_to_nearest_village(villages, helicopter.coords);
        int minTrips = 0;
        int maxTrips = helicopter.distance_capacity / (2 * shortest);

        if (maxTrips <= 0)
        {
            heli_trips[heli_id] = 0;
        }
        else
        {
            uniform_int_distribution<int> dist(minTrips, maxTrips);
            heli_trips[heli_id] = dist(rng);
        }

        heli_trips[heli_id] = max(0, heli_trips[heli_id]);
    }

    return heli_trips;
}

vector<long> resource_allocate(const ProblemData &problem, unordered_map<int, vector<Village>> &heli_vill_map, unordered_map<int, int> &heli_trip_map, unordered_map<int, vector<long>> &village_needs, int heli_id)
{
    Helicopter helicopter = problem.helicopters[heli_id - 1];
    vector<Village> &villages = heli_vill_map[heli_id];
    PackageInfo dry = problem.packages[0];
    PackageInfo peri = problem.packages[1];
    PackageInfo other = problem.packages[2];

    vector<long> resource_need = currNeed(villages, village_needs);
    long total_wcap = heli_trip_map[heli_id] * helicopter.weight_capacity;
    long dry_res = 0, peri_res = 0, other_res = 0;

    long meal_need = resource_need[0];
    long other_need = resource_need[1];

    if (total_wcap < other.weight * other_need)
    {
        other_res = total_wcap / other.weight;
        total_wcap -= other.weight * other_res;
    }
    else
    {
        other_res = other_need;
        total_wcap -= other.weight * other_res;
    }

    if (dry.weight < peri.weight)
    {
        if (total_wcap < (dry.weight * meal_need))
        {
            dry_res = total_wcap / dry.weight;
            total_wcap -= dry_res * dry.weight;
        }
        else
        {
            peri_res = (total_wcap - (dry.weight * meal_need)) / (peri.weight - dry.weight);
            if (peri_res >= meal_need)
            {
                peri_res = meal_need;
            }

            dry_res = meal_need - peri_res;
            total_wcap -= peri_res * peri.weight;
            total_wcap -= dry_res * dry.weight;
        }
    }
    else
    {
        if (total_wcap < (peri.weight * meal_need))
        {
            peri_res = total_wcap / peri.weight;
            total_wcap -= peri_res * peri.weight;
        }
        else
        {
            peri_res = meal_need;
            total_wcap -= peri_res * peri.weight;
        }
    }
    // stores the resource allocation [dry,peri,other]
    vector<long> allocated;
    if (total_wcap >= 0)
    {
        allocated.push_back(dry_res);
        allocated.push_back(peri_res);
        allocated.push_back(other_res);
    }
    return allocated;
}

vector<HelicopterPlan> make_plan(const ProblemData &problem, unordered_map<int, vector<Village>> &heli_vill_map, unordered_map<int, int> &heli_trip_map)
{

    vector<HelicopterPlan> plans;

    unordered_map<int, vector<long>> village_needs;
    for (auto &village : problem.villages)
    {
        village_needs[village.id] = needOfVillage(village);
    }

    vector<Village> rem_villages;
    for (const auto &h : problem.helicopters)
    {

        HelicopterPlan plan;
        plan.helicopter_id = h.id;
        double D_max = problem.d_max;
        double total_dist_covered_by_helicopter = 0;

        int trips = heli_trip_map[h.id];
        vector<Village> &villages = heli_vill_map[h.id];

        vector<long> resources = resource_allocate(problem, heli_vill_map, heli_trip_map, village_needs, h.id);
        long dry_total = resources[0];
        long peri_total = resources[1];
        long other_total = resources[2];

        PackageInfo dry = problem.packages[0];
        PackageInfo peri = problem.packages[1];
        PackageInfo other = problem.packages[2];

        
        int village_count = villages.size();
        int curr_vill = 0;
        for (int i = 0; i < trips; i++)
        {

            long total_needs = total_village_needs_for_this_helicopter(villages, village_needs);
            if (total_needs <= 0 || total_dist_covered_by_helicopter > D_max)
            {
                break;
            }

            Trip trip;
            double wcap = h.weight_capacity;
            double dist_covered = 0;
            Point curr_location = h.coords;

            long peri_cnt = 0;
            long dry_cnt = 0;
            long other_cnt = 0;


            long peri_other_pairs = min((int)(wcap / (9 * peri.weight + other.weight)),
                                        min((int)(peri_total - peri_cnt) / 9, (int)other_total));
            peri_cnt += 9 * peri_other_pairs;
            other_cnt += peri_other_pairs;
            wcap -= peri_other_pairs * (9 * peri.weight + other.weight);

            long dry_other_pairs = min((long)(wcap / (9 * dry.weight + other.weight)),
                                       min((long)(dry_total - dry_cnt) / 9, (long)other_total - other_cnt));

            dry_cnt += 9 * dry_other_pairs;
            other_cnt += dry_other_pairs;
            wcap -= dry_other_pairs * (9 * dry.weight + other.weight);

            trip.dry_food_pickup = dry_cnt;
            trip.perishable_food_pickup = peri_cnt;
            trip.other_supplies_pickup = other_cnt;

            dry_total -= dry_cnt;
            peri_total -= peri_cnt;
            other_total -= other_cnt;

            // drop assignments
            long dry_picked = trip.dry_food_pickup;
            long peri_picked = trip.perishable_food_pickup;
            long other_picked = trip.other_supplies_pickup;
            long rem_resources = dry_picked + peri_picked + other_picked;

            long drop_cnt = 0;
            while (curr_vill < village_count && rem_resources > 0)
            {
                int vill_id = villages[curr_vill].id;
                long &meal_need = village_needs[vill_id][0];
                long &other_need = village_needs[vill_id][1];

                
                // If village need is already satisfied, move to next
                if (meal_need == 0 && other_need == 0)
                {
                    curr_vill++;
                    continue;
                }

                // Temporary variables to rollback if needed
                long tmp_dry_picked = dry_picked;
                long tmp_peri_picked = peri_picked;
                long tmp_other_picked = other_picked;
                long tmp_meal_need = meal_need;
                long tmp_other_need = other_need;

                Drop drop;
                drop.village_id = vill_id;

                // --- Other supplies ---
                if (other_need > other_picked)
                {
                    drop.other_supplies = other_picked;
                    other_need -= other_picked;
                    other_picked = 0;
                }
                else
                {
                    drop.other_supplies = other_need;
                    other_picked -= other_need;
                    other_need = 0;
                }

                // --- Dry food ---
                if (meal_need > dry_picked)
                {
                    drop.dry_food = dry_picked;
                    meal_need -= dry_picked;
                    dry_picked = 0;
                }
                else
                {
                    drop.dry_food = meal_need;
                    dry_picked -= meal_need;
                    meal_need = 0;
                }

                // --- Perishable food ---
                if (meal_need > peri_picked)
                {
                    drop.perishable_food = peri_picked;
                    meal_need -= peri_picked;
                    peri_picked = 0;
                }
                else
                {
                    drop.perishable_food = meal_need;
                    peri_picked -= meal_need;
                    meal_need = 0;
                }

                // Update distances
                dist_covered += distance(curr_location, villages[curr_vill].coords);
                total_dist_covered_by_helicopter += distance(curr_location, villages[curr_vill].coords);
                curr_location = villages[curr_vill].coords;

                // Check if helicopter exceeds distance capacity
                if ((dist_covered + distance(villages[curr_vill].coords, h.coords) > h.distance_capacity) ||
                    (total_dist_covered_by_helicopter + distance(villages[curr_vill].coords, h.coords) > D_max))
                {
                    // rollback distances
                    dist_covered -= distance(curr_location, villages[curr_vill].coords);
                    total_dist_covered_by_helicopter -= distance(curr_location, villages[curr_vill].coords);
                    break;
                }

                // If any resources dropped, add to trip
                if (drop.dry_food + drop.perishable_food + drop.other_supplies > 0)
                {
                    trip.drops.push_back(drop);
                    drop_cnt++;
                }
                else
                {
                    // rollback to previous state and move to next village
                    dry_picked = tmp_dry_picked;
                    peri_picked = tmp_peri_picked;
                    other_picked = tmp_other_picked;
                    meal_need = tmp_meal_need;
                    other_need = tmp_other_need;

                    // rollback distances
                    dist_covered -= distance(curr_location, villages[curr_vill].coords);
                    total_dist_covered_by_helicopter -= distance(curr_location, villages[curr_vill].coords);

                    curr_vill++;
                }

                // Recompute remaining resources
                rem_resources = dry_picked + peri_picked + other_picked;

                // Safety check: if no resources left, exit loop
                if (rem_resources == 0)
                    break;
            }

            if (drop_cnt != 0)
            {
                total_dist_covered_by_helicopter += distance(curr_location, h.coords);
                plan.trips.push_back(trip);
            }
        }

        plans.push_back(plan);
    }

    return plans;
}

// random solution generator
State randomSample(const ProblemData &problem)
{

    Solution sample;
    // map helicopter_id, villages
    unordered_map<int, vector<Village>> heli_vill_map = randomVillageAssign(problem);
    // trip assignments
    unordered_map<int, int> heli_trip_map = randomTripAssign(problem, heli_vill_map);
    // what to carry in total

    // make trips and drops also calculate value side by side (return vector<helicopter> plan)
    vector<HelicopterPlan> plans = make_plan(problem, heli_vill_map, heli_trip_map);

    sample = plans;
    State randomState(problem, sample, heli_vill_map, heli_trip_map);

    return randomState;
}

State randomNeighbor(State &curr_state)
{
    Solution neighbour;

    unordered_map<int, vector<Village>> &heli_vill_map = curr_state.heli_vill_map;
    unordered_map<int, int> &heli_trip_map = curr_state.heli_trip_map;

    int no_of_helicopters = curr_state.problem.helicopters.size();
    int h_id = curr_state.problem.helicopters[randomInt(0, no_of_helicopters - 1)].id;

    int choice = randomInt(0, 2);
    if (choice == 0)
    {
        // shuffle village order in any random helicopter
        vector<Village> &villages = heli_vill_map[h_id];
        villages = shuffleVillages(heli_vill_map[h_id]);
        heli_vill_map[h_id] = villages;
    }
    else if (choice == 1)
    {
        // change trip assignments
        int trips = heli_trip_map[h_id];
        heli_trip_map[h_id] = max(0, randomInt(trips - 2, trips + 2));
    }
    else
    {
        // shuffle village as well as change trips
        vector<Village> villages = shuffleVillages(heli_vill_map[h_id]);
        heli_vill_map[h_id] = villages;

        int trips = heli_trip_map[h_id];
        heli_trip_map[h_id] = max(0, randomInt(trips - 2, trips + 2));
    }

    vector<HelicopterPlan> plans = make_plan(curr_state.problem, heli_vill_map, heli_trip_map);
    // then assign resources
    neighbour = plans;

    State neighbourState(curr_state.problem, neighbour, heli_vill_map, heli_trip_map);
    return neighbourState;
}
Solution solve(const ProblemData &problem)
{
    auto start = high_resolution_clock::now();
    // cout << "Starting solver..." << endl;

    Solution Champion;
    for (unsigned long int h = 1; h < 30; h++)
    {
        HelicopterPlan hp;
        hp.helicopter_id = h;
        hp.trips = {}; // no trips
        Champion.push_back(hp);
    }
    double champ_value = 0;

    while (true)
    {

        State current = randomSample(problem);
        double curr_value = evaluateSolution(problem, current.solution);

        int loop_size = min(10, (int)problem.villages.size() * 3);
        for (int i = 0; i < loop_size; i++)
        {
            auto now = high_resolution_clock::now();
            double elapsed = duration_cast<duration<double>>(now - start).count();
            if (elapsed >= problem.time_limit_minutes * 50)
            {
                goto TIME_UP; // stop and return current solution
            }

            State neighbour = randomNeighbor(current);
            double neighbour_val = evaluateSolution(problem, neighbour.solution);
            if (neighbour_val > champ_value)
            {
                champ_value = neighbour_val;
                Champion = neighbour.solution;
            }
            if (neighbour_val > curr_value)
            {
                current = neighbour;
                curr_value = neighbour_val;
            }
        }
    }
TIME_UP:
    // cout << "Solver finished." << endl;
    return Champion;
}