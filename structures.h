#ifndef STRUCTURES_H
#define STRUCTURES_H

#include <vector>
#include <cmath> // For sqrt and pow
#include <unordered_map>
using namespace std;

// --- GEOMETRIC & ENTITY STRUCTURES ---

struct Point
{
    double x, y;
};

// --- UTILITY FUNCTIONS ---

/**
 * @brief Calculates the Euclidean distance between two points.
 */
inline double distance(const Point &p1, const Point &p2)
{
    return sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2));
}

// --- PROBLEM & SOLUTION STRUCTURES (remaining definitions are the same) ---

struct PackageInfo
{
    double weight, value;
};

struct Village
{
    int id;
    Point coords;
    int population;
};

struct Helicopter
{
    int id;
    int home_city_id;
    Point coords;
    double weight_capacity;
    double distance_capacity;
    double fixed_cost; // F
    double alpha;
};

struct ProblemData
{
    double time_limit_minutes;
    double d_max;
    vector<PackageInfo> packages;
    vector<Point> cities;
    vector<Village> villages;
    vector<Helicopter> helicopters;
};

struct Drop
{
    int village_id;
    long dry_food;
    long perishable_food;
    long other_supplies;
};

struct Trip
{
    long dry_food_pickup;
    long perishable_food_pickup;
    long other_supplies_pickup;
    vector<Drop> drops;
};

struct HelicopterPlan
{
    int helicopter_id;
    vector<Trip> trips;
};

using Solution = vector<HelicopterPlan>;

class State
{
public:
    ProblemData problem;
    Solution solution;
    unordered_map<int, vector<Village>> heli_vill_map;
    unordered_map<int, int> heli_trip_map;
    unordered_map<int, vector<long>> heli_resource_allocation;

    // Default constructor
    State() = default;

    // Parameterized constructor
    State(const ProblemData &problem,
          const Solution &solution,
          const unordered_map<int, vector<Village>> &heli_vill_map,
          const unordered_map<int, int> &heli_trip_map)
        : problem(problem),
          solution(solution),
          heli_vill_map(heli_vill_map),
          heli_trip_map(heli_trip_map) {}
};

#endif // STRUCTURES_H