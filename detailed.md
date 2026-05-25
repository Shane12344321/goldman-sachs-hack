# Drone Routing Engine — Complete Implementation Plan

## Part 1: Problem Formalization
### What this problem actually is
This is a **Multi-Vehicle, Capacitated, Time-Windowed Routing Problem (CVRPTW)** with three additional complicating layers:
1. **Dynamic spatial obstacles** (NFZs with time windows — not just delivery time windows).
2. **Payload-dependent energy** (not a fixed cost edge — energy changes within a trip as packages drop off).
3. **Mid-route recharging** (charging stations with limited slots, acting like secondary depots).

This places it firmly beyond standard VRPTW and closer to the **Electric Vehicle Routing Problem with Time Windows (E-VRPTW)**, where battery anxiety and recharging decisions are first-class concerns — except here, recharging is optional and the energy model is nonlinear per leg (payload-dependent).

The OR-Tools VRPTW framing models time windows as dimension constraints on the routing model, where each node has an earliest and latest allowable arrival time. We will borrow this concept but implement it manually, since OR-Tools is unavailable and our constraints are geometric, not graph-based.

---

## Part 2: State Representation

### 2.1 Core Structs
```cpp
struct Point {
    double x, y;
};

struct NFZ {
    string shape; // "circle" or "rectangle"
    Point center; // for circle
    double radius; // for circle
    vector<Point> corners; // for rectangle: [[x_min, y_min], [x_max, y_max]]
    double T_start, T_end;
};

struct Delivery {
    string id;
    Point loc;
    double weight;
    double deadline;
};

struct Drone {
    string id;
    double max_payload;
};

struct ChargingStation {
    Point loc;
    int slots;
};

// Runtime state per drone
struct DroneState {
    string id;
    double battery;          // current energy [0, 500]
    double payload;          // current total package weight on board
    Point position;          // current location
    double current_time;
    vector<string> carrying; // delivery ids currently held
};

// One step in the output path
enum class ActionType {
    PICKUP,
    DELIVER,
    CHARGE,
    CHARGE_COMPLETE,
    WAIT,
    WAYPOINT,
    RETURN
};

struct PathNode {
    double x, y, t;
    ActionType action;
    vector<string> delivery_ids; // for PICKUP
    string delivery_id;          // for DELIVER
};

// A complete trip plan for one drone
struct TripPlan {
    string drone_id;
    vector<PathNode> path;
};
```

### 2.2 Global Planner State
```cpp
struct PlannerState {
    vector<DroneState> drones;
    map<string, bool> delivered;       // delivery_id -> done?
    map<int, int> station_occupancy;   // station index -> drones currently charging
    double global_makespan;
};
```

---

## Part 3: Hard Constraints vs Soft Objectives

### Hard Constraints (Violation = Score 0)
| # | Constraint | Description |
|---|------------|-------------|
| **H1** | **Path Structure** | Path starts with `PICKUP` at warehouse, ends with `RETURN` |
| **H2** | **Monotonic Time** | Time must be monotonically non-decreasing |
| **H3** | **Speed-Distance Coherence** | Travel time between consecutive points = Euclidean distance (speed = 1) |
| **H4** | **Battery Non-negative** | Battery must never go below 0 |
| **H5** | **Payload Capacity** | Payload never exceeds drone's `max_payload` |
| **H6** | **NFZ Avoidance** | No path segment passes through an active NFZ |
| **H7** | **Delivery Coordinates** | Delivery coordinates must be exact |
| **H8** | **Deadlines** | Delivery arrives $\le$ deadline |
| **H9** | **Uniqueness** | Each delivery delivered exactly once |
| **H10**| **Warehouse Pickups** | `PICKUP` only occurs at warehouse coordinates |

### Soft Objectives (Affects Score)
| # | Objective | Direction | Weight / Factor |
|---|------------|-----------|-----------------|
| **S1** | `successful_deliveries` | Maximize | $+100$ per successful delivery |
| **S2** | `total_energy` | Minimize | $-0.1$ per unit energy consumed |
| **S3** | `makespan` | Minimize | $-0.05$ per timestep |

> [!IMPORTANT]
> **Key Insight**: Missing a delivery loses 100 points but only saves ~10–50 energy points. Therefore, completing all deliveries on time is almost always the dominant objective. Never skip a delivery unless it is truly infeasible.

---

## Part 4: Core Invariants
These must hold at every point during simulation and in the final manifest:
1. **Time coherence**: For every consecutive pair $(A, B)$ in a drone's path: `B.t - A.t == dist(A, B)` (plus any wait time explicitly modeled at $A$).
2. **Battery coherence**: After each leg, `battery -= dist * (1 + payload_at_departure_of_leg)`; battery $\ge 0$ always.
3. **Payload coherence**: After `DELIVER` action, drone's payload decreases by that package weight.
4. **NFZ coherence**: For every segment $(A \rightarrow B)$ departing at time $t_0$, no point $P$ on the segment is inside an active NFZ at time $t_0 + \text{dist}(A, P)$.
5. **Delivery uniqueness**: Once a `delivery_id` appears in a `DELIVER` node, it cannot appear again.
6. **Warehouse constraint**: All `PICKUP` actions occur at `(map_size[0]/2, map_size[1]/2)` exactly.

---

## Part 5: Internal Architecture (Single File)
The solution is organized in C++ as a structured single-file architecture to ensure simple compilation and predictable deployment:

```
// ─────────────────────────────────────────────────
// SECTION 1: Includes + constants
// SECTION 2: Structs (problem input types)
// SECTION 3: Structs (planner/output types)
// SECTION 4: Geometry engine
// SECTION 5: NFZ intersection engine
// SECTION 6: Energy model
// SECTION 7: Charging logic
// SECTION 8: Path builder (segment-level)
// SECTION 9: Route planner (trip-level)
// SECTION 10: Multi-drone coordinator
// SECTION 11: Manifest validator
// SECTION 12: Optimizer hooks
// SECTION 13: JSON I/O
// SECTION 14: main()
// ─────────────────────────────────────────────────
```

---

## Part 6: Geometry Engine

### 6.1 Primitives needed
- `double dist(Point a, Point b)`
- `bool point_in_circle(Point p, Point center, double radius)`
- `bool point_in_rect(Point p, Point corner_min, Point corner_max)`
- `bool point_in_nfz(Point p, NFZ& nfz)`

### 6.2 Segment–NFZ intersection (The Critical Function)
For a segment from $A$ to $B$, departing at time $t_0$:

#### Circle NFZ
Parametric form of path: $P(s) = A + s(B-A)$ for $s \in [0,1]$.
The drone reaches $P(s)$ at time $t = t_0 + s \cdot d$, where $d = \text{dist}(A,B)$.

The circular NFZ is active at $P(s)$ if and only if:
1. $t_0 + s \cdot d \in [T_{\text{start}}, T_{\text{end}}]$
2. $|P(s) - \text{center}| \le \text{radius}$

**Solution**: Solve the quadratic equation in $s$:
$$|A + s(B-A) - \text{center}|^2 \le \text{radius}^2$$
This yields an overlap interval $[s_1, s_2]$. The segment is blocked if and only if this interval overlaps with:
$$\left[\max\left(0, \frac{T_{\text{start}}-t_0}{d}\right), \min\left(1, \frac{T_{\text{end}}-t_0}{d}\right)\right]$$

#### Rectangle NFZ
Clip the segment against the axis-aligned bounding box (AABB) using the Cohen–Sutherland or parametric clipping algorithm (Liang-Barsky). This gives a segment interval $[s_{\text{enter}}, s_{\text{exit}}] \in [0,1]$. Then check time overlap against $[T_{\text{start}}, T_{\text{end}}]$ using the same linear scaling $t = t_0 + s \cdot d$.

### 6.3 Numerical Stability
- Use `1e-9` epsilon for all double point-equality comparisons.
- When checking NFZ boundaries during planning, add a small epsilon outward (e.g., `radius + 1e-6` or a dynamic clearance buffer) to avoid boundary-grazing false negatives.
- Clamp calculated $s$ values to $[0.0, 1.0]$ with safety margin before interval logic.

---

## Part 7: NFZ Intersection Engine

### 7.1 Key function signatures
```cpp
// Returns: earliest time t >= t_depart at which drone can safely
// depart from A toward B, given all NFZs.
// If no blocking: returns t_depart immediately.
// If blocked: returns time when NFZ deactivates (drone waits at A).
double compute_safe_departure(Point A, Point B, double t_depart, const vector<NFZ>& nfzs);

// Returns: does segment A->B departing at t0 intersect any active NFZ?
bool segment_blocked(Point A, Point B, double t0, const vector<NFZ>& nfzs);

// Returns: if blocked, which NFZ blocks it and when does it clear?
struct BlockInfo {
    bool blocked;
    double clear_time;
};
BlockInfo check_segment(Point A, Point B, double t0, const vector<NFZ>& nfzs);
```

### 7.2 Waiting vs. Detouring Decision
For each segment $A \rightarrow B$:
1. Check if it's blocked at the current departure time $t_0$.
2. If yes: check if waiting at $A$ until the `clear_time` unblocks it.
3. If waiting works: evaluate if `t_current + wait_time` is better than detouring.
4. **Decision Logic**:
   - Waiting costs **0 battery** but increases makespan and risks deadlines.
   - Detouring costs **extra battery** ($E_{\text{detour}} = d_{\text{extra}} \times (1 + \text{payload})$) and some makespan.
   - *Heuristic*: Prefer waiting unless deadline pressure forces a detour.

### 7.3 Waypoint Generation (for detour)
- **For a Circle NFZ (center $C$, radius $r$)**:
  1. Compute tangent points from line $A \rightarrow B$ around the circle.
  2. Add an outward safety buffer: use `radius + safety_margin` (e.g., 0.5 units).
  3. Pick the waypoint $W$ that minimizes total detour distance: $\text{dist}(A,W) + \text{dist}(W,B)$.
  4. Recursively verify that the new segments ($A \rightarrow W$, $W \rightarrow B$) are not blocked.

- **For a Rectangle NFZ**:
  1. The four corners (with a small outward safety buffer) are candidate waypoints.
  2. Pick the corner waypoint $W$ that minimizes total distance.
  3. Recursively verify sub-segments.

---

## Part 8: Energy Model

### 8.1 Leg energy
```cpp
double leg_energy(double distance, double payload_weight) {
    return distance * (1.0 + payload_weight);
}
```

### 8.2 Trip Feasibility Check
Before committing to a route sequence $[W, D_1, D_2, \dots, D_k, \text{Return}]$:
1. Simulate the entire sequence forward.
2. Track the cumulative energy and verify `battery >= 0` at all waypoints.
3. If battery falls low, test if stopping at a nearby charging station solves the deficit.
```cpp
bool trip_is_feasible(DroneState& drone, const vector<Point>& waypoints,
                      const vector<double>& payloads_at_each_leg,
                      const vector<NFZ>& nfzs, const vector<ChargingStation>& stations);
```

### 8.3 Return Safety Check
Before departing for any leg, always verify the **Battery Reserve Constraint**:
$$\text{battery\_remaining} \ge \text{leg\_energy}(\text{dist\_to\_nearest\_safe\_return}, \text{current\_payload})$$
The "safe return" destination is the warehouse or the nearest reachable charging station.

---

## Part 9: Charging Logic

### 9.1 When to Charge
Charging is triggered under two conditions:
- **Proactive**: Before starting a trip, if the estimated total trip energy $E_{\text{trip}} + E_{\text{safety}} > \text{battery}$.
- **Reactive**: During the trip, if the battery level is insufficient to complete the next leg and safely reach a secondary depot (charging station/warehouse).

### 9.2 Charging Station Slot Management
```cpp
struct StationSlot {
    int station_idx;
    double occupied_until; // time when this slot frees
};
// Priority queues per station to track slot-free times
vector<priority_queue<double, vector<double>, greater<double>>> station_slots;
```

When a drone arrives at a station at $t_{\text{arrive}}$:
1. Pop the earliest free slot time $t_{\text{free}}$.
2. The drone starts charging at $t_{\text{start}} = \max(t_{\text{arrive}}, t_{\text{free}})$.
3. If $t_{\text{start}} > t_{\text{arrive}}$, the drone waits in queue (no battery cost, emits a `WAIT` or wait time).
4. Calculate energy deficit to target battery level: $E_{\text{needed}} = \text{battery\_target} - \text{current\_battery}$.
5. Calculate charge duration: $\Delta t_{\text{charge}} = \lceil E_{\text{needed}} / 2.0 \rceil$.
6. Push $t_{\text{start}} + \Delta t_{\text{charge}}$ back to the slot queue.
7. Output `CHARGE` action at $t_{\text{arrive}}$, and `CHARGE_COMPLETE` at $t_{\text{start}} + \Delta t_{\text{charge}}$.

### 9.3 Warehouse Recharge
Per problem rules: upon returning to the warehouse, a drone is fully recharged to 500 energy units instantaneously and for free. No explicit `CHARGE` action is needed; this is implicit on a `RETURN` action.

---

## Part 10: Baseline Routing Heuristic

### 10.1 Philosophy
**Feasibility first**. Use a greedy nearest-deadline-first assignment with bin packing for multi-package trips, then layer optimizations.

### 10.2 Algorithm
```
For each drone (sorted by capacity DESC):
    1. Sort remaining unassigned deliveries by deadline ASC
    2. Greedily pack deliveries into current trip:
       - Add delivery to trip if: total_weight <= max_payload
                                 AND arrival_time <= deadline
                                 AND energy is feasible (with charge stop if needed)
    3. Optimize delivery order within this trip:
       - Try nearest-neighbor heuristic from the warehouse, breaking ties by deadline
    4. Check if charging stop is needed mid-trip
    5. Build PathNode sequence with exact timestamps
    6. Add WAIT nodes wherever NFZ blocks a segment
    7. Validate the trip; if invalid, fall back to single-package trip
    8. Mark deliveries as assigned
    9. Repeat until all deliveries are assigned or proved infeasible
```

### 10.3 Trip Sequencing within a Drone
Order trip deliveries using a nearest-neighbor heuristic starting from the warehouse:
- At each step, pick the undelivered package that minimizes `dist(current, package) * weight_factor` where weight factor considers the deadline remaining relative to the distance.
- Since $k \le 5$ packages per trip usually, we can also evaluate all $k!$ permutations to find the mathematically optimal sequence.

### 10.4 Multi-Drone Assignment
- Sort drones by `max_payload` descending so that heavy drones handle heavy packages first.
- Track each drone's `available_time` (when it returns to the warehouse after its planned trips).
- Greedily query the earliest available drone that can complete a new package request in time.

---

## Part 11: Manifest Builder (Segment-Level)
This is the core execution block. It converts high-level planned stops into an exact sequence of path nodes with timestamps, wait intervals, and charging phases.

```
Input:  DroneState (position, time, battery, payload)
        vector<Stop> (ordered list of delivery/charging locations)
        vector<NFZ>, vector<ChargingStation>

Output: vector<PathNode> (the detailed flight manifest)
        Updated DroneState (state after completing the path)
```

### 11.1 Segment Processing Loop
For each consecutive segment $A \rightarrow B$:
1. Run `check_segment(A, B, t_current, nfzs)` $\rightarrow$ `BlockInfo`.
2. If blocked:
   - Calculate wait clear time.
   - If `(clear_time - t_current)` is short: Emit `WAIT` node at $A$ until `clear_time`, update $t_{\text{current}} = \text{clear\_time}$, and retry segment.
   - Else: Generate detour waypoint $W$, insert $W$ into path, and recurse on $A \rightarrow W$.
3. If unblocked:
   - Compute `arrival_time = t_current + dist(A, B)`.
   - Emit `PathNode` with correct action (`DELIVER`, `WAYPOINT`, or `RETURN`) and timestamp `arrival_time`.
   - Update battery: `battery -= leg_energy(dist, payload)`.
   - If action is `DELIVER`: subtract package weight from payload.

---

## Part 12: Validator Subsystem
Run a built-in strict validator on your own output before finalizing the program execution.

```cpp
bool validate_manifest(const FlightManifest& manifest, const ProblemInput& input) {
    // Check structural requirements (H1, H2, H10)
    // Check kinematics (H3)
    // Check constraints (H4, H5, H6)
    // Check delivery targets (H7, H8, H9)
    return true; // Return false and log details if any rule is violated
}
```

If the validator catches an error, fall back to a conservative strategy:
- Split the multi-package trip into safe, single-package trips.
- Add redundant charging stops.
- Force detours via known large margins.

---

## Part 13: Optimization Hooks
Once the baseline produces a valid manifest, apply these improvements in order:

* **O1: Package Bundling (Greedy 2-Opt Swap)**:
  Try swapping assigned packages between different drone paths to see if total travel distance and energy are reduced.
* **O2: Delivery Ordering Optimization**:
  For small trips ($k \le 5$ deliveries), evaluate all permutations. Pick the order that minimizes energy consumption (i.e., dropping off heavier packages first).
* **O3: Smart Charging Allocation**:
  Charge only to the exact required battery level (plus a safety buffer of e.g. 10%) instead of always waiting to charge to 500. This saves makespan.
* **O4: Parallelism balancing**:
  Redistribute packages from overloaded drones to idle drones to optimize makespan.
* **O5: NFZ Timing Exploitation**:
  Pre-calculate NFZ deactivation times. If a drone can wait at the warehouse or at a safe delivery coordinate for an NFZ to clear rather than detouring, compare both paths and select the highest scoring choice.

---

## Part 14: Top 15 Ways the Solution Becomes Invalid (and Mitigations)

### ❌ 1. Floating-Point Timing Drift
- *Risk*: `t_arrival = t_depart + dist(A, B)` accumulated across many hops drifts from what the validator computes due to precision issues.
- *Mitigation*: Output all times rounded to 6 decimal places (`round(t * 1e6) / 1e6`). The internal checker uses a tolerance of `1e-4` or `1e-5`, so 6 decimals guarantees consistency.

### ❌ 2. NFZ Boundary-Grazing Segments
- *Risk*: A segment passing exactly tangent to a circular NFZ is flagged as a collision by the grading server due to floating-point differences.
- *Mitigation*: In the pathfinder, add an explicit safety buffer (e.g. `radius + 0.5`). The validator checks the exact radius; the pathfinder detours using the buffered radius.

### ❌ 3. Mid-Flight NFZ Activation
- *Risk*: A drone departs at $T=140$ and reaches a point at $T=155$. An NFZ activating at $T=150$ is missed by checking only the departure time.
- *Mitigation*: Use fully parametric interval intersection checking. Solve for the exact interval of time $[t_{\text{enter}}, t_{\text{exit}}]$ that the drone is physically inside the NFZ boundary, and check if it overlaps with $[T_{\text{start}}, T_{\text{end}}]$.

### ❌ 4. Battery Level Underflow on Return Leg
- *Risk*: Waypoint detours increase actual travel distance, causing the drone to run out of charge on the way back.
- *Mitigation*: Recalculate the entire trip energy post-pathfinding. Maintain a safety margin of $5.0$ energy units; never plan trips that leave the battery under $5.0$ at any node.

### ❌ 5. Numerical Payload Overshoot
- *Risk*: Cumulative floating-point weight addition (`0.3 + 0.3 + 0.4 = 1.0000000000000002`) causes capacity checks to fail.
- *Mitigation*: Perform weight limit tests using `total_weight <= max_payload + 1e-9`.

### ❌ 6. Off-Coordinate Deliveries
- *Risk*: Pathfinding coordinates for a `DELIVER` action deviate slightly from the exact delivery point.
- *Mitigation*: Copy the delivery target `Point` coordinates verbatim from the input JSON. Do not reconstruct or recalculate them.

### ❌ 7. Duplicate Deliveries
- *Risk*: Race conditions in assigning packages to multiple drones.
- *Mitigation*: Maintain a global registry `set<string> assigned_deliveries` at the coordinator level, and assert uniqueness before final output.

### ❌ 8. Missing PICKUP or RETURN Steps
- *Risk*: A drone has no deliveries but still outputs a path, or lacks the necessary `PICKUP`/`RETURN` bookends.
- *Mitigation*: Only write paths for active drones with packages. Enforce that every path vector begins with a `PICKUP` action at the warehouse and ends with a `RETURN` at the warehouse or a charging station.

### ❌ 9. WAIT Timestamps Disconnection
- *Risk*: A drone emits a `WAIT` node for duration $D$, but the subsequent travel node does not increment its start time.
- *Mitigation*: When emitting a `WAIT` node:
  `wait_node.t = t_current; t_current += wait_duration;`
  The subsequent node $B$ has `B.t = t_current + dist(A, B)`.

### ❌ 10. Rounding Error in Charging Time
- *Risk*: Drone needs 21 energy units, charges for 10 timesteps, and ends up with 20 units (off-by-one error).
- *Mitigation*: Always use ceiling division for charging time: `charge_time = ceil(energy_needed / 2.0)`.

### ❌ 11. Over-Allocation of Charging Slots
- *Risk*: Multiple drones arrive at a single-slot charging station at the same time and charge concurrently.
- *Mitigation*: Implement a deterministic slot timeline tracker (`priority_queue<double>`) for each charging station to coordinate slot access.

### ❌ 12. Waypoints inside Neighboring NFZs
- *Risk*: Detour waypoint generated for NFZ-1 lies inside active NFZ-2.
- *Mitigation*: Recursively run the segment checker on generated paths ($A \rightarrow W \rightarrow B$). Limit recursive waypoint generation to a depth of 5, falling back to a `WAIT` strategy if unresolved.

### ❌ 13. Deadlines Missed due to Wait Times
- *Risk*: Drone waits for an NFZ to clear, pushing arrival time past the strict delivery deadline.
- *Mitigation*: Always simulate wait times inside the feasibility checker. If waiting pushes arrival past `deadline`, mark the trip as invalid and fallback to a detour or a different drone.

### ❌ 14. Energy Validation Bypass
- *Risk*: Waypoints are added to a route but energy is not re-simulated.
- *Mitigation*: Use a strict two-pass algorithm. Pass 1 defines stops; Pass 2 builds the path (with detours), simulates the physical journey, and validates battery constraints.

### ❌ 15. Incorrect JSON Keys or Types
- *Risk*: Grading server rejects output due to schema mismatches (e.g. `delivery_id` vs `delivery_ids`).
- *Mitigation*: Serialize JSON using a dedicated, structured builder class to ensure key spelling and data types conform to requirements.

---

## Part 15: Event Model and Simulation Order
The planner operates using a discrete event model with continuous time metrics:

```cpp
struct Event {
    double time;
    enum class Type { DRONE_AVAILABLE, SLOT_FREE } type;
    string entity_id;
    Point loc;
    
    bool operator>(const Event& other) const {
        return time > other.time;
    }
};
priority_queue<Event, vector<Event>, greater<Event>> event_queue;
```

### Event Simulation Steps:
1. Initialize all drones at the warehouse: `t = 0`, `battery = 500`. Push `DRONE_AVAILABLE` events.
2. Sort deliveries by deadline ascending.
3. Fetch the next drone event. Process greedy assignments for that drone.
4. Resolve segments, waits, waypoints, and charging intervals sequentially.
5. Once all trips are planned, run the internal validator.
6. Write the final flight manifest to the output file.

---

## Part 6: Computational Complexity
| Subsystem | Complexity | Description |
|-----------|------------|-------------|
| **NFZ Segment Checking** | $O(N_{\text{segments}} \times N_{\text{NFZs}})$ | Fast linear checks |
| **Drone Trip Planning** | $O(k^2 \times N_{\text{NFZs}})$ | $k \le 5$ deliveries |
| **Manifest Validation** | $O(N_{\text{total\_segments}} \times N_{\text{NFZs}})$ | Quick post-processing |
| **2-Opt Optimization** | $O(k^2)$ | Extremely fast sequence optimization |
| **Charging Slot Allocation** | $O(N_{\text{drones}} \log N_{\text{slots}})$ | Logarithmic queue operations |

For standard test suites ($N \le 20$ drones, $M \le 100$ deliveries, $N_{\text{NFZs}} \le 20$), this heuristic runs in **under 10ms**, leaving plenty of headroom for deeper search and optimization swaps.

---

## Summary: The Correct Build Order

```mermaid
graph TD
    A[1. Parse JSON Input] --> B[2. Geometry & NFZ Engine]
    B --> C[3. Energy Model & Feasibility]
    C --> D[4. Segment-Level Manifest Builder]
    D --> E[5. Charging Logic & Slot Management]
    E --> F[6. Greedy Heuristic Assignment]
    F --> G[7. Integrated Validator Subsystem]
    G --> H[8. Validate Samples 0 & 1]
    H --> I[9. 2-opt Delivery Sequence Optimizer]
    I --> J[10. Multi-drone Reassignment Swaps]
    J --> K[11. NFZ Timing Wait Optimization]
```

> [!IMPORTANT]
> The **Validator Subsystem (Step 7)** is not optional — it is the safety net that prevents accidental zero scores. Build it early, run it always, and trust it over manual intuition about edge cases.
