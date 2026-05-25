# Novel Algorithmic Ideas for Advanced Drone Routing

This document details several highly sophisticated, advanced optimization strategies and algorithms designed to maximize the routing engine's score. These ideas extend the baseline heuristic into a state-of-the-art competitive solver.

---

## 1. Spatio-Temporal Visibility Graph (ST-VG)

### The Concept
Traditional pathfinding algorithms (like $A^*$) on a grid are slow and prone to discretization errors. Instead of searching a grid, we can build a **Spatio-Temporal Visibility Graph**.
In a standard Visibility Graph, vertices are polygon corners, and edges are straight lines that don't intersect obstacles. In our problem, obstacles (NFZs) exist in **3D Space-Time** $(x, y, t)$. 

```mermaid
graph LR
    A["Start (A, t0)"] --> W["Waypoint (W, t1)"]
    W --> B["Destination (B, t2)"]
    style W fill:#ff7675,stroke:#d63031,stroke-width:2px
```

### How to Implement
1. **Space-Time Vertices**:
   - For every circular NFZ, the boundary at $T_{\text{start}}$ and $T_{\text{end}}$ generates tangent waypoints.
   - For every rectangular NFZ, the 4 corners at $T_{\text{start}}$ and $T_{\text{end}}$ are vertices.
   - The warehouse, charging stations, and delivery coordinates are static vertices available at any time $t$.
2. **Dynamic Edge Validity**:
   - An edge exists between vertex $U$ (at time $t_u$) and $V$ if the straight-line segment from $U$ to $V$ departing at $t_u$ does not intersect any active NFZ during its transit window $[t_u, t_u + \text{dist}(U, V)]$.
3. **Space-Time Dijkstra / A\***:
   - Run Dijkstra's algorithm on this dynamic, directed acyclic graph (since time only flows forward).
   - This guarantees finding the **mathematically optimal detour** in continuous space and time, completely bypassing grid discretization.

---

## 2. Spatio-Temporal Delivery Clustering (ST-Clustering)

### The Concept
Standard clustering algorithms (like K-Means or DBSCAN) group deliveries based purely on spatial distance ($x, y$). This is highly inefficient when dynamic NFZs block paths during specific times or when deadlines are widely separated. We propose **Spatio-Temporal Clustering**, which uses a custom distance metric.

### The Spatio-Temporal Distance Metric
Define the distance between delivery $i$ and delivery $j$ as:
$$D(i, j) = \text{dist}(i, j) + \alpha \cdot | \text{deadline}_i - \text{deadline}_j | + \beta \cdot \text{NFZ\_Interference}(i, j)$$

Where:
- $\text{NFZ\_Interference}(i, j)$ measures whether a highly active NFZ lies directly between $i$ and $j$. If a barrier blocks them during their deadline windows, their cluster distance is penalized.
- $\alpha$ and $\beta$ are hyper-parameters tuned via local search.

### Advantages
- Prevents the planner from grouping two nearby deliveries that have highly mismatching deadlines.
- Automatically separates deliveries that are physically close but separated by an active, long-lived NFZ barrier.

---

## 3. Dynamic Charging Hedging & "Free Wait" Recharging

### The Concept
Drones usually charge only when they run out of energy. However, since makespan ($T$) and energy ($E$) are co-optimized, we can exploit a unique loophole in the scoring function: **Waiting at an active NFZ costs 0 energy.**

```
Without Hedging:
Warehouse ──> Wait at NFZ (100 timesteps, 0 Energy) ──> Deliver ──> Return ──> Charge (50 timesteps)

With Hedging:
Warehouse ──> Charge Preemptively (50 timesteps) ──> Wait at NFZ (50 timesteps) ──> Deliver ──> Return
(Makespan is identical, but the drone starts the next trip with a full battery!)
```

### The Strategy
1. **Wait Intercepts**: If a drone's planned path contains a `WAIT` action of duration $W$ at point $A$, and a charging station $C$ is within distance $d \le W/2$:
   - Reroute the drone to stop at $C$, charge for $W - 2d$ timesteps, and then proceed.
   - **Net Result**: The makespan remains exactly the same, but the drone gains $2 \times (W - 2d)$ energy virtually for free!
2. **Targeted Recharging**: Never charge to 100% (500 units) if the drone only needs 200 units to safely complete the return leg. Calculate the exact energy required to complete the remaining legs plus a dynamic $10\%$ safety buffer, and terminate charging immediately once that threshold is met.

---

## 4. Slot-Aware Reservation & "Flocking"

### The Concept
When multiple drones operate simultaneously, they can congest charging stations, leading to long queues where drones sit idle. Since we plan offline, we can implement **Cooperative Slot Reservation**.

```
Drone A plans to arrive at Station 1 at T=120. (Requires 10 timesteps of charging)
Drone A registers reservation: [120, 130] in Station 1's timeline.

Drone B evaluates a route passing Station 1 at T=125.
It checks the reservation timeline, detects a conflict, and:
  - Option A: Detours to Station 2 (empty).
  - Option B: Delays its departure from the warehouse by 5 timesteps to arrive at T=130 (0 queue wait).
```

### How to Implement
1. Maintain a global `timeline` for each charging station slot: `vector<Interval> reserved_slots`.
2. When evaluating a trip for Drone $k$, calculate its exact arrival time at any charging station.
3. Search for the first available contiguous gap in the station's reservation timeline that can accommodate the required charging duration.
4. "Lock" this interval. Subsequent drones planning their routes must treat these locked intervals as occupied.

---

## 5. Large Neighborhood Search (LNS) with Ruin-and-Recreate

### The Concept
To achieve leaderboard-topping scores, we can apply **Large Neighborhood Search (LNS)**, a powerful metaheuristic for vehicle routing.

```
Initial Valid Manifest
       │
       ▼
 ┌───────────┐
 │   RUIN    │  <─── Remove 15% of deliveries randomly or based on high energy cost
 └─────┬─────┘
       │
       ▼
 ┌───────────┐
 │ RECREATE  │  <─── Re-insert removed deliveries using regret insertion heuristics
 └─────┬─────┘
       │
       ▼
Accept if Score improves (or via Simulated Annealing probability)
```

### The Ruin Operators
- **Radial Ruin**: Select a random coordinate and remove all deliveries within radius $R$.
- **Time-Window Ruin**: Select a random time window and remove all deliveries scheduled to be delivered during that window.
- **Worst-Cost Ruin**: Remove the deliveries that consume the highest energy per unit weight (typically isolated, distant packages).

### The Recreate Operators
- **Regret-2 Insertion**: For each ruined delivery, compute the cost of inserting it into its best position and second-best position across all drone trips. Insert the delivery with the largest *regret* (difference between best and second-best cost) first. This avoids leaving difficult deliveries for last.

---

## 6. Dynamic Payload-Aware Velocity Control

> [!NOTE]
> *Note on Problem Rules*: The physical speed of the drone is strictly fixed at 1.0. However, we can simulate "velocity control" by strategically delaying departures at the warehouse or charging stations (effectively wait actions) to line up perfectly with NFZ expirations.

### The Strategy
If a drone is carrying a heavy payload (payload close to `max_payload`), it consumes energy at a massive rate: $E \propto 1 + \text{payload}$.
- If a dynamic NFZ blocks the path ahead, the drone should **never** carry heavy packages to the barrier and wait there.
- Instead, the drone should **wait at the warehouse** (where payload is picked up) until the NFZ is close to deactivating.
- **Why?** Waiting at the warehouse means the drone departs later and arrives at the boundary exactly as it clears. If it departed early, it would have to carry the heavy payload to the boundary and wait, which doesn't cost extra battery, but holding packages in transit increases makespan risk and limits global flexibility.

---

## 7. Mathematical Formulation of the Overlap Quadratic

For the Circle NFZ segment intersection, here is the exact numerical formulation to implement in code to prevent any floating-point edge cases:

Let the segment depart from $\mathbf{A} = (x_a, y_a)$ at $t_0$ and arrive at $\mathbf{B} = (x_b, y_b)$ at $t_0 + d$, where $d = \|\mathbf{B} - \mathbf{A}\|$.
The vector representing the direction of travel is $\mathbf{V} = \mathbf{B} - \mathbf{A}$.

Any point on the segment is parameterized by $s \in [0, 1]$:
$$\mathbf{P}(s) = \mathbf{A} + s\mathbf{V}$$

Let the circle NFZ have center $\mathbf{C} = (x_c, y_c)$ and radius $r$. The spatial intersection condition is:
$$\|\mathbf{A} + s\mathbf{V} - \mathbf{C}\|^2 \le r^2$$

This expands to a quadratic equation in $s$:
$$a s^2 + b s + c \le 0$$

Where:
- $a = \|\mathbf{V}\|^2 = (x_b - x_a)^2 + (y_b - y_a)^2$
- $b = 2 \mathbf{V} \cdot (\mathbf{A} - \mathbf{C}) = 2 \left[ (x_b - x_a)(x_a - x_c) + (y_b - y_a)(y_a - y_c) \right]$
- $c = \|\mathbf{A} - \mathbf{C}\|^2 - r^2 = (x_a - x_c)^2 + (y_a - y_c)^2 - r^2$

### Solving for $s$:
Compute the discriminant $\Delta = b^2 - 4ac$.
- If $\Delta < 0$, the line never intersects the circle. The segment is safe.
- If $\Delta \ge 0$, calculate the roots:
  $$s_1 = \frac{-b - \sqrt{\Delta}}{2a}, \quad s_2 = \frac{-b + \sqrt{\Delta}}{2a}$$
- Clamp the interval to the physical segment: $[s_{\text{min}}, s_{\text{max}}] = [\max(0.0, s_1), \min(1.0, s_2)]$.
- If $s_{\text{min}} > s_{\text{max}}$, there is no spatial intersection on the active segment.

### Temporal Intersection:
The dynamic NFZ is active during $[T_{\text{start}}, T_{\text{end}}]$. The drone occupies the spatial intersection interval during the time window:
$$[t_0 + s_{\text{min}} \cdot d, \,\, t_0 + s_{\text{max}} \cdot d]$$

The path segment is **blocked** if and only if:
$$\max(t_0 + s_{\text{min}} \cdot d, \,\, T_{\text{start}}) \le \min(t_0 + s_{\text{max}} \cdot d, \,\, T_{\text{end}})$$

This explicit algebraic formulation runs in $O(1)$ operations and is entirely immune to typical ray-tracing inaccuracies.
