# CEM729 Principles of AI – Task 1 Part C
## Resource-Constrained Search for a Search-and-Rescue Drone (BFS vs UCS)

This repository contains two Python programs:

| File | What it does |
|---|---|
| `bfs_search.py` | Runs Breadth-First Search (BFS) on 3 building layouts |
| `ucs_search.py` | Runs Uniform-Cost Search (UCS) on the same 3 layouts |

### How to run

```bash
python3 bfs_search.py
python3 ucs_search.py
```

No extra libraries are needed. Only standard Python 3 is used.

---

## Coursework Questions and Answers (Part C)

### Question 1
> *Formally define the state space: state = (drone position, remaining battery, set of rooms explored, set of victims found), not just position alone.*

**Answer**

A state is **s = (p, β, E, V)**:
- **p**: the drone's position (grid cell)
- **β**: remaining battery
- **E**: set of target rooms explored so far
- **V**: set of victims found so far

Position alone is not enough. The same cell with 30 battery left and with 10 left are different situations, and so are "checked 2 rooms" and "checked 1 room".

The problem is defined by:
- **Initial state:** (dock, B0, ∅, ∅), meaning at the dock with full battery and nothing explored yet.
- **Actions / successor function:** move N, S, E or W into any cell that is not a wall. Each move lowers β, adds the cell to E if it is a target room and to V if a victim is there. A move is not allowed if β would go below 0.
- **Goal test:** p = dock, E = all target rooms, and β ≥ 0.
- **Step cost:**
  - normal cell: 1 (battery cost per move)
  - hazard cell: 1 + 3 extra battery + 4 hazard penalty = **8**

---

### Question 2
> *Implement both Breadth-First Search and Uniform-Cost Search (UCS) over this augmented state space, where UCS must account for battery-cost-per-move and hazard-zone traversal penalties.*

**Answer**

- `bfs_search.py`: **BFS** uses a FIFO queue and expands the shallowest node first. It finds the plan with the **fewest moves**.
- `ucs_search.py`: **UCS** uses a priority queue ordered by path cost g(n). Every step adds the battery cost per move, and hazard cells also add the extra hazard battery and the traversal penalty. UCS therefore finds the **cheapest** plan.

Both search over the full state (p, β, E, V). Both keep a set of states already reached, so no state is expanded twice. Both apply the goal test when a node is expanded, so their node counts can be compared fairly.

---

### Question 3
> *Run both algorithms across 3 different building layouts (varying size, hazard density, and starting battery) and report path cost, nodes expanded, and cases where BFS finds a path that is not the cheapest one.*

**Answer**

The three buildings are text maps written inside the code (the `LAYOUTS` list). Symbols: `D` dock, `.` corridor, `#` wall, `H` hazard, `R` room, `V` room with a victim.

| Layout | Size | Hazard cells | Starting battery |
|---|---|---|---|
| L1 | 5×5 | 3 | 30 |
| L2 | 7×7 | 7 | 40 |
| L3 | 9×9 | 17 | 52 |

**Results**

| Layout | Algorithm | Moves | Path cost | Battery left | Hazards entered | Nodes expanded |
|---|---|---|---|---|---|---|
| L1 | BFS | 14 | 28 | 10 | 2 | 1,084 |
| L1 | UCS | 16 | **23** | 11 | 1 | 552 |
| L2 | BFS | 26 | 40 | 8 | 2 | 6,086 |
| L2 | UCS | 28 | **35** | 9 | 1 | 3,874 |
| L3 | BFS | 32 | 60 | 8 | 4 | 18,427 |
| L3 | UCS | 36 | **50** | 10 | 2 | 11,230 |

**Cases where BFS is not the cheapest:** this happened in **all three layouts**. In L3, BFS's route is shortest in moves (32) but goes through 4 hazard cells, giving cost 60. UCS takes 4 extra moves to avoid 2 hazards, giving cost 50, and it also leaves more battery.

**Why:** BFS is only optimal when every step costs the same. Here a hazard step costs 8 and a normal step costs 1, so the plan with the fewest moves is not the cheapest plan. UCS expands nodes in order of increasing cost, and every step costs at least 1, so the first goal it reaches is always the cheapest.

---

### Question 4
> *Provide a formal time/space complexity analysis (in terms of branching factor and battery/state-space size) for both algorithms as applied to this specific state representation.*

**Answer**

Symbols: **b** = branching factor (at most 4 moves), **N** = free cells, **B0** = starting battery, **R** = number of target rooms, **d** = depth of the shortest solution, **C\*** = cheapest cost, **ε** = smallest step cost (1).

**State-space size**

**n = |S| ≤ N × (B0 + 1) × 2^R**

V adds nothing extra because it is decided by E. For L3: 64 × 53 × 16 = **54,272** states.

Battery always goes down by at least 1 per move, so the search can never loop, and its depth is at most B0. This makes both algorithms complete.

| | BFS | UCS |
|---|---|---|
| Time (textbook tree search) | O(b^(d+1)) ≈ 7.4 × 10^19 for L3 | O(b^(1 + ⌊C\*/ε⌋)) ≈ 5.1 × 10^30 for L3 |
| Time (our graph search) | O(b·n) ≤ 217,088 for L3 | O(b·n log(b·n)) |
| Space (our graph search) | O(n) | O(b·n) |
| Nodes expanded in L3 (measured) | 18,427 | 11,230 |

**What this means**
- Because the code remembers visited states, the real work is limited by the state-space size n, not by the huge textbook tree bound.
- UCS has an extra log factor because its priority queue has to stay sorted by cost.
- More battery makes n grow **linearly**, but each extra room **doubles** n (the 2^R part). This is why uninformed search cannot scale to a real building with many rooms.

---

### References
- Russell, S. and Norvig, P. (2003) *Artificial Intelligence: A Modern Approach*. 2nd edn. Prentice Hall.
- Kapugamage, T. (2026) *Lecture 3: Search in AI*. CEM729 Principles of Artificial Intelligence, Robert Gordon University.
