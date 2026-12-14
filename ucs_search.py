"""
CEM729 Principles of AI - Coursework Task 1, Part C
Uniform-Cost Search (UCS) for one search-and-rescue drone (resource-constrained search).

State = (drone position, remaining battery, rooms explored, victims found)

UCS expands the node with the lowest path cost g(n) first (priority queue).
Step cost of entering a cell:
    normal cell : battery cost per move (1)
    hazard cell : battery cost per move (1) + extra hazard battery (3)
                  + hazard-zone traversal penalty (4)  = 8
So UCS returns the CHEAPEST plan, trading extra moves against hazard exposure.

Map symbols
    D  charging dock (start and end point)
    .  free corridor cell
    #  wall / collapsed area (cannot enter)
    H  unstable-floor hazard zone (can enter, but costs more)
    R  room that must be checked, no victim in it
    V  room that must be checked, victim present

Run:  python3 ucs_search.py
"""

import heapq
import time

# ---------------------------------------------------------------- costs
MOVE_BATTERY = 1        # battery units used for a normal move
HAZARD_BATTERY = 3      # extra battery used inside a hazard zone (slow, careful flight)
HAZARD_PENALTY = 4      # extra risk penalty added to path cost (not to battery)

MOVES = {"N": (-1, 0), "S": (1, 0), "W": (0, -1), "E": (0, 1)}


class RescueProblem:
    """Formal problem definition: initial state, actions/successors, goal test, step cost."""

    def __init__(self, name, grid_rows, battery):
        self.name = name
        self.grid = [list(r) for r in grid_rows]
        self.rows = len(self.grid)
        self.cols = len(self.grid[0])
        self.start_battery = battery

        self.rooms = set()
        self.victim_rooms = set()
        self.hazards = set()
        for r in range(self.rows):
            for c in range(self.cols):
                ch = self.grid[r][c]
                if ch == "D":
                    self.dock = (r, c)
                elif ch in "RV":
                    self.rooms.add((r, c))
                    if ch == "V":
                        self.victim_rooms.add((r, c))
                elif ch == "H":
                    self.hazards.add((r, c))

    def initial_state(self):
        # (position, battery, rooms explored, victims found)
        return (self.dock, self.start_battery, frozenset(), frozenset())

    def goal_test(self, state):
        pos, battery, explored, found = state
        return pos == self.dock and explored == self.rooms and battery >= 0

    def step_cost(self, cell):
        """Returns (battery used, path cost) for entering a cell."""
        if cell in self.hazards:
            used = MOVE_BATTERY + HAZARD_BATTERY
            return used, used + HAZARD_PENALTY
        return MOVE_BATTERY, MOVE_BATTERY

    def successors(self, state):
        pos, battery, explored, found = state
        for action, (dr, dc) in MOVES.items():
            r, c = pos[0] + dr, pos[1] + dc
            if not (0 <= r < self.rows and 0 <= c < self.cols):
                continue
            if self.grid[r][c] == "#":
                continue
            cell = (r, c)
            used, cost = self.step_cost(cell)
            new_battery = battery - used
            if new_battery < 0:           # drone would run out of power: not allowed
                continue
            new_explored = explored | {cell} if cell in self.rooms else explored
            new_found = found | {cell} if cell in self.victim_rooms else found
            yield action, (cell, new_battery, new_explored, new_found), cost

    def state_space_size(self):
        free = sum(1 for row in self.grid for ch in row if ch != "#")
        return free * (self.start_battery + 1) * (2 ** len(self.rooms))


class Node:
    __slots__ = ("state", "parent", "action", "g", "depth")

    def __init__(self, state, parent=None, action=None, g=0, depth=0):
        self.state, self.parent, self.action = state, parent, action
        self.g, self.depth = g, depth

    def path(self):
        node, actions = self, []
        while node.parent is not None:
            actions.append(node.action)
            node = node.parent
        return actions[::-1]

    def __lt__(self, other):         # tie-break for the priority queue
        return self.depth < other.depth



def uniform_cost_search(problem):
    """Graph-search UCS: expands the node with the lowest path cost g(n)."""
    root = Node(problem.initial_state())
    fringe = [(0, root)]
    best_g = {root.state: 0}
    expanded = 0
    max_fringe = 1
    while fringe:
        g, node = heapq.heappop(fringe)
        if g > best_g.get(node.state, float("inf")):
            continue                     # stale entry, a cheaper copy was already found
        if problem.goal_test(node.state):
            return node, expanded, max_fringe
        expanded += 1
        for action, child_state, cost in problem.successors(node.state):
            new_g = g + cost
            if new_g < best_g.get(child_state, float("inf")):
                best_g[child_state] = new_g
                heapq.heappush(fringe, (new_g, Node(child_state, node, action, new_g, node.depth + 1)))
        max_fringe = max(max_fringe, len(fringe))
    return None, expanded, max_fringe



def hazard_cells_on_path(problem, actions):
    pos, count = problem.dock, 0
    for a in actions:
        dr, dc = MOVES[a]
        pos = (pos[0] + dr, pos[1] + dc)
        if pos in problem.hazards:
            count += 1
    return count


# ---------------------------------------------------------------- layouts
LAYOUTS = [
    # Layout 1: small building, low hazard density, generous battery
    ("L1 small (5x5)", [
        "D.H.R",
        ".#H#.",
        "..H..",
        "V#.#.",
        ".....",
    ], 30),
    # Layout 2: medium building, medium hazard density, tighter battery
    ("L2 medium (7x7)", [
        "D..H..V",
        ".#.H#..",
        ".#HH#.#",
        "...H...",
        "R#.H.#.",
        ".#...#.",
        "...H..R",
    ], 40),
    # Layout 3: large building, high hazard density, battery close to the limit
    ("L3 large (9x9)", [
        "D.H...H.V",
        ".#H#.#H#.",
        ".#H#.#H#.",
        "..HH.HH..",
        "R#H#.#H#.",
        ".#.#.#.#.",
        "..H.H.H..",
        "....#....",
        "V.H...H.R",
    ], 52),
]



def run():
    print("Uniform-Cost Search (UCS)")
    print(f"Costs: move battery={MOVE_BATTERY}, hazard extra battery={HAZARD_BATTERY}, "
          f"hazard penalty={HAZARD_PENALTY}\n")
    header = (f"{'Layout':<17}{'Steps':>6}{'Battery used':>13}{'Hazard pen.':>12}"
              f"{'Path cost':>10}{'Battery left':>13}{'Expanded':>10}{'Time(ms)':>10}")
    print(header)
    print("-" * len(header))
    plans = []
    for name, rows, battery in LAYOUTS:
        p = RescueProblem(name, rows, battery)
        t0 = time.perf_counter()
        goal, expanded, max_fringe = uniform_cost_search(p)
        ms = (time.perf_counter() - t0) * 1000
        if goal is None:
            print(f"{name:<17} no solution within battery limit (expanded {expanded})")
            continue
        actions = goal.path()
        haz = hazard_cells_on_path(p, actions)
        left = goal.state[1]
        used = battery - left
        penalty = haz * HAZARD_PENALTY
        print(f"{name:<17}{len(actions):>6}{used:>13}{penalty:>12}{goal.g:>10}"
              f"{left:>13}{expanded:>10}{ms:>10.1f}")
        plans.append((name, actions, len(goal.state[3]), haz))
    print("\nPlans found (N/S/E/W moves):")
    for name, actions, victims, haz in plans:
        print(f"  {name}: {''.join(actions)}  (victims found: {victims}, hazard cells entered: {haz})")


if __name__ == "__main__":
    run()
