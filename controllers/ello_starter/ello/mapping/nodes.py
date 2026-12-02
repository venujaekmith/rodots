"""Plain data types of the topological map."""

from dataclasses import dataclass

from ..geometry import E, N, S, W

# Branch states
UNTRIED = "UNTRIED"
EXPLORED = "EXPLORED"
BLOCKED = "BLOCKED"

CARDINALS = (N, E, S, W)


@dataclass
class TurnNode:
    """A pure 90 degree corner (no junction split), kept for the debug view and corner de-duplication."""
    node_id: int
    x: float
    y: float
    delta: int
    from_dir: int
    to_dir: int


class JunctionNode:
    def __init__(self, node_id, x, y, available_dirs):
        self.node_id = node_id
        self.x = x
        self.y = y
        self.branches = {d: UNTRIED for d in available_dirs if d in CARDINALS}
        self.links = {}          # exit dir -> (neighbour node id, neighbour's entry dir)

    def add_dirs(self, dirs):
        for d in dirs:
            if d in CARDINALS and d not in self.branches and len(self.branches) < 4:
                self.branches[d] = UNTRIED

    def mark_branch(self, d, state):
        if d in self.branches and (self.branches.get(d) != BLOCKED or state == UNTRIED):
            self.branches[d] = state

    def untried_dirs(self):
        return [d for d, st in self.branches.items() if st == UNTRIED]


@dataclass
class StackFrame:
    node_id: int
    x: float
    y: float
    return_dir: int            # cardinal direction pointing BACK toward the parent node on the stack
    active_dir: int            # cardinal direction currently/last taken OUT of this node
