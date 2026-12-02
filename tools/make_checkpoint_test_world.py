"""Generate worlds/checkpoint_order_test.wbt: a maze built to exercise out-of-order checkpoints.

Grid pitch 1.6 m, origin (grid 0,0) = eLLo start pose (-5.05, -3.65), start heading = world +x.
Layout (j up = world +y):

  West pocket (reached by the LEFT branch at (1,0) -> explored first by the controller)
    BLUE   on edge (1,0)-(1,1)   <- seen first, due 3rd
    YELLOW on edge (1,2)-(1,3)   <- seen second, due 4th (dead end beyond it)
    plus a square loop (1,1)-(2,1)-(2,2)-(1,2) to exercise loop closure
  East region (straight on at (1,0))
    GREEN  on edge (2,0)-(3,0)   <- due 1st, found only after the pocket is exhausted
    RED    on edge (4,2)-(5,2)   <- due 2nd, deep in the east grid
    a blocking rock on edge (3,1)-(3,2) (alternate route exists via (4,1)-(4,2))
Expected behaviour: BLUE and YELLOW are stored when first passed; after GREEN and RED the robot
drives back through the maze to BLUE, then to YELLOW, and parks on YELLOW.

Usage: python3 tools/make_checkpoint_test_world.py   (then optionally tools/make_dev_world.py)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(HERE, "..", "worlds")
SRC = os.path.join(WORLDS, "world3.wbt")      # donor for ground, start pad and the eLLo robot
OUT = os.path.join(WORLDS, "checkpoint_order_test.wbt")

PITCH = 1.6
X0, Y0 = -5.05, -3.65
LINE_W = 0.04
BLACK = "0.012 0.012 0.014"

EDGES = [
    ((0, 0), (1, 0)),                                       # start corridor
    ((1, 0), (2, 0)), ((2, 0), (3, 0)), ((3, 0), (4, 0)), ((4, 0), (5, 0)),
    # west pocket
    ((1, 0), (1, 1)), ((1, 1), (1, 2)), ((1, 2), (1, 3)),
    ((1, 1), (2, 1)), ((2, 1), (2, 2)), ((2, 2), (1, 2)),
    # east region
    ((3, 0), (3, 1)), ((3, 1), (3, 2)), ((3, 2), (4, 2)), ((4, 2), (5, 2)),
    ((4, 0), (4, 1)), ((4, 1), (4, 2)), ((4, 1), (5, 1)),
    ((5, 0), (5, 1)), ((5, 1), (5, 2)),
]
STATIONS = {  # name -> (edge, rgb)
    "GREEN": (((2, 0), (3, 0)), "0.42 0.86 0.42"),
    "RED": (((4, 2), (5, 2)), "0.95 0.12 0.10"),
    "BLUE": (((1, 0), (1, 1)), "0.42 0.52 0.98"),
    "YELLOW": (((1, 2), (1, 3)), "1 0.82 0.10"),
}
BLOCK_ROCKS = {"LowerSpur": ((3, 1), (3, 2))}               # blocking rocks, at edge midpoints
DECOR_ROCKS = [(-4.2, 3.2), (-1.5, 3.4), (1.6, 3.0), (3.9, -3.9), (4.6, 2.6)]


def world(g):
    return X0 + PITCH * g[0], Y0 + PITCH * g[1]


def mid(edge):
    (ax, ay), (bx, by) = world(edge[0]), world(edge[1])
    return (ax + bx) / 2, (ay + by) / 2


def box(name, x, y, z, sx, sy, sz, rgb):
    return f"""DEF {name} Transform {{
  translation {x:.3f} {y:.3f} {z}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor {rgb} emissiveColor 0 0 0 roughness 0.85 metalness 0 }}
      geometry Box {{ size {sx:.3f} {sy:.3f} {sz} }}
    }}
  ]
}}
"""


def rock(name, x, y, r, model, bc="0.23 0.09 0.045"):
    return f"""DEF {name} Solid {{
  translation {x:.3f} {y:.3f} {r - 0.02:.2f}
  children [
    Transform {{
      rotation 0.31 0.76 0.56 0.6
      scale 1 0.8 0.86
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor {bc} emissiveColor 0 0 0 roughness 0.85 metalness 0 }}
          geometry Sphere {{ radius {r} subdivision 2 }}
        }}
      ]
    }}
  ]
  name "{name}"
  model "{model}"
  boundingObject Sphere {{ radius {r} subdivision 1 }}
}}
"""


def main():
    src = open(SRC).read()
    header = src[: src.index("DEF STATION_GREEN")]
    robot = src[src.index("\nRobot {"):].rstrip("\n")
    header = header.replace("Round 02: Medium-Hard Expedition", "Checkpoint-Order Test")
    parts = [header]
    for name, (edge, rgb) in STATIONS.items():
        x, y = mid(edge)
        parts.append(box(f"STATION_{name}", x, y, 0.0012, 0.72, 0.72, 0.002, rgb))
    for n, (a, b) in enumerate(EDGES):
        (ax, ay), (bx, by) = world(a), world(b)
        x, y = (ax + bx) / 2, (ay + by) / 2
        horiz = ay == by
        sx, sy = (abs(bx - ax) + LINE_W, LINE_W) if horiz else (LINE_W, abs(by - ay) + LINE_W)
        parts.append(box(f"TRACK_e_{n}", x, y, 0.0032, sx, sy, 0.004, BLACK))
    for name, edge in BLOCK_ROCKS.items():
        x, y = mid(edge)
        parts.append(rock(f"BranchBlockRock_{name}", x, y, 0.32, "branch-blocking"))
    for i, (x, y) in enumerate(DECOR_ROCKS):
        parts.append(rock(f"DecorativeRock_{i:02d}", x, y, 0.16, "decorative"))
    text = "".join(parts) + robot + "\n"
    open(OUT, "w").write(text)
    print("wrote", os.path.normpath(OUT))


if __name__ == "__main__":
    main()
