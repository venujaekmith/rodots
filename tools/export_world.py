"""Export a Webots world's track/stations/rocks into viz/world_map.json (controller frame).

Controller frame = world frame translated so the eLLo start pose is (0, 0).
Usage: python3 tools/export_world.py worlds/reidbots_round02_medium.wbt
"""
import json, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "controllers", "ello_starter", "viz", "world_map.json")


def nums(t):
    return list(map(float, t.split()))


def export(path):
    s = open(path).read()
    m = re.search(r"\nRobot \{\s*translation ([-\d. e]+)", s)
    sx, sy, _ = nums(m.group(1))
    segs, rocks, stations = [], [], {}
    for m in re.finditer(r"DEF (TRACK_\w+) (?:Transform|Pose) \{\s*translation ([-\d. e]+?)\s*(?:rotation[^\n]*\n)?\s*children.*?size ([\d. ]+?)\s*\}", s, re.S):
        x, y, _ = nums(m.group(2)); w, h, _ = nums(m.group(3))
        x -= sx; y -= sy
        segs.append([x - w / 2, y, x + w / 2, y] if w >= h else [x, y - h / 2, x, y + h / 2])
    for m in re.finditer(r"DEF (\w*Rock\w*) Solid \{\s*translation ([-\d. e]+)", s):
        x, y, _ = nums(m.group(2)); rocks.append({"name": m.group(1), "x": x - sx, "y": y - sy,
                                                   "blocking": "Block" in m.group(1)})
    for m in re.finditer(r"DEF STATION_(\w+) (?:Transform|Pose) \{\s*translation ([-\d. e]+)", s):
        x, y, _ = nums(m.group(2)); stations[m.group(1)] = {"x": x - sx, "y": y - sy, "size": 0.72}
    out = {"world": os.path.basename(path), "segments": segs, "rocks": rocks, "stations": stations}
    json.dump(out, open(OUT, "w"))
    print(f"wrote {os.path.normpath(OUT)}: {len(segs)} segments, {len(rocks)} rocks, {len(stations)} stations")


if __name__ == "__main__":
    export(sys.argv[1])
