# eLLo Round 01 Submission

**Team:** Replace this line with your official team name before uploading.

## Controller

- **Entry point:** `controllers/ello_starter/ello_starter.py`
- **Language:** Python
- **Runtime:** Webots R2025a and its built-in Python `controller` API
- **Third-party packages:** None
- **Arguments/configuration:** None. The included world selects the `ello_starter` controller.

## Run in Webots

1. Extract the `submission` folder to a writable location; keep its directory structure intact.
2. Open `worlds/mission_k391_round01.wbt` in Webots R2025a.
3. Start the simulation. The world launches `controllers/ello_starter/ello_starter.py`.
4. Use Webots **Reset** before a new trial.

## Controller overview

The controller calibrates the seven IR sensors and uses PID steering to follow the black line. At junctions, it maps branches and explores untried routes; when the front sensor detects a blocked branch, it stops, marks that route unavailable, and backtracks to try another. The floor cameras confirm checkpoint colors over multiple frames, and only GREEN → RED → BLUE → YELLOW advances the mission. After reaching YELLOW, it moves a bounded distance and stops both wheels.

## How it works and makes decisions

### Line following

At startup, the controller samples the IR array to estimate the line/background boundary, then refines that threshold from valid readings while moving. It treats sensors below the threshold as detecting the dark line and calculates a weighted line position across all seven sensors. A PID controller uses that position to adjust the left and right wheel speeds; it slows down when the line curves or an obstacle is near. If the line is lost, it makes a bounded search in the direction where the line was last seen, then stops or begins recovery if it cannot reacquire it.

### Junction mapping and route choice

The controller requires repeated crossbar readings before treating a pattern as a junction. It rolls forward to center the robot, then checks separate sensor and travel windows for left, right, and straight branches. Each junction and its connections are added to an in-memory topological map. The controller explores untried exits, favoring routes that move outward and avoiding branches already explored; when a region is exhausted, it backtracks or uses the mapped links to reach another unexplored branch.

### Obstacle recovery

Recent front-sensor readings are median-filtered to reduce spikes. A close obstacle slows the robot; a confirmed obstruction stops it and marks the active branch as unavailable. At a junction, the controller also checks a selected branch before entering it. For a blocked route, it turns around, follows the line back to a known junction, and chooses another available exit.

### Checkpoint recognition

The controller samples the center portions of both downward-facing color cameras and classifies their RGB readings. It requires the same recognized color for several consecutive frames, ignores the initial GREEN start area, and advances only when the observed color matches the next target: GREEN, RED, BLUE, then YELLOW. It waits until the robot has left a pad before recognizing another checkpoint event. After confirming YELLOW, it travels a bounded distance and stops both wheels.

## Package contents

- `controllers/ello_starter/ello_starter.py` — controller source.
- `worlds/mission_k391_round01.wbt` — self-contained practice world and robot model.
- `docs/` — robot specification, rules, submission guidance, and troubleshooting.

The practice world is included for repeatable testing; the controller does not use Supervisor ground truth or a fixed route. Confirm the final robot footprint and behavior in Webots before uploading. The official submission channel and deadline are set by the organizers.
