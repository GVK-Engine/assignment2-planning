# Cave Navigation: A* Planning with an Energy-Aware Controller

A planner and controller that drives a simulated robot through a cave map at the lowest energy cost it can manage. It plans with A*, prunes the path down to a few waypoints, and drives it with a turn-go-turn controller tuned around one quirk of the energy model.

![Navigation run](assets/navigation_run.gif)

*The full run at 2.5x speed: RViz on the left with the planned path, the Stage simulator on the right with the robot driving it. [Watch the original video](https://drive.google.com/file/d/1lvBmfzK8z3ahSd5n6VimM2n6RULfruUX/view?usp=drive_link).*

## Result

| Metric | Value |
|--------|-------|
| Start and goal | (-7.0, -7.0) to (7.0, 2.5) |
| Total energy consumed | 27.24 units |
| Startup penalties | 1 |
| A* path | 114 cells |
| After pruning | 15 waypoints |
| Cruise speed | 1.5 m/s |
| Run time | about 38 s |

## The problem

The robot has to cross a cave full of rock walls, and every bit of energy it burns is scored. Finding any collision-free path is the easy part. The hard part is the energy model.

The simulator charges a fixed penalty every time the robot starts moving from rest, on top of the normal drain. A planner that stops to turn at every waypoint pays that penalty again and again. My first version stopped 21 times.

## The idea

Two changes fixed it:

- **Fewer corners.** Line-of-sight pruning cuts 114 grid cells to 15 waypoints, an 87% reduction.
- **Never fully stop.** While rotating, the robot keeps creeping forward at 0.05 m/s, so velocity never reaches zero and the penalty fires once, at the start.

Driving fast between waypoints helps too. Less time on the road means less base drain.

## What the run looks like

The blue line is the pruned path, the green line is the raw A* path, and the red sphere is the current target. The robot starts at the bottom left, threads between the rock blocks and loops around the long rock arm to reach the goal on the right.

![RViz path](assets/rviz_path.jpg)

The Stage simulator shows the same cave with the robot (red) at the goal.

![Stage view](assets/stage_view.jpg)

The scoring node confirms it in the terminal: goal reached, 27.24 units of energy, one startup penalty.

![Terminal output](assets/terminal_output.jpg)

## Pipeline

1. **Occupancy grid.** The 500x500 bitmap is loaded, walls are inflated by 0.7 m with `cv2.dilate` so the robot's width is covered, and the map is resampled to an 80x80 grid at 0.2 m per cell.
2. **A\*.** Eight-connected, diagonal cost of root two, Euclidean heuristic. It returns the shortest collision-free path.
3. **Pruning.** A Bresenham line-of-sight check skips every waypoint that has a clear view of a later one.
4. **Control.** In the rotate state the robot turns proportionally to heading error while creeping forward. In the drive state it goes straight at full speed and switches back to rotating when heading drifts past 0.3 rad.

## Tuned parameters

```python
GRID_RESOLUTION  = 0.2
INFLATION_RADIUS = 0.7
LINEAR_SPEED     = 1.5
ANGULAR_SPEED    = 2.0
KP_ANGULAR       = 2.5
HEADING_THRESH   = 0.05
REDRIVE_THRESH   = 0.30
GOAL_THRESH      = 1.0
MINI_LINEAR      = 0.05
```

## More media

[Full navigation run](https://drive.google.com/file/d/1lvBmfzK8z3ahSd5n6VimM2n6RULfruUX/view?usp=drive_link) · [RViz path view](https://drive.google.com/file/d/1WKPI1iHNyEqz40WCqZH5LHwaKRMoRwL0/view?usp=drive_link) · [Energy trace](https://drive.google.com/file/d/1ibqIyQzDfbf6uMLSxc6sVLecrrqw9C3y/view?usp=drive_link) · [Terminal output](https://drive.google.com/file/d/1c_S9tk6issQdo3qZTf-o5Sqn65W5KYYI/view?usp=drivesdk) · [All files](https://drive.google.com/drive/folders/1j-4E_F8HOoRgQLRTpNETGIHLmbHTLv0a?usp=drive_link)

## Layout

```
ras598_assignment_2/
  grid_map.py        occupancy grid and coordinate transforms
  a_star.py          A* from scratch
  planner_node.py    ROS 2 node: planning and control
cave_filled.png      map bitmap
map.yaml             map config
grading_scout.py     energy scoring node
planner_launch.py    launch file
planning.rviz        RViz config
assets/              demo GIF and screenshots
```

## Run it

```bash
ros2 launch stage_ros2 demo.launch.py world:=cave use_stamped_velocity:=false
python3 planner_launch.py
rviz2 -d planning.rviz
python3 planner_node.py
```

Each command goes in its own terminal. The node asks `/get_task` for the start and goal, publishes `/cmd_vel`, and reads `/energy_consumed` for the live score.

## What I would fix next

- **Only one map tested.** The tuning is fitted to this cave and its energy model, so I make no claim it transfers to other maps.
- **Heading is a proportional controller only.** There is no integral or derivative term, and the 0.3 rad redrive threshold was set by hand.
- **Inflation is a fixed 0.7 m.** It is safe here, but it can close narrow gaps a smaller robot could pass.

## Author

Vamshi Krishna Gadde, MS Robotics and Autonomous Systems, Arizona State University
