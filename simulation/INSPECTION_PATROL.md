# Inspection Patrol Simulation

This package includes an inspection-style patrol scene for Gazebo algorithm
verification.

## Launch

```bash
# Gazebo scene only
roslaunch uav_sim_platform inspection_gazebo_only.launch

# PX4 SITL + Gazebo + MAVROS + automatic patrol route
roslaunch uav_sim_platform inspection_patrol.launch

# Open the inspection scene without running the patrol controller
roslaunch uav_sim_platform inspection_patrol.launch patrol:=false
```

## Files

- `worlds/inspection_patrol_world.world`
- `config/inspection_patrol_route.yaml`
- `scripts/inspection_patrol.py`
- `launch/inspection_gazebo_only.launch`
- `launch/inspection_patrol.launch`

## Patrol Topics

- `/inspection/events`: key patrol events.
- `/inspection/patrol_path`: the configured patrol path for RViz.
