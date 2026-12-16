# autonomy_bringup_pkg

Nav2 bringup for the vehicle: `launch/autonomy.launch.py`, the Nav2 params and behaviour tree,
the mission CSVs and the operator tools (`nav2_activate`, `wgs84_mission_starter`, …).

## On the vehicle

```bash
# Nav2 stack (not activated yet), as part of the whole system:
ros2 launch config_pkg start_system.launch.py autonomy:=true

# Activate / deactivate Nav2
ros2 run autonomy_bringup_pkg nav2_activate
ros2 run autonomy_bringup_pkg nav2_deactivate

# Whole mission from the loaded waypoint file
ros2 run autonomy_bringup_pkg wgs84_mission_starter

# One waypoint, then hold on station (armed + GUIDED)
ros2 run autonomy_bringup_pkg go_to_waypoint --index 1

# Capture the current position as a waypoint (surface, RTK)
ros2 run autonomy_bringup_pkg capture_waypoint --out <file>.json
```

Both mission tools report when Nav2 gave up on a waypoint ("NOT reached"): the
waypoint follower runs with `stop_on_failure: False`, so the action itself still ends
as "succeeded" in that case.

The mission is chosen in [`params/mission.yaml`](params/mission.yaml) (`mission_csv`, required).

Simulation, running a mission in the sim, and recording/exporting the PurePursuit tracking errors
(`export_tracking_bag_csv`) are documented in the
[simulation README](../../simulation/README.md#32-run-a-mission-csv).
