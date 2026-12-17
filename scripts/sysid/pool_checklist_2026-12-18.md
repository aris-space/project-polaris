# Pool day 2026-12-18: step-by-step checklist

Follow from top to bottom. Tick each box. Do not skip.

**Recording:** Foxglove recorder plugin, mode **all** (never `selection`: the runner needs `/sysid/event`
recorded). Name = the bag name given below. Start before the first command of a bag, stop after the last.

**Runner terminal:** in the container on the Jetson, always in `/ros2_ws/scripts/sysid/command_scripts`.

**One direction per command.** Every command line below is one segment in one direction (forward, then
backward, then the next level). After each line the joystick is active again, so the vehicle is put back in
place before the next one. Directions: surge + = forward, − = backward; sway + = right, − = left;
yaw + = clockwise, − = counter-clockwise.

> **Shortcut, allowed at any time:** several levels and both directions in one command, e.g.
> `python3 sysid_run.py surge 75 125 175 --both` (runs +75, −75, +125, −125, ...). The runner then does them
> back to back with **no joystick in between** (only Enter), so start it at the pool centre; it shuttles back
> and forth and cuts thrust after 8 m (`--max-dist`). Before each segment it shows
> `... m towards where this segment goes`: **more than +2 m → `q`**, re-centre, run the rest.
> Use the same bag name, `--rep` and `--set` as the single lines it replaces.

**Notes sheet:** for every bag write the time, the bag name, the battery voltage and anything odd.

**Time:** about 4 h 25 min without F, 4 h 40 min with F (1.5 min per command line incl. driving back and
the 20 s wait; two battery swaps). Start E1 no later than 2 h 45 min after A1; if later, cut as in G.

---

## A. On deck (vehicle out of the water)

- [ ] A1. Weigh the vehicle as it dives (ballast, tether connector). Write down the mass.
- [ ] A2. Power on the vehicle.
- [ ] A3. Open QGC. Check: firmware is `5ef504a5`.
- [ ] A4. QGC: `AHLD_MANYW` = 1.
- [ ] A5. QGC: `FS_GCS_ENABLE` is on. Write down the value of `FS_PILOT_INPUT`.
- [ ] A6. **Close QGC.** (Keep it closed all day. If you open it again, redo A8.)
- [ ] A7. `ros2 service call /health_check std_srvs/srv/Trigger` → no FAIL. (DVL warning is OK in air.)
- [ ] A8. Check each rate (Ctrl-C after a few seconds):
    ```
    ros2 topic hz /pixhawk/servo_output_raw      # ~50
    ros2 topic hz /pixhawk/scaled_pressure       # ~50
    ros2 topic hz /odometry/filtered/local       # ~30
    ros2 topic hz /imu/data                      # 50 or more
    ```
- [ ] A9. `ros2 topic echo /diagnostics | grep -A3 "Battery: Voltage"` → a voltage is shown.
- [ ] A10. Leak / vacuum test.
- [ ] A11. Measure the pool depth and width. Mark on the deck: the pool centre (12.5 m), and a point 2 m
  from one end wall (zigzag start, D14).

## B. In the water (checks, no data yet)

- [ ] B1. Pool pump and jets off. Lane clear. One person feeds the tether all day, always slack.
- [ ] B2. Put the vehicle in. Arm. Joystick: **ALT_HOLD**.
- [ ] B3. Go to a depth at least 1 m below the surface and 1 m above the floor. Keep this depth all day.
- [ ] B4. DVL is locked. Redo A8.
- [ ] B5. **Mixer check bag** `mixer_check`.
    - Start recording.
    - Joystick, about 5 s each, 5 s still in between:
      still → sway right → sway left → heave up → heave down → yaw right → yaw left → still.
    - Stop recording.
    - Look at the bag (Foxglove):
        - during sway: yaw rate stays near zero;
        - during heave: pitch stays near zero;
        - after yaw: lateral PWMs (servo 2 and 6) go back to 1500 and the turn slows down by itself.
    - All OK → go on. Not OK → stop and decide before any run.
- [ ] B6. **First segment and abort test**, bag `first_check`. Vehicle at the pool centre, still.
    - Start recording.
    - `python3 sysid_run.py surge 125` → Enter when still.
    - Check the printout: speed u is positive, and no "lateral thrusters ran during the coast" warning.
    - `python3 sysid_run.py surge 125` again → press **Ctrl-C while it is thrusting** → thrusters stop,
      the joystick works again.
    - Stop recording.

## C. How every run works (read once)

1. Start recording with the bag name.
2. For **each command line** of the bag:
    1. Joystick: put the vehicle at the **pool centre**, facing down the pool (**face across** where the
       run says so: then sway goes along the 25 m). ALT_HOLD, still, tether slack.
    2. Wait until the vehicle and the water are still (**at least 20 s**).
    3. Type the line, press **Enter** at the prompt. (`s` = skip, `q` = quit.)
    4. Wait for `Done; joystick is active again.`
    5. Read the printout. `NOT STEADY`, `cut early` or a `WARNING` → write it down and run that same line
       once more.
3. Stop recording. Write the time, bag and voltage on the notes sheet.

**Emergency:** while the runner drives, the sticks do nothing. Take over with a joystick mode change
(MANUAL: Triangle + D-pad Left), L3/R3 (disarm) or Ctrl-C in the runner terminal. All three stop the runner
at once. After a mode change or L3/R3, switch back to ALT_HOLD (and re-arm) before the next line.

**Battery swap (any time):** disarm, swap, power on, redo A7 to A9 and B4, write the time down. Then one
reference bag `ref_after_swap_<n>`:
```
python3 sysid_run.py surge 175
python3 sysid_run.py surge -175
```

## D. Round 1

- [ ] D1. Bag `hover_start`
    ```
    python3 sysid_run.py hover 60
    ```
- [ ] D2. Bag `ref_start`
    ```
    python3 sysid_run.py surge 175
    python3 sysid_run.py surge -175
    ```
- [ ] D3. Bag `surge_r1`
    ```
    python3 sysid_run.py surge 75
    python3 sysid_run.py surge -75
    python3 sysid_run.py surge 125
    python3 sysid_run.py surge -125
    python3 sysid_run.py surge 175
    python3 sysid_run.py surge -175
    python3 sysid_run.py surge 225
    python3 sysid_run.py surge -225
    python3 sysid_run.py surge 275
    python3 sysid_run.py surge -275
    ```
- [ ] D4. Bag `yaw_r1`
    ```
    python3 sysid_run.py yaw 125
    python3 sysid_run.py yaw -125
    python3 sysid_run.py yaw 175
    python3 sysid_run.py yaw -175
    python3 sysid_run.py yaw 225
    python3 sysid_run.py yaw -225
    python3 sysid_run.py yaw 300
    python3 sysid_run.py yaw -300
    ```
- [ ] D5. Bag `sway_r1`. **Face across.**
    ```
    python3 sysid_run.py sway 150
    python3 sysid_run.py sway -150
    python3 sysid_run.py sway 225
    python3 sysid_run.py sway -225
    python3 sysid_run.py sway 300
    python3 sysid_run.py sway -300
    python3 sysid_run.py sway 375
    python3 sysid_run.py sway -375
    ```
- [ ] D6. Bag `turn_r1` (surge first, the turn is added once surge is steady)
    ```
    python3 sysid_run.py surge 175 --add-yaw 200
    python3 sysid_run.py surge -175 --add-yaw 200
    python3 sysid_run.py surge 175 --add-yaw -200
    python3 sysid_run.py surge -175 --add-yaw -200
    python3 sysid_run.py surge 225 --add-yaw 200
    python3 sysid_run.py surge 225 --add-yaw -200
    ```
    If a turn comes within 2 m of a side wall, add `--add-s 10` to the remaining turn lines.
- [ ] D7. Before the validation runs, limit the joystick to the tested range:
    ```
    ros2 param set /manual_altitude_hold_control_node controller_gain_x 275.0
    ros2 param set /manual_altitude_hold_control_node controller_gain_y 375.0
    ros2 param set /manual_altitude_hold_control_node controller_gain_r 300.0
    ```
    Each answers `Set parameter successful`. The limits stay on for the rest of the day.
- [ ] D8. Bag `val_free_1`
    - `python3 sysid_run.py mark validation_start` (takes about 3 s; a WARNING → run it again)
    - Joystick, 3 min: 5 s still, mixed speeds, both turn directions, surge + yaw, some sway. Hold each input
      2 to 5 s. No quick forward/backward flips. 5 s still at the end.
    - `python3 sysid_run.py mark validation_end`
- [ ] D9. Bag `val_free_2`: same as D8.
- [ ] D10. Bag `val_mission`: same as D8, but drive 3 to 4 parallel lanes with turns.
- [ ] D11. Bag `ref_middle`
    ```
    python3 sysid_run.py surge 175
    python3 sysid_run.py surge -175
    ```
- [ ] D12. Bag `doublet_sway` (right 4 s, then left 4 s)
    ```
    python3 sysid_run.py doublet sway 225 --set holdout --rep 1
    python3 sysid_run.py doublet sway 225 --set holdout --rep 2
    ```
- [ ] D13. Bag `doublet_yaw` (clockwise 4 s, then counter-clockwise 4 s)
    ```
    python3 sysid_run.py doublet yaw 200 --set holdout --rep 1
    python3 sysid_run.py doublet yaw 200 --set holdout --rep 2
    ```
- [ ] D14. Bag `zigzag`. **Not from the centre:** start at the deck mark 2 m from the end wall, facing down
  the pool. It drives 10 to 15 m forward while the yaw flips at ±20°.
    ```
    python3 sysid_run.py zigzag 175 200 --max-dist 16 --set holdout --rep 1
    python3 sysid_run.py zigzag 175 200 --max-dist 16 --set holdout --rep 2
    ```
    The printout gives the number of reversals. `zigzag cut early` with fewer than 2 → run it again.

## E. Round 2

Highest level first this time. If the lowest level of an axis gave `NOT STEADY` in round 1, leave it out.

- [ ] E1. Bag `surge_r2`
    ```
    python3 sysid_run.py surge 275 --rep 2
    python3 sysid_run.py surge -275 --rep 2
    python3 sysid_run.py surge 225 --rep 2
    python3 sysid_run.py surge -225 --rep 2
    python3 sysid_run.py surge 175 --rep 2
    python3 sysid_run.py surge -175 --rep 2
    python3 sysid_run.py surge 125 --rep 2
    python3 sysid_run.py surge -125 --rep 2
    python3 sysid_run.py surge 75 --rep 2
    python3 sysid_run.py surge -75 --rep 2
    ```
- [ ] E2. Bag `yaw_r2`
    ```
    python3 sysid_run.py yaw 300 --rep 2
    python3 sysid_run.py yaw -300 --rep 2
    python3 sysid_run.py yaw 225 --rep 2
    python3 sysid_run.py yaw -225 --rep 2
    python3 sysid_run.py yaw 175 --rep 2
    python3 sysid_run.py yaw -175 --rep 2
    python3 sysid_run.py yaw 125 --rep 2
    python3 sysid_run.py yaw -125 --rep 2
    ```
- [ ] E3. Bag `sway_r2`. **Face across.**
    ```
    python3 sysid_run.py sway 375 --rep 2
    python3 sysid_run.py sway -375 --rep 2
    python3 sysid_run.py sway 300 --rep 2
    python3 sysid_run.py sway -300 --rep 2
    python3 sysid_run.py sway 225 --rep 2
    python3 sysid_run.py sway -225 --rep 2
    python3 sysid_run.py sway 150 --rep 2
    python3 sysid_run.py sway -150 --rep 2
    ```
- [ ] E4. Bag `turn_r2`
    ```
    python3 sysid_run.py surge 175 --add-yaw 200 --rep 2
    python3 sysid_run.py surge -175 --add-yaw 200 --rep 2
    python3 sysid_run.py surge 175 --add-yaw -200 --rep 2
    python3 sysid_run.py surge -175 --add-yaw -200 --rep 2
    python3 sysid_run.py surge 225 --add-yaw 200 --rep 2
    python3 sysid_run.py surge 225 --add-yaw -200 --rep 2
    ```
- [ ] E5. Bag `steps_holdout` (**face across** for the two sway lines)
    ```
    python3 sysid_run.py surge 150 --set holdout
    python3 sysid_run.py surge -150 --set holdout
    python3 sysid_run.py surge 250 --set holdout
    python3 sysid_run.py surge -250 --set holdout
    python3 sysid_run.py yaw 150 --set holdout
    python3 sysid_run.py yaw -150 --set holdout
    python3 sysid_run.py yaw 250 --set holdout
    python3 sysid_run.py yaw -250 --set holdout
    python3 sysid_run.py sway 250 --set holdout
    python3 sysid_run.py sway -250 --set holdout
    ```
- [ ] E6. Bag `end`
    ```
    python3 sysid_run.py surge 175 --rep 3
    python3 sysid_run.py surge -175 --rep 3
    python3 sysid_run.py hover 60
    ```

## F. Only if time is left

- [ ] F1. Bag `surge_sway`
    ```
    python3 sysid_run.py surge 175 --add-sway 225
    python3 sysid_run.py surge -175 --add-sway 225
    python3 sysid_run.py surge 175 --add-sway -225
    python3 sysid_run.py surge -175 --add-sway -225
    ```
- [ ] F2. Bag `sway_yaw`. **Face across.**
    ```
    python3 sysid_run.py sway 225 --add-yaw 200
    python3 sysid_run.py sway -225 --add-yaw 200
    python3 sysid_run.py sway 225 --add-yaw -200
    python3 sysid_run.py sway -225 --add-yaw -200
    ```

## G. If time runs short

Skip in this order: F2, F1, E4, the `--rep 2` lines of D12 to D14, E3, E5, E2.
**Never skip** D1 to D6, one of D8/D9, D11, the `--rep 1` lines of D12 to D14, E1, E6.

## H. Before leaving the pool

- [ ] H1. Copy all bags, `recordings/sysid_segments_*.csv` and the parameter file to the laptop.
- [ ] H2. Notes sheet photographed.
