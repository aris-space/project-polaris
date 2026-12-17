# Start-up POLARIS (Foxglove panel)

Start-up checklist of the vehicle in one Foxglove panel: a button for every start-up step and readiness lights
that say when the next step may start.

The panel only renders what `config_pkg/startup_manager` publishes on `/startup/state` and sends button presses on
`/startup/command`. The steps, texts, buttons and checks are defined in
`src/config/config_pkg/config/startup_steps.yaml` (no rebuild of the panel needed to change them).

The manager runs from `config_pkg/launch/base.launch.py` together with the Foxglove bridge. The container starts it
automatically after the build (`docker-compose.yaml`, `START_BASE=1`).

## Build and install

```bash
npm install
npm run package        # -> ros-startup-polaris-<version>.foxe
```

Drag the `.foxe` onto the Foxglove window, or `npm run local-install` (Foxglove desktop on this machine).
Then add the panel "Start-up (POLARIS)" to a layout (e.g. `top_station/layouts/startup.json`).

## Buttons

- Steps that are not ready yet show "waiting for …"; their buttons still work after a confirmation.
- Long-running steps (system, bag, EKF, SBL check, mission) show a Stop button while they run (SIGINT to the
  process group, like Ctrl+C).
- The mission and the Pixhawk reboot always ask for a confirmation; the reboot button only appears when the
  Pixhawk's yaw is latched (`/mavlink_bridge/extnav_status`).
