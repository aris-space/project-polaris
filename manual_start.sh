#!/bin/bash
set -euo pipefail

BUILD_START=$(date -u +%Y-%m-%dT%H:%M:%SZ)
docker compose down
docker compose up -d

echo "Waiting for build to complete... (if nothing prints check if container already running)"
while IFS= read -r line; do
    echo "$line"
    if echo "$line" | grep -q "\[POLARIS\] BUILD COMPLETE"; then
        break
    fi
done < <(docker logs -f --since "$BUILD_START" jetson-container 2>&1)

# The container starts the base itself after the build (docker-compose.yaml command: Foxglove bridge +
# startup_manager). The rest (start_system, EKF, calibrations, bag, mission) is started from the
# Foxglove "Start-up (POLARIS)" panel. This tmux session is only a shell in the container.
# Without the panel: set START_BASE=0 in docker-compose.yaml and run start_system.launch.py here.
echo "Base runs in the container (Foxglove bridge + startup_manager): open Foxglove, panel 'Start-up (POLARIS)'."
docker exec jetson-container tmux kill-session -t polaris 2>/dev/null || true
docker exec jetson-container tmux new-session -d -s polaris \
    "bash -c 'source /ros2_ws/install/setup.bash; echo Start-up: Foxglove panel Start-up POLARIS; exec bash'"

docker exec jetson-container tmux split-window -h -t polaris

docker exec -it jetson-container tmux attach -t polaris
