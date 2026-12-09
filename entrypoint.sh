#!/bin/bash
set -euo pipefail

# ROS setup scripts may reference optional vars that are unset.
# Temporarily disable nounset while sourcing them.
source_with_relaxed_nounset() {
  set +u
  # shellcheck disable=SC1090
  source "$1"
  set -u
}

# Resolve the base ROS setup script across image variants.
find_base_ros_setup() {
  local setup_path=""
  local ros2_bin=""
  local ros2_prefix=""

  # Common layouts used by official ROS images and custom L4T images.
  for setup_path in \
    "/opt/ros/${ROS_DISTRO}/setup.bash" \
    "/usr/local/ros/${ROS_DISTRO}/setup.bash" \
    "/usr/local/ros2/${ROS_DISTRO}/setup.bash" \
    "/usr/local/ros2_${ROS_DISTRO}/setup.bash"; do
    if [ -f "${setup_path}" ]; then
      printf '%s\n' "${setup_path}"
      return 0
    fi
  done

  # Fallback: infer from the ros2 executable when it is on PATH.
  if ros2_bin="$(command -v ros2 2>/dev/null)"; then
    ros2_prefix="$(dirname "$(dirname "${ros2_bin}")")"
    setup_path="${ros2_prefix}/setup.bash"
    if [ -f "${setup_path}" ]; then
      printf '%s\n' "${setup_path}"
      return 0
    fi
  fi

  return 1
}

# Write a shell hook and ensure interactive bash shells source ROS automatically.
install_ros_shell_hook() {
  local base_setup="$1"
  local hook_path="/etc/profile.d/polaris_ros_setup.sh"
  local user_hook_path="${HOME}/.polaris_ros_setup.sh"
  local source_line=""

  if [ -w "/etc/profile.d" ]; then
    cat > "${hook_path}" <<EOF
#!/usr/bin/env bash
if [ -f "${base_setup}" ]; then
  source "${base_setup}"
fi
if [ -f "${ROS_WS}/install/setup.bash" ]; then
  source "${ROS_WS}/install/setup.bash"
fi
EOF
    chmod 0644 "${hook_path}"
    source_line="[ -f ${hook_path} ] && source ${hook_path}"
  else
    cat > "${user_hook_path}" <<EOF
#!/usr/bin/env bash
if [ -f "${base_setup}" ]; then
  source "${base_setup}"
fi
if [ -f "${ROS_WS}/install/setup.bash" ]; then
  source "${ROS_WS}/install/setup.bash"
fi
EOF
    chmod 0644 "${user_hook_path}"
    source_line="[ -f ${user_hook_path} ] && source ${user_hook_path}"
  fi

  if [ -f "${HOME}/.bashrc" ]; then
    if ! grep -Fqx "${source_line}" "${HOME}/.bashrc"; then
      printf '\n%s\n' "${source_line}" >> "${HOME}/.bashrc"
    fi
  fi
}

# Returns 0 if a basic internet connection is available, 1 otherwise.
# Tries several endpoints and succeeds if ANY connects. Port 443 (HTTPS) is included because many
# networks (home routers, ISPs, campus/corporate) block outbound port 53 to public DNS resolvers,
# which made the old single 8.8.8.8:53 probe report "no internet" on networks that were in fact online.
has_internet() {
  for hostport in 8.8.8.8/53 1.1.1.1/53 8.8.8.8/443 1.1.1.1/443; do
    if timeout 3 bash -c "echo >/dev/tcp/${hostport}" 2>/dev/null; then
      return 0
    fi
  done
  return 1
}

# apt needs root. The vehicle images run as root; the sim image runs as a normal user with sudo.
SUDO=""
if [ "$(id -u)" != "0" ] && command -v sudo >/dev/null 2>&1; then
  SUDO="sudo"
fi

# --- Config defaults ---
ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS_WS="${ROS_WS:-/ros2_ws}"
AUTO_BUILD="${AUTO_BUILD:-1}"
ROSDEP_INSTALL="${ROSDEP_INSTALL:-1}"
REFRESH_PY_PACKAGES="${REFRESH_PY_PACKAGES:-1}"
ROSDEP_SKIP_KEYS="${ROSDEP_SKIP_KEYS:-pymavlink dvl_a50 python3-jetson-gpio casadi}"

# 1) Source base ROS env (already present in image, but keep explicit here).
BASE_ROS_SETUP=""
if BASE_ROS_SETUP="$(find_base_ros_setup)"; then
  echo "[entrypoint] Sourcing base ROS setup: ${BASE_ROS_SETUP}"
  source_with_relaxed_nounset "${BASE_ROS_SETUP}"
  install_ros_shell_hook "${BASE_ROS_SETUP}"
else
  echo "[entrypoint] Warning: Could not find base ROS setup for ROS_DISTRO=${ROS_DISTRO}."
fi

if [ ! -d "${ROS_WS}" ]; then
  echo "Workspace directory not found: ${ROS_WS}"
  exit 1
fi

cd "${ROS_WS}"

# 1.2) Simulation packages are x86/dev-machine only. Only the :sim image sets POLARIS_SIM=1.
# src/simulation/COLCON_IGNORE (committed) hides them from every default colcon/rosdep run;
# in sim mode they are added explicitly as base paths instead of deleting that file.
# Non-sim builds pass no --base-paths at all, so colcon's default discovery is unchanged.
SIM_BASE_PATHS=()
COLCON_BASE_PATH_ARGS=()
if [ "${POLARIS_SIM:-0}" = "1" ]; then
  for sim_pkg in "${ROS_WS}"/src/simulation/*/; do
    [ -f "${sim_pkg}package.xml" ] && SIM_BASE_PATHS+=("src/simulation/$(basename "${sim_pkg}")")
  done
  COLCON_BASE_PATH_ARGS=(--base-paths . "${SIM_BASE_PATHS[@]}")
  if [ -f /opt/sim_deps/install/setup.bash ]; then
    source_with_relaxed_nounset /opt/sim_deps/install/setup.bash
  fi
  export GZ_VERSION=harmonic
  export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/sim_deps/install/ardupilot_gazebo/lib/ardupilot_gazebo:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
  export PATH="/opt/ardupilot/build/sitl/bin:${PATH}"
  echo "[entrypoint] Simulation packages ENABLED (POLARIS_SIM=1): ${SIM_BASE_PATHS[*]}"
else
  ROSDEP_SKIP_KEYS="${ROSDEP_SKIP_KEYS} ros_gz_bridge ros_gz_sim"
  echo "[entrypoint] Simulation packages ignored (POLARIS_SIM unset)."
fi

# 1.5) Initialize and repair submodules if git is available.
if command -v git >/dev/null 2>&1 && [ -f "${ROS_WS}/setup_submodules.sh" ]; then
  # Ensure the script is executable.
  chmod +x "${ROS_WS}/setup_submodules.sh"
  # Run the standalone submodule setup script.
  "${ROS_WS}/setup_submodules.sh"
fi

# 2) Optional dependency install for mounted workspaces.
if [ "${ROSDEP_INSTALL}" = "1" ]; then
  if command -v rosdep >/dev/null 2>&1; then
    rosdep fix-permissions
    if has_internet; then
      echo "[entrypoint] Updating package lists..."
      ${SUDO} apt-get update

      echo "[entrypoint] Updating rosdep rules..."
      rosdep update || true

      if command -v rosdep-install-workspace >/dev/null 2>&1; then
        rosdep-install-workspace "${ROS_WS}"
      else
        echo "[entrypoint] Installing dependencies with rosdep..."
        rosdep install --from-paths src "${SIM_BASE_PATHS[@]}" --ignore-src -r -y --skip-keys "${ROSDEP_SKIP_KEYS}"
      fi
    else
      echo "[entrypoint] No internet access — skipping apt-get update, rosdep update, and rosdep install."
    fi
  else
    echo "ROSDEP_INSTALL=1 but neither 'rosdep-install-workspace' nor 'rosdep' was found."
    exit 1
  fi
fi

# 3) Optional build step (disabled by default for runtime images).
if [ "${AUTO_BUILD}" = "1" ]; then
  if [ "${CLEAN_BUILD:-0}" = "1" ]; then
    rm -rf build install log
  elif [ "${REFRESH_PY_PACKAGES}" = "1" ]; then
    # Generic safeguard for Python package entry-point changes:
    # rebuild Python packages from a clean package-local state.
    # This avoids stale install artifacts when setup.py console_scripts change.
    while IFS= read -r -d '' setup_py; do
      pkg_dir="$(dirname "${setup_py}")"
      pkg_name="$(basename "${pkg_dir}")"
      rm -rf "build/${pkg_name}" "install/${pkg_name}"
    done < <(find "${ROS_WS}/src" -name setup.py -print0)
  fi

  if ! command -v colcon >/dev/null 2>&1; then
    echo "AUTO_BUILD=1 but 'colcon' was not found in PATH."
    exit 1
  fi

  # Old layouts used src/sensors/dvl-a50 (hyphen). Submodule path is dvl_a50 (underscore).
  # Stale CMakeCache keeps the old path and breaks colcon until build/ is removed.
  if [ -f "${ROS_WS}/build/dvl_a50/CMakeCache.txt" ] \
    && grep -q 'dvl-a50' "${ROS_WS}/build/dvl_a50/CMakeCache.txt" 2>/dev/null; then
    echo "[entrypoint] Clearing dvl_a50 build/install (CMake cache referenced removed dvl-a50 path)."
    rm -rf "${ROS_WS}/build/dvl_a50" "${ROS_WS}/install/dvl_a50"
  fi

  colcon build --symlink-install "${COLCON_BASE_PATH_ARGS[@]}"
  echo "[POLARIS] BUILD COMPLETE"
fi

# 4) Source overlay for this process tree when available.
if [ -f "${ROS_WS}/install/setup.bash" ]; then
  source_with_relaxed_nounset "${ROS_WS}/install/setup.bash"
fi

# Enable Shared Memory for FastDDS to reduce CPU copy for camera streams overhead
export FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/shm_profile.xml

# 5) Execute command passed by docker/compose.
cat <<'NAUTICAL_ASCII'
[entrypoint] ---------------------------------------------------------------
  ____   ___  _        _    ____  ___ ____
 |  _ \ / _ \| |      / \  |  _ \|_ _/ ___|
 | |_) | | | | |     / _ \ | |_) || |\___ \
 |  __/| |_| | |___ / ___ \|  _ < | | ___) |
 |_|    \___/|_____/_/   \_\_| \_\___|____/
[entrypoint] ---------------------------------------------------------------
NAUTICAL_ASCII
echo "[entrypoint] Initialization complete. Launching command: $*"
exec "$@"
