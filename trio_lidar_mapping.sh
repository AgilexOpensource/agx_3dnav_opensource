#!/usr/bin/env bash

set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
SETUP_FILE="$WORKSPACE_ROOT/install/setup.bash"
BASHRC_FILE="${HOME}/.bashrc"
TERMINAL_COMMAND="${TERMINAL_COMMAND:-gnome-terminal}"

if [[ ! -f "$SETUP_FILE" ]]; then
  echo "Workspace setup not found: $SETUP_FILE" >&2
  echo "Run colcon build first." >&2
  exit 1
fi

if ! command -v "$TERMINAL_COMMAND" >/dev/null 2>&1; then
  echo "Terminal command not found: $TERMINAL_COMMAND" >&2
  exit 1
fi

set +u
[[ -f "$BASHRC_FILE" ]] && source "$BASHRC_FILE"
source "$SETUP_FILE"
set -u

required_packages=(
  lookie_trio_base
  lookie_trio_bringup
  livox_ros_driver2
  fast_lio
  sensor_scan_generation
  slam_toolbox
  rviz2
)

missing_packages=()
for package_name in "${required_packages[@]}"; do
  ros2 pkg prefix "$package_name" >/dev/null 2>&1 || missing_packages+=("$package_name")
done

if ((${#missing_packages[@]} > 0)); then
  echo "Missing packages: ${missing_packages[*]}" >&2
  echo "Run ./src/setup_and_build.sh first." >&2
  exit 1
fi

if command -v ip >/dev/null 2>&1 && ! ip -4 address show 2>/dev/null | grep -q '192\.168\.1\.219/'; then
  echo "Warning: MID360 host address 192.168.1.219 was not detected." >&2
fi

printf -v setup_file_q '%q' "$SETUP_FILE"
printf -v bashrc_file_q '%q' "$BASHRC_FILE"
printf -v workspace_root_q '%q' "$WORKSPACE_ROOT"
printf -v rviz_config_q '%q' "$(ros2 pkg prefix --share lookie_trio_bringup)/rviz/slambox.rviz"
printf -v scan_config_q '%q' "$(ros2 pkg prefix --share lookie_trio_bringup)/config/Pointcloud2d_3d.yaml"
DDS_PROFILE_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$(ros2 pkg prefix --share lookie_trio_bringup)/config/mapping_fastdds.xml}"
if [[ ! -f "$DDS_PROFILE_FILE" ]]; then
  echo "Fast DDS configuration not found: $DDS_PROFILE_FILE" >&2
  echo "Rebuild lookie_trio_bringup to install its configuration." >&2
  exit 1
fi
DDS_PROFILE_FILE="$(realpath -- "$DDS_PROFILE_FILE")"
printf -v dds_profile_q '%q' "$DDS_PROFILE_FILE"

terminal_args=()
tab_count=0

add_tab() {
  local title="$1"
  local delay="$2"
  local command="$3"
  local shell_command
  local command_argument

  shell_command="set +u; [[ -f $bashrc_file_q ]] && source $bashrc_file_q; source $setup_file_q; export FASTRTPS_DEFAULT_PROFILES_FILE=$dds_profile_q; set -u; cd $workspace_root_q; sleep $delay; echo '[Start] $title'; $command; command_status=\$?; sleep 1; echo '[Exit] $title, status: '\$command_status; exec bash"
  printf -v command_argument 'bash -c %q' "$shell_command"

  if ((tab_count == 0)); then
    terminal_args+=(--window)
  else
    terminal_args+=(--tab)
  fi

  terminal_args+=(
    "--title=$title"
    "--working-directory=$WORKSPACE_ROOT"
    --command "$command_argument"
  )
  ((tab_count += 1))
}

add_tab "01 Trio" 0 \
  "ros2 launch lookie_trio_bringup lookie_trio_bringup.launch.py"

add_tab "02 Livox MID360" 1 \
  "ros2 launch livox_ros_driver2 rviz_MID360s_launch.py rviz:=false"

add_tab "03 FAST-LIO" 5 \
  "ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml use_sim_time:=false rviz:=false mapping_scan:=true scan_config_file:=$scan_config_q"

add_tab "04 SLAM Toolbox" 11 \
  "ros2 launch lookie_trio_bringup slam_toolbox.launch.py use_sim_time:=false"

add_tab "05 Mapping RViz" 13 \
  "ros2 run rviz2 rviz2 -d $rviz_config_q"

"$TERMINAL_COMMAND" "${terminal_args[@]}"

echo "Trio mapping commands submitted. Use save_map.sh to save the map."
echo "Created $tab_count tabs in one terminal window."
