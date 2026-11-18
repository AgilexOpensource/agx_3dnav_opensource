#!/usr/bin/env bash

# MID360 实机建图一键启动脚本。
# 所有 ROS 2 指令在一个 GNOME Terminal 窗口的多个标签页中运行。

set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
SETUP_FILE="$WORKSPACE_ROOT/install/setup.bash"
BASHRC_FILE="${HOME}/.bashrc"
TERMINAL_COMMAND="${TERMINAL_COMMAND:-gnome-terminal}"

if [[ ! -f "$SETUP_FILE" ]]; then
  echo "未找到工作空间环境文件：$SETUP_FILE" >&2
  echo "请先执行 colcon build。" >&2
  exit 1
fi

if ! command -v "$TERMINAL_COMMAND" >/dev/null 2>&1; then
  echo "未找到 gnome-terminal，请先安装：sudo apt install gnome-terminal" >&2
  exit 1
fi

set +u
[[ -f "$BASHRC_FILE" ]] && source "$BASHRC_FILE"
source "$SETUP_FILE"
set -u

required_packages=(
  lookie_neo_bringup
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
  echo "以下 ROS 2 包尚未安装或编译：${missing_packages[*]}" >&2
  echo "请先运行：./src/setup_and_build.sh" >&2
  exit 1
fi

if command -v ip >/dev/null 2>&1 && ! ip -4 address show 2>/dev/null | grep -q '192\.168\.1\.219/'; then
  echo "警告：未检测到 MID360 配置使用的主机地址 192.168.1.219。" >&2
fi

printf -v setup_file_q '%q' "$SETUP_FILE"
printf -v bashrc_file_q '%q' "$BASHRC_FILE"
printf -v workspace_root_q '%q' "$WORKSPACE_ROOT"
printf -v rviz_config_q '%q' "$(ros2 pkg prefix --share lookie_neo_bringup)/rviz/slambox.rviz"
printf -v scan_config_q '%q' "$(ros2 pkg prefix --share lookie_neo_bringup)/config/Pointcloud2d_3d.yaml"
DDS_PROFILE_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$(ros2 pkg prefix --share lookie_neo_bringup)/config/mapping_fastdds.xml}"
if [[ ! -f "$DDS_PROFILE_FILE" ]]; then
  echo "未找到 Fast DDS 建图传输配置：$DDS_PROFILE_FILE" >&2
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

  # --command 只占用当前标签页的一个参数，后续 --tab 才能继续被
  # gnome-terminal 解析。直接使用 "-- bash -c" 会吞掉后续标签页参数。
  shell_command="set +u; [[ -f $bashrc_file_q ]] && source $bashrc_file_q; source $setup_file_q; export FASTRTPS_DEFAULT_PROFILES_FILE=$dds_profile_q; set -u; cd $workspace_root_q; sleep $delay; echo '[启动] $title'; $command; command_status=\$?; sleep 1; echo '[退出] $title，状态码：'\$command_status; exec bash"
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

# 启动 Neo
add_tab "01 Neo" 0 \
  "ros2 launch lookie_neo_bringup lookie_neo_bringup.launch.py"

# 当前实机使用 PointCloud2 输出模式及 MID360s_config.json。
add_tab "02 Livox MID360" 1 \
  "ros2 launch livox_ros_driver2 rviz_MID360s_launch.py rviz:=false"

# 驱动及 FAST-LIO 自带 RViz 关闭，最终统一使用建图 RViz。
add_tab "03 FAST-LIO" 5 \
  "ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml use_sim_time:=false rviz:=false mapping_scan:=true scan_config_file:=$scan_config_q"

# 扫描、底盘里程计和 TF 在 FAST-LIO 内直接生成，不再转发整帧点云。
add_tab "04 SLAM Toolbox" 11 \
  "ros2 launch lookie_neo_bringup slam_toolbox.launch.py use_sim_time:=false"

# 建图由 SLAM Toolbox 唯一发布 /map。导航 launch 会额外启动静态地图
# map_server 和等待重定位状态的 Nav2，不应在这里启动。
add_tab "05 建图 RViz" 13 \
  "ros2 run rviz2 rviz2 -d $rviz_config_q"

"$TERMINAL_COMMAND" "${terminal_args[@]}"

echo "实机建图指令已提交；完成后使用 save_map.sh 保存地图。"
echo "共创建 $tab_count 个标签页，均位于同一个 GNOME Terminal 窗口中。"
