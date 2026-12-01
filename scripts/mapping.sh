#!/usr/bin/env bash
# 建图一键启动：（可选）机器人 + 雷达/FAST-LIO（进程内扫描）+ SLAM Toolbox + RViz。
#
# 用法：./scripts/mapping.sh
# 环境变量 NAV_BRINGUP、ROBOT_LAUNCH、NAV_ARGS 的含义同 scripts/nav.sh。

set -u

NAV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TERMINAL_COMMAND="${TERMINAL_COMMAND:-gnome-terminal}"
NAV_BRINGUP="${NAV_BRINGUP:-agx_3dnav_bringup}"
ROBOT_LAUNCH="${ROBOT_LAUNCH:-}"
NAV_ARGS="${NAV_ARGS:-}"

# shellcheck disable=SC1091
source "$NAV_ROOT/scripts/env.sh" || exit 1

if ! command -v "$TERMINAL_COMMAND" >/dev/null 2>&1; then
  echo "未找到 $TERMINAL_COMMAND，请先安装：sudo apt install gnome-terminal" >&2
  exit 1
fi

for package in "$NAV_BRINGUP" agx_3dnav_bringup livox_ros_driver2 fast_lio slam_toolbox rviz2; do
  ros2 pkg prefix "$package" >/dev/null 2>&1 || {
    echo "缺少 ROS 2 包：$package，请先完成构建与依赖安装。" >&2
    exit 1
  }
done

printf -v env_q '%q' "$NAV_ROOT/scripts/env.sh"
printf -v ws_q '%q' "$NAV_ROOT"

terminal_args=()
tab_count=0

add_tab() {
  local title="$1"
  local delay="$2"
  local command="$3"
  local shell_command
  local command_argument

  shell_command="set +u; source $env_q; set -u; cd $ws_q; sleep $delay; echo '[启动] $title'; $command; status=\$?; sleep 1; echo '[退出] $title，状态码：'\$status; exec bash"
  printf -v command_argument 'bash -c %q' "$shell_command"

  if ((tab_count == 0)); then
    terminal_args+=(--window)
  else
    terminal_args+=(--tab)
  fi
  terminal_args+=(
    "--title=$title"
    "--working-directory=$NAV_ROOT"
    --command "$command_argument"
  )
  ((tab_count += 1))
}

if [[ -n "$ROBOT_LAUNCH" ]]; then
  add_tab "机器人" 0 "$ROBOT_LAUNCH"
fi

add_tab "建图" 1 \
  "ros2 launch $NAV_BRINGUP mapping.launch.py rviz:=true $NAV_ARGS"

"$TERMINAL_COMMAND" "${terminal_args[@]}"

echo "建图指令已提交（$NAV_BRINGUP），共 $tab_count 个标签页。完成后运行 scripts/save_map.sh。"
