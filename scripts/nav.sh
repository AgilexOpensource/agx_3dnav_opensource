#!/usr/bin/env bash
# 定位导航一键启动：（可选）机器人、雷达与 LIO、全局重定位、Nav2 分标签页按顺序启动。
#
# 用法：./scripts/nav.sh
# 环境变量：
#   NAV_BRINGUP   提供 lio / nav2 launch 的包，默认 agx_3dnav_bringup。
#   ROBOT_LAUNCH  第一个标签页里启动机器人本体的命令，空值不启动。
#   NAV_ARGS      追加到各 launch 的参数，例如 robot_config:=/path/robot.yaml。
# 想要单进程启动整套导航，直接运行：
#   ros2 launch agx_3dnav_bringup nav.launch.py robot_config:=/path/robot.yaml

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

for package in "$NAV_BRINGUP" agx_3dnav_bringup livox_ros_driver2 fast_lio lio_interface \
               global_relocalization_kiss_matcher nav2_bringup rviz2; do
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

add_tab "雷达与 LIO" 1 \
  "ros2 launch $NAV_BRINGUP lio.launch.py mode:=nav $NAV_ARGS"

add_tab "全局重定位" 8 \
  "ros2 launch agx_3dnav_bringup relocalization.launch.py $NAV_ARGS"

add_tab "Nav2 与 RViz" 10 \
  "ros2 launch $NAV_BRINGUP nav2.launch.py rviz:=true $NAV_ARGS"

"$TERMINAL_COMMAND" "${terminal_args[@]}"

echo "定位导航指令已提交（$NAV_BRINGUP），共 $tab_count 个标签页。"
