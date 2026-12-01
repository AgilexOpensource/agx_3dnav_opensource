#!/usr/bin/env bash
# 载入 ROS 2 与工作空间环境。
# 用法：source scripts/env.sh
#
# 工作空间从本仓库向上查找第一个含 install/setup.bash 的目录，
# 本仓库放在 <ws>/src/ 或更深的子目录下都可以；也可用 NAV_WS 指定。

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "请用 source 运行：source ${BASH_SOURCE[0]}" >&2
  exit 1
fi

export NAV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -z "${NAV_WS:-}" ]]; then
  _nav_dir="$(dirname -- "$NAV_ROOT")"
  while [[ "$_nav_dir" != "/" ]]; do
    if [[ -f "$_nav_dir/install/setup.bash" ]]; then
      export NAV_WS="$_nav_dir"
      break
    fi
    _nav_dir="$(dirname -- "$_nav_dir")"
  done
  unset _nav_dir
fi

# ROS 的 setup.bash 不是 nounset-safe，调用方可能开了 set -u，这里临时关掉。
_nav_restore_nounset=0
if [[ $- == *u* ]]; then
  _nav_restore_nounset=1
  set +u
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [[ -n "${NAV_WS:-}" && -f "$NAV_WS/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$NAV_WS/install/setup.bash"
else
  echo "[env] 未找到工作空间的 install/setup.bash，请先在工作空间根目录运行 colcon build" >&2
fi

if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]]; then
  _nav_share="$(ros2 pkg prefix --share agx_3dnav_bringup 2>/dev/null)"
  if [[ -n "$_nav_share" && -f "$_nav_share/config/mapping_fastdds.xml" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$_nav_share/config/mapping_fastdds.xml"
  fi
  unset _nav_share
fi

if ((_nav_restore_nounset)); then
  set -u
fi
unset _nav_restore_nounset
