#!/usr/bin/env bash
# 保存建图结果：二维栅格 + 三维点云，并检查两者是否配套。
#
# 一个地图目录存一套配套的地图：map.yaml + map.pgm（二维栅格，Nav2 规划）与 map.pcd
# （三维先验点云，全局重定位）。导航 launch 的 map_dir 参数指向同一个目录。
# 三维点云由 FAST-LIO 的 /map_save 服务写出到 FAST-LIO 进程的工作目录（nav_map.pcd），
# 随后移入地图目录（PCD_SRC 指定的文件只拷贝）。旧地图整套移到 backup/<时间戳>/，
# 该目录本身也可作为 map_dir 使用。
#
# 用法：
#   ./scripts/save_map.sh                          # 存到默认目录 $ROS_HOME/agx_3dnav_bringup/maps
#   MAP_DIR=~/maps/site_a ./scripts/save_map.sh    # 存到指定目录；导航时 map_dir:=~/maps/site_a
#   PCD_SRC=/path/to/x.pcd ./scripts/save_map.sh

set -euo pipefail

NAV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source "$NAV_ROOT/scripts/env.sh"

MAP_DIR="${MAP_DIR:-${ROS_HOME:-$HOME/.ros}/agx_3dnav_bringup/maps}"
MAP_DIR="$(realpath -m "${MAP_DIR/#\~/$HOME}")"
PCD_MOVE=false
if [[ -z "${PCD_SRC:-}" ]]; then
  fastlio_pid="$(pgrep -x fastlio_mapping | head -n 1 || true)"
  fastlio_cwd="$NAV_ROOT"
  [[ -n "$fastlio_pid" ]] && fastlio_cwd="$(readlink -f "/proc/$fastlio_pid/cwd")"
  PCD_SRC="$fastlio_cwd/nav_map.pcd"
  PCD_MOVE=true
fi
STAMP="$(date +%Y%m%d-%H%M%S)"

mkdir -p "$MAP_DIR"

BACKUP_DIR="$MAP_DIR/backup/$STAMP"
for suffix in yaml pgm pcd; do
  if [[ -f "$MAP_DIR/map.$suffix" ]]; then
    mkdir -p "$BACKUP_DIR"
    mv -f "$MAP_DIR/map.$suffix" "$BACKUP_DIR/"
  fi
done
[[ -d "$BACKUP_DIR" ]] && echo "[save] 旧地图已移到 $BACKUP_DIR"

echo "[save] 二维地图 -> $MAP_DIR/map.yaml"
ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/map" --ros-args -p save_map_timeout:=10.0

echo "[save] 三维点云：请求 FAST-LIO 的 /map_save 服务"
ros2 service call /map_save std_srvs/srv/Trigger

if [[ ! -f "$PCD_SRC" ]]; then
  echo "[save] 未找到 $PCD_SRC。" >&2
  echo "       点云写到 FAST-LIO 进程的工作目录；找不到进程时默认仓库根目录。找到 nav_map.pcd 后" >&2
  echo "       用 PCD_SRC=/path/to/nav_map.pcd $0 重新执行。" >&2
  exit 1
fi

echo "[save] 三维点云 -> $MAP_DIR/map.pcd"
if [[ "$PCD_MOVE" == true ]]; then
  mv -f "$PCD_SRC" "$MAP_DIR/map.pcd"
else
  cp -f "$PCD_SRC" "$MAP_DIR/map.pcd"
fi

exit_code=0
check_map() {
  python3 "$NAV_ROOT/scripts/check_map.py" \
    --map "$MAP_DIR/map.yaml" \
    --pcd "$MAP_DIR/map.pcd" "$@"
}

echo "[save] 一致性检查（先把点云裁到二维地图已知区域外扩 1 m）"
# 三维点云是雷达整趟累积，常含二维地图覆盖不到的远场（走廊尽头、窗外 30 m）。
# 那些点重定位用不上，还会拖慢配准、增加误匹配的机会。
check_map --crop-out "$MAP_DIR/map.pcd" --crop-margin 1.0 || exit_code=$?

if ((exit_code != 0)); then
  echo "[save] 检查未通过，见上面的错误。已保存的文件保留，修正后可重跑检查：" >&2
  echo "       python3 $NAV_ROOT/scripts/check_map.py --map $MAP_DIR/map.yaml --pcd $MAP_DIR/map.pcd" >&2
  exit "$exit_code"
fi

echo "[save] 完成：$MAP_DIR"
default_dir="$(realpath -m "${ROS_HOME:-$HOME/.ros}/agx_3dnav_bringup/maps")"
if [[ "$MAP_DIR" != "$default_dir" ]]; then
  echo "       使用这套地图：map_dir:=$MAP_DIR"
fi
