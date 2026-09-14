#!/usr/bin/env bash
# Install dependencies and build robot1_lite_nav_ws on Ubuntu 22.04 / ROS 2 Humble.

set -Eeuo pipefail

readonly SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "$(basename -- "$SCRIPT_DIR")" == "src" ]]; then
  readonly WS_ROOT="$(dirname -- "$SCRIPT_DIR")"
  readonly SRC_DIR="$SCRIPT_DIR"
else
  readonly WS_ROOT="$SCRIPT_DIR"
  readonly SRC_DIR="$WS_ROOT/src"
fi

ROS_VERSION_NAME="${ROS_DISTRO:-humble}"
BUILD_JOBS="${BUILD_JOBS:-}"
CHECK_ONLY=0
CLEAN_BUILD=0
SKIP_BUILD=0
INSTALL_LIVOX=1
INSTALL_ROBIN=1
INSTALL_UGV=1

# Override these from the environment when a deployment requires a fixed fork/ref.
LIVOX_SDK_REPOSITORY="${LIVOX_SDK_REPOSITORY:-https://github.com/Livox-SDK/Livox-SDK2.git}"
LIVOX_SDK_REF="${LIVOX_SDK_REF:-master}"
ROBIN_REPOSITORY="${ROBIN_REPOSITORY:-https://github.com/MIT-SPARK/ROBIN.git}"
ROBIN_REF="${ROBIN_REF:-v.1.2.7}"
UGV_SDK_REPOSITORY="${UGV_SDK_REPOSITORY:-https://github.com/agilexrobotics/ugv_sdk.git}"
UGV_SDK_REF="${UGV_SDK_REF:-master}"

BASE_APT_PACKAGES=(
  build-essential cmake ninja-build pkg-config git curl wget gnupg lsb-release
  software-properties-common python3-pip python3-rosdep
  python3-colcon-common-extensions python3-vcstool
  libeigen3-dev libtbb-dev liblz4-dev libflann-dev libpcl-dev libapr1-dev
  libtinyxml2-dev nlohmann-json3-dev libomp-dev libboost-all-dev
  libsqlite3-dev liboctomap-dev libyaml-cpp-dev
)

usage() {
  cat <<'EOF'
Usage: ./src/setup_and_build.sh [options]

By default the script reports missing dependencies, installs them, and builds
the complete workspace.

Options:
  --check-only       Only inspect dependencies; do not modify the machine
  --clean            Remove this workspace's build/install/log before building
  --skip-build       Install dependencies without compiling the workspace
  --jobs N           Number of parallel build workers (default: min(CPU, 4))
  --ros-distro NAME  ROS 2 distribution (default: humble)
  --no-livox-sdk     Do not install Livox-SDK2
  --no-robin         Do not install ROBIN
  --no-ugv-sdk       Do not clone ugv_sdk into src
  -h, --help         Show this help

Environment overrides:
  BUILD_JOBS, LIVOX_SDK_REPOSITORY, LIVOX_SDK_REF,
  ROBIN_REPOSITORY, ROBIN_REF, UGV_SDK_REPOSITORY, UGV_SDK_REF
EOF
}

log() { printf '\n\033[1;34m[robot1 setup]\033[0m %s\n' "$*"; }
ok() { printf '  \033[32m[OK]\033[0m      %s\n' "$*"; }
missing() { printf '  \033[33m[MISSING]\033[0m %s\n' "$*"; }
warn() { printf '  \033[33m[WARN]\033[0m    %s\n' "$*" >&2; }
die() { printf '\n\033[31m[ERROR]\033[0m %s\n' "$*" >&2; exit 1; }

while (($#)); do
  case "$1" in
    --check-only) CHECK_ONLY=1 ;;
    --clean) CLEAN_BUILD=1 ;;
    --skip-build) SKIP_BUILD=1 ;;
    --jobs)
      shift
      (($#)) || die "--jobs requires a positive integer"
      BUILD_JOBS="$1"
      ;;
    --ros-distro)
      shift
      (($#)) || die "--ros-distro requires a value"
      ROS_VERSION_NAME="$1"
      ;;
    --no-livox-sdk) INSTALL_LIVOX=0 ;;
    --no-robin) INSTALL_ROBIN=0 ;;
    --no-ugv-sdk) INSTALL_UGV=0 ;;
    -h|--help) usage; exit 0 ;;
    *) die "Unknown option: $1 (use --help)" ;;
  esac
  shift
done

[[ -d "$SRC_DIR" ]] || die "Workspace source directory not found: $SRC_DIR"
[[ -f /etc/os-release ]] || die "Only Ubuntu Linux is supported"
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" == "ubuntu" ]] || die "Unsupported OS: ${PRETTY_NAME:-unknown}; Ubuntu 22.04 is required"
[[ "${VERSION_ID:-}" == "22.04" ]] || die "Unsupported Ubuntu ${VERSION_ID:-unknown}; this workspace targets Ubuntu 22.04"

if [[ -z "$BUILD_JOBS" ]]; then
  cpu_count="$(nproc 2>/dev/null || printf '2')"
  if ((cpu_count > 4)); then BUILD_JOBS=4; else BUILD_JOBS="$cpu_count"; fi
fi
[[ "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]] || die "Invalid build worker count: $BUILD_JOBS"

if ((EUID == 0)); then
  SUDO=()
else
  SUDO=(sudo)
fi

has_command() { command -v "$1" >/dev/null 2>&1; }
has_apt_package() {
  local package_status
  package_status="$(dpkg-query -W -f='${Status}' "$1" 2>/dev/null || true)"
  [[ "$package_status" == *"ok installed"* ]]
}
has_cmake_package() {
  local package_name="$1"
  local config_path
  local candidate_root
  local search_roots=()
  for candidate_root in /usr /usr/local /opt/ros "$WS_ROOT/install"; do
    [[ -d "$candidate_root" ]] && search_roots+=("$candidate_root")
  done
  config_path="$(find "${search_roots[@]}" \
    \( -iname "${package_name}Config.cmake" -o -iname "${package_name}-config.cmake" \) \
    -print -quit 2>/dev/null)"
  [[ -n "$config_path" ]]
}
has_workspace_package() {
  local package_name="$1"
  local manifest
  while IFS= read -r -d '' manifest; do
    if grep -q "<name>${package_name}</name>" "$manifest"; then
      return 0
    fi
  done < <(find "$SRC_DIR" -name package.xml -type f -print0 2>/dev/null)
  return 1
}
has_ugv_sdk() { has_workspace_package ugv_sdk || has_cmake_package ugv_sdk; }
has_livox_sdk() {
  local linker_cache
  linker_cache="$(ldconfig -p 2>/dev/null || true)"
  [[ -f /usr/local/include/livox_lidar_api.h || -f /usr/include/livox_lidar_api.h ]] &&
    [[ "$linker_cache" == *"liblivox_lidar_sdk_shared"* ]]
}

log "Workspace: $WS_ROOT"
printf '  OS:          %s\n' "$PRETTY_NAME"
printf '  Architecture: %s\n' "$(dpkg --print-architecture)"
printf '  ROS distro:   %s\n' "$ROS_VERSION_NAME"
printf '  Build jobs:   %s\n' "$BUILD_JOBS"

log "Dependency inspection"
missing_count=0
for tool_name in git cmake pkg-config python3; do
  if has_command "$tool_name"; then ok "command: $tool_name"; else missing "command: $tool_name"; ((missing_count+=1)); fi
done

missing_apt_packages=()
for apt_package in "${BASE_APT_PACKAGES[@]}"; do
  if ! has_apt_package "$apt_package"; then
    missing_apt_packages+=("$apt_package")
  fi
done
if ((${#missing_apt_packages[@]} == 0)); then
  ok "base apt development libraries"
else
  missing "apt packages: ${missing_apt_packages[*]}"
  ((missing_count+=${#missing_apt_packages[@]}))
fi

if [[ -f "/opt/ros/$ROS_VERSION_NAME/setup.bash" ]]; then
  ok "ROS 2 $ROS_VERSION_NAME"
else
  missing "ROS 2 $ROS_VERSION_NAME"
  ((missing_count+=1))
fi

if has_command colcon; then ok "colcon"; else missing "colcon"; ((missing_count+=1)); fi
if has_command rosdep; then ok "rosdep"; else missing "rosdep"; ((missing_count+=1)); fi
if has_livox_sdk; then ok "Livox-SDK2"; else missing "Livox-SDK2"; ((missing_count+=1)); fi
if has_cmake_package robin; then ok "ROBIN CMake package"; else missing "ROBIN CMake package"; ((missing_count+=1)); fi
if has_ugv_sdk; then ok "ugv_sdk package"; else missing "ugv_sdk package"; ((missing_count+=1)); fi

if has_command nvcc; then
  ok "CUDA compiler ($(nvcc --version | tail -1))"
else
  warn "CUDA was not found; 3d_bbs will be built in CPU-only mode"
fi

if ((CHECK_ONLY)); then
  if [[ -f "/opt/ros/$ROS_VERSION_NAME/setup.bash" ]] && has_command rosdep; then
    # shellcheck disable=SC1090
    set +u
    source "/opt/ros/$ROS_VERSION_NAME/setup.bash"
    set -u
    log "rosdep report (unresolved optional/legacy keys are intentionally skipped)"
    set +e
    rosdep check --from-paths "$SRC_DIR" --ignore-src --rosdistro "$ROS_VERSION_NAME" \
      --skip-keys="piper_moveit_config_v5 ament_python cmake_modules ugv_sdk"
    rosdep_status=$?
    set -e
    if ((rosdep_status != 0)); then
      ((missing_count+=1))
    fi
  fi
  warn "piper_moveit_config_v5 is a runtime-only package and must be supplied separately if its launch files are used"
  if ((missing_count)); then
    warn "$missing_count dependency item/group(s) are missing"
    exit 2
  fi
  ok "All manually managed dependency items are present"
  exit 0
fi

has_command sudo || ((EUID == 0)) || die "sudo is required to install system dependencies"
"${SUDO[@]}" -v

log "Installing base build tools"
"${SUDO[@]}" apt-get update
"${SUDO[@]}" apt-get install -y "${BASE_APT_PACKAGES[@]}"

if [[ ! -f "/opt/ros/$ROS_VERSION_NAME/setup.bash" ]]; then
  log "Installing ROS 2 $ROS_VERSION_NAME"
  "${SUDO[@]}" add-apt-repository -y universe
  "${SUDO[@]}" install -d -m 0755 /usr/share/keyrings
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key |
    "${SUDO[@]}" tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
  ros_arch="$(dpkg --print-architecture)"
  ros_codename="${UBUNTU_CODENAME:-jammy}"
  printf 'deb [arch=%s signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu %s main\n' \
    "$ros_arch" "$ros_codename" |
    "${SUDO[@]}" tee /etc/apt/sources.list.d/ros2.list >/dev/null
  "${SUDO[@]}" apt-get update
  "${SUDO[@]}" apt-get install -y "ros-${ROS_VERSION_NAME}-desktop" ros-dev-tools
fi

# shellcheck disable=SC1090
set +u
source "/opt/ros/$ROS_VERSION_NAME/setup.bash"
set -u

log "Initializing rosdep"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  "${SUDO[@]}" rosdep init
fi
rosdep update --rosdistro "$ROS_VERSION_NAME"

if ((INSTALL_UGV)) && ! has_ugv_sdk; then
  log "Downloading ugv_sdk"
  [[ ! -e "$SRC_DIR/ugv_sdk" ]] || die "$SRC_DIR/ugv_sdk exists but is not a valid ugv_sdk package"
  git clone --recursive --depth 1 --branch "$UGV_SDK_REF" "$UGV_SDK_REPOSITORY" "$SRC_DIR/ugv_sdk"
fi

log "Installing dependencies declared by package.xml"
# These keys are either workspace/external dependencies handled by this script,
# or legacy/runtime-only declarations with no Ubuntu Jammy rosdep rule.
ROSDEP_SKIP_KEYS="piper_moveit_config_v5 ament_python cmake_modules ugv_sdk"
rosdep install --from-paths "$SRC_DIR" --ignore-src -r -y \
  --rosdistro "$ROS_VERSION_NAME" --skip-keys="$ROSDEP_SKIP_KEYS"

readonly THIRD_PARTY_DIR="$WS_ROOT/.third_party_src"
mkdir -p "$THIRD_PARTY_DIR"

clone_dependency() {
  local repository="$1"
  local ref="$2"
  local destination="$3"
  if [[ -d "$destination/.git" ]]; then
    ok "Reusing source: $destination"
    return
  fi
  [[ ! -e "$destination" ]] || die "$destination exists but is not a Git checkout"
  git clone --recursive --depth 1 --branch "$ref" "$repository" "$destination"
}

if ((INSTALL_LIVOX)) && ! has_livox_sdk; then
  log "Building and installing Livox-SDK2"
  livox_source="$THIRD_PARTY_DIR/Livox-SDK2"
  clone_dependency "$LIVOX_SDK_REPOSITORY" "$LIVOX_SDK_REF" "$livox_source"
  cmake -S "$livox_source" -B "$livox_source/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON
  cmake --build "$livox_source/build" --parallel "$BUILD_JOBS"
  "${SUDO[@]}" cmake --install "$livox_source/build"
  "${SUDO[@]}" ldconfig
  has_livox_sdk || die "Livox-SDK2 installation completed but its headers/library cannot be found"
fi

if ((INSTALL_ROBIN)) && ! has_cmake_package robin; then
  log "Building and installing ROBIN"
  robin_source="$THIRD_PARTY_DIR/ROBIN"
  clone_dependency "$ROBIN_REPOSITORY" "$ROBIN_REF" "$robin_source"
  cmake -S "$robin_source" -B "$robin_source/build" \
    -DCMAKE_BUILD_TYPE=Release -DPMC_BUILD_SHARED=ON
  cmake --build "$robin_source/build" --parallel "$BUILD_JOBS"
  "${SUDO[@]}" cmake --install "$robin_source/build"
  "${SUDO[@]}" ldconfig
  has_cmake_package robin || die "ROBIN installation completed but its CMake package cannot be found"
fi

if ((SKIP_BUILD)); then
  ok "Dependency installation complete; workspace build was skipped"
  exit 0
fi

if ((CLEAN_BUILD)); then
  log "Cleaning this workspace's generated build directories"
  for generated_dir in "$WS_ROOT/build" "$WS_ROOT/install" "$WS_ROOT/log"; do
    [[ "$(dirname -- "$generated_dir")" == "$WS_ROOT" ]] || die "Refusing unsafe clean target: $generated_dir"
    if [[ -e "$generated_dir" ]]; then
      rm -rf -- "$generated_dir"
    fi
  done
fi

if [[ -f "$WS_ROOT/install/local_setup.bash" ]]; then
  # Preserve incremental builds and make already-built workspace packages visible.
  # shellcheck disable=SC1091
  set +u
  source "$WS_ROOT/install/local_setup.bash"
  set -u
fi

log "Building all workspace packages"
mkdir -p "$WS_ROOT/log"
build_stamp="$(date +%Y%m%d_%H%M%S)"
build_output="$WS_ROOT/log/setup_build_${build_stamp}.log"
cmake_args=(-DCMAKE_BUILD_TYPE=Release)
if ! has_command nvcc; then
  cmake_args+=(-DBUILD_CUDA=OFF)
fi

cd "$WS_ROOT"
set +e
colcon build --symlink-install --parallel-workers "$BUILD_JOBS" \
  --cmake-args "${cmake_args[@]}" 2>&1 | tee "$build_output"
build_status=${PIPESTATUS[0]}
set -e

if ((build_status != 0)); then
  printf '\n\033[31mBuild failed. Error summary:\033[0m\n' >&2
  grep -E -i '(^|[[:space:]])(error:|fatal:|failed|undefined reference|could not find)' "$build_output" |
    tail -80 >&2 || true
  die "See the complete log: $build_output"
fi

ok "Workspace build completed successfully"
printf '  Environment: source %q\n' "$WS_ROOT/install/setup.bash"
printf '  Build log:  %s\n' "$build_output"

warn "piper_moveit_config_v5 is only a runtime dependency and is not present in this repository."
warn "Install/provide that package separately before using launch files that reference it."
