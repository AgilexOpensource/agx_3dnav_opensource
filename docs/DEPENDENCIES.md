# 依赖说明

目标环境：Ubuntu 22.04 + ROS 2 Humble。除工具链和两个源码依赖外，其余依赖都由各包的 `package.xml` 声明，交给 rosdep 解析安装，见第 3 节。

## 1. 工具链

```bash
sudo apt update
sudo apt install -y build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep
```

## 2. 源码依赖（需另行安装到系统）

| 依赖 | 用途 | 安装方式 |
| --- | --- | --- |
| Livox-SDK2 | `livox_ros_driver2` | 源码 cmake 安装 |
| ROBIN / TBB | KISS-Matcher（随 `registration/KISS-Matcher` 提供源码） | `sudo apt install -y libtbb-dev` + 源码安装 `robin` |

```bash
# TBB（KISS-Matcher 依赖）
sudo apt install -y libtbb-dev

# Livox-SDK2（livox_ros_driver2 依赖，装到 /usr/local）
git clone https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2
cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/Livox-SDK2/build -j"$(nproc)"
sudo cmake --install /tmp/Livox-SDK2/build

# ROBIN（global_relocalization_kiss_matcher / KISS-Matcher 依赖，装到 /usr/local）
curl -sL -o /tmp/robin.tar.gz https://github.com/MIT-SPARK/ROBIN/archive/refs/tags/v.1.2.7.tar.gz
tar xzf /tmp/robin.tar.gz -C /tmp
cmake -S /tmp/ROBIN-v.1.2.7 -B /tmp/ROBIN-v.1.2.7/build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/ROBIN-v.1.2.7/build -j"$(nproc)"
sudo cmake --install /tmp/ROBIN-v.1.2.7/build

# 刷新共享库缓存，否则运行时找不到 /usr/local/lib 下的 libpmc.so、liblivox_lidar_sdk_shared.so
sudo ldconfig

# 装完清理临时源码与构建目录
rm -rf /tmp/Livox-SDK2 /tmp/ROBIN-v.1.2.7 /tmp/robin.tar.gz
```

## 3. rosdep

依赖清单来自各包的 `package.xml`。先加载 ROS 环境，否则 `ROS_DISTRO` 为空，所有 key 都会报 `Cannot locate rosdep definition`。

```bash
# 新系统/容器里首次使用需先初始化，已有 rosdep 缓存可跳过
sudo rosdep init && rosdep update

# 在本仓库根目录执行
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y
```

## 4. 构建

把本仓库放到 colcon 工作空间的 `src/` 下，在已 `source /opt/ros/humble/setup.bash` 的 shell 里，于工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

只重建导航链路所需的最小集合：

```bash
colcon build --symlink-install --packages-up-to agx_3dnav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

内存较小的机器可加 `--parallel-workers 2` 并设置 `MAKEFLAGS=-j6`。

## 5. 已知构建与运行风险

| 包 | 风险 | 处理 |
| --- | --- | --- |
| `global_relocalization_kiss_matcher` | 缺 `robin`/`TBB`/`GTSAM` 时 CMake 失败 | 按第 2 节安装 `robin` 与 `libtbb-dev`；`gtsam` 由第 3 节的 rosdep 装上 |
| `livox_ros_driver2` | 缺 Livox-SDK2 时失败 | 先装 SDK |
| `global_relocalization_kiss_matcher` | 能编译，但启动时 `global_kiss_matcher_relocalization_exec` 以 exit code -6 退出，报 `libpmc.so: cannot open shared object file` | 装完第 2 节的依赖后没有执行 `sudo ldconfig`，补执行后重启导航 |
