# 从 Autoware 录制路线生成导航文本

在仓库根目录依次运行两个工具。第一步从 bag 读取任务路线，在地图副本中标出可能的左转和右转。第二步结合该地图、路线和车辆里程计，为每帧定位输出一条英文导航指令。两步都离线读取 MCAP，可以直接在现有 Autoware Jazzy devcontainer 中运行。

## 准备环境

```bash
cd /home/aw/autoware
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/third_party/alpamayo-autoware/src/alpamayo_ros${PYTHONPATH:+:$PYTHONPATH}"
```

需要 Jazzy 的 Lanelet2 Python 绑定、`rosbag2_py` 和 MCAP 存储插件，以及 NumPy、PyYAML、已编译的 `autoware_planning_msgs` 和 `third_party/alpamayo-autoware` 子模块。若刚检出仓库，先运行 `git submodule update --init third_party/alpamayo-autoware`。如果工作区尚未编译路线消息包，先在加载 Jazzy 环境后运行 `colcon build --base-paths src --packages-up-to autoware_planning_msgs --symlink-install`，再加载 `install/setup.bash`。上面的 `PYTHONPATH` 让移动到 `tools/navigation_text_gen/` 的脚本能找到仓库根目录下的 `alpamayo_ros` 包。

| 输入 | 用途 |
| --- | --- |
| `data/bags/autowareRecord1` | 包含 `metadata.yaml` 和 MCAP 文件的录制目录 |
| `data/campus_ost/lanelet2_map.osm` | 含车道中心线几何所需的边界和 relation ID；ID 应与录制路线一致 |
| 地图同目录的 `map_projector_info.yaml` | 两个工具都使用其中的 LocalCartesian 原点 |
| `/planning/mission_planning/route` | `autoware_planning_msgs/msg/LaneletRoute`，按顺序提供首选 lanelet ID |
| `/localization/kinematic_state` | `nav_msgs/msg/Odometry`，第二步用其在 `map` 坐标系的位置计算剩余距离 |

## 1. 给录制路线标注候选转向

```bash
/usr/bin/python3 tools/navigation_text_gen/annotate_route_turns.py \
  --bag data/bags/autowareRecord1 \
  --map data/campus_ost/lanelet2_map.osm \
  --output data/campus_ost/lanelet2_map.route-candidates.osm
```

脚本读取所有任务路线消息，对其中出现过的首选 lanelet 进行标注。它用整图车道检查入口分支或出口汇合（同向中心线起点或终点相距小于 0.5 米），再按行驶方向比较车道首尾航向。角度绝对值在 35° 到 135° 之间时，正角写入 `turn_direction=left`，负角写入 `right`。同一条路线中相连的两个 lanelet 若各自向同一方向转了至少 15°、均低于 35°，且具备分支或汇合证据，则检查两段合起来的航向变化。符合转向阈值时，在第一段标记一次。已有转向标签优先。这是几何候选，普通弯道、复合路口仍需结合地图判断。

省略 `--output` 时，脚本在输入地图旁生成 `*.route-candidates.osm`。重复运行会替换该输出文件；有人工修改时，请另存审核版。若将输出放在其他目录，第二步需要该目录也有同一份 `map_projector_info.yaml`。

`autowareRecord1` 的任务路线包含 13 个不同的首选 lanelet。以下是路线上的五个转向标注。

| lanelet ID | 候选方向 |
| --- | --- |
| -1979666 | left |
| -1979671 | left |
| -1979590 | right |
| -1979701 | left |
| -1979698 | left |

## 2. 从候选地图生成逐帧 CSV

```bash
/usr/bin/python3 tools/navigation_text_gen/generate_nav_text.py \
  --bag data/bags/autowareRecord1 \
  --map data/campus_ost/lanelet2_map.route-candidates.osm \
  > data/navigation_text.csv.tmp && \
  mv data/navigation_text.csv.tmp data/navigation_text.csv
```

两步都应显式传入 `--bag` 和 `--map`，以使用仓库 `data/` 下的文件。第二步使用第一步生成或已审核的地图。本例的原始地图没有转向标签，直接使用它会得到全直行结果。临时文件确保脚本成功退出后才替换目标 CSV。

脚本将车辆位置投影到当前任务路线的中心线线段，以沿路线累计的距离计算到转向段入口的剩余米数。进入转向段前输出例如 `Turn right in 3m`，进入后输出 `Turn right`，后续路线没有已标注的转向时输出 `Continue straight`。每条有效路线生效后的里程计消息对应一行，同一文本可连续出现。

| CSV 列 | 含义 |
| --- | --- |
| `bag_time_ns` | bag 存储该里程计消息的时间，单位为纳秒 |
| `odom_stamp_ns` | 里程计消息头中的时间，单位为纳秒 |
| `navigation_text` | 当前车辆位置对应的英文导航文本 |

```bash
head -n 4 data/navigation_text.csv
wc -l data/navigation_text.csv
```

`autowareRecord1` 的任务路线消息之后有 18,436 条里程计消息。生成的 CSV 预期有 18,437 行，含一行表头。

另有 [annotate_map_turns.py](annotate_map_turns.py) 可用于扫描整图并输出逐车道审核表。本流程的第一步使用 [annotate_route_turns.py](annotate_route_turns.py)，只为录制路线添加候选转向。
