# Outdoor navigation service for Robonix

把 outdoorNav 的 **Nav2 执行与避障链**封装为 Robonix service，支持外部提供的整条参考路线，不重新实现道路业务规划。

导航引导点按不超过 0.5 米分段，规划按顺序经过窗口内各点。普通点被障碍覆盖时，可在 1 米内寻找已知空闲位置，并由避障规划器验证通路；无法到达时保留原有绕行处理。步态切换点、原地转向点和最终目标不允许按普通采样点跳过。

```text
业务层（网页、地点、道路权重） ── follow_reference ──► 此 service
外部点云、定位/速度、TF ──► 投影 → 动态代价图 → NavFn → DWB → 平滑 → 安全守卫
                                                               │
                                          指定速度输出 → 外部底盘桥
```

不自带地图场景、网页、RTK/IMU/雷达驱动，不使用山猫 `/ODOM`，不自动站起或切使用模式。明确标注的路线区段可以请求切换导航步态，由外部原语校验并转发。
默认速度输出是 **`/robonix/nomotion/outdoor_cmd_vel`**，初始未激活且 `motion_enabled=false`。
发速度指令前，按新鲜定位在有序路线上投影，持续核对目标步态和底盘反馈；过步态边界不必踩中某个点，进度也可后退。相交或近平行路段优先延续当前路段；突跳暂缓运动，待不同定位样本确认后，释放旧路径并按新位置重算，退回的入口需要重新对准。遥控或取消任务不会自动重启导航。
平地只拉直已规划成功的路径：直线须接近原路径，且整条车身扫过区域在新鲜代价地图上已知、无障碍，否则保留原折线。楼梯参考线、必须对准的转角和目标点不做跨段拉直。
大转角默认以转角前后各 0.8 米的方向辅助判断，角度达到 55° 时，在拐点 0.25 米内停车、原地对准下一段，方向误差不超过 10° 后继续；小转角和连续缓弯继续跟踪。对准没有最长时间限制，取消任务或定位异常时停止转动。进入楼梯前的大转角先保持平地步态完成转向，再请求楼梯步态并等待底盘确认。
导航的位置变换接收队列只保留最新消息，避免旧消息积压导致误报位置过期；停车与数据时效检查仍然保留。
停车默认容忍线速度 0.10 米/秒、角速度 0.06 弧度/秒，连续保持 1 秒。
数据异常停车后最多等待 15 秒恢复；步态切换先等待停稳和底盘就绪（最多 15 秒），首次发出请求后最多等待 5 秒确认。
停车确认失败后，只有重新确认控制器退出和机器狗停稳才恢复接收新任务，失败任务不会自动重启。
本轮完成隔离验证；真实上下楼梯和现场到点停车仍待验收。

## 仓库结构

- `package_manifest.yaml`、`package_manifest.jetson-native.yaml`：标准 service 包入口。
- 参考路线、状态、取消、停车和代价图使用 Robonix 的中央室外导航契约。生命周期使用共享 Driver。
- `config.spec`、`config/`：部署配置、原 DWB/NavFn 参数基线与部署条目示例。
- `outdoor_nav/atlas_bridge.py`：Atlas 依赖发现，Driver 生命周期，gRPC/MCP 能力。
- `outdoor_nav/runtime.py`、`executor.py`：唯一执行 owner、滚动窗口、停车确认和状态。
- `outdoor_nav/guard.py`：独立速度/扫描/定位看门狗，保留原链路的失效归零。
- `outdoor_nav/recorder.py`：执行期数据记录，独立线程写盘，见 [docs/RECORDING.md](docs/RECORDING.md)。
- `outdoor_nav/service.launch.py`：仅启动投影、执行器、守卫及 Nav2；不启动外部传感器与定位。
- `tests/`：冻结算法对照、参数/请求/生命周期、Scene/gRPC 接入和隔离 Nav2 楼梯测试。
- `docs/upstream-snapshot.json`：被提取源码的 SHA-256；`tests/upstream_executor.py.txt` 是只用于对比的冻结参照。

参考服务结构：[syswonder/service-navigation-rbnx](https://github.com/syswonder/service-navigation-rbnx)。不直接复制其室内静态地图依赖、控制器插件、停止脚本或传感器默认参数。

## 构建与 Robonix 部署

运行目标：Ubuntu 22.04 / ROS 2 Humble，原生 Jetson 或本地 x86 ROS 环境。
需要 Robonix CLI/API（含 codegen，代码生成器须支持包内 capabilities）、Nav2 planner/controller/velocity smoother/lifecycle manager、pointcloud_to_laserscan、NumPy、PyYAML、Pillow。

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

启动解释器需安装 `robonix-api` 与本包 `[robonix]` 可选依赖，固定 `mcp>=1.27,<2.0.dev0` 和 `fastmcp>=3,<4`，避免 SDK 的 v1 FastMCP 接口被 mcp 2.x 替换；可用 `OUTDOOR_SERVICE_PYTHON` 指定 ROS-compatible Python/venv。

构建只生成 gRPC/MCP bindings，**不生成 ROS IDL overlay**。将 `config/deployment.example.yaml` 条目复制到机器人部署仓库；将 `config/nav2_params.example.yml` 复制为部署侧 `config/outdoor_nav2.yaml` 并检查部署参数，再通过该部署 manifest 的 `rbnx build` / `rbnx boot` 启动。不要直接使用占位 provider 名称当作现成部署。

`start.sh` 只起 bridge；Driver INIT 才绑定依赖并起执行进程。外部反馈尚未就绪时不接受运动任务，activate 不能绕过健康门控。deactivate 与 stop 等待新鲜的速度反馈确认停车；服务停机只回收本实例进程组，不按通用 Nav2 进程名清理。

## 配置与外部依赖

`params_file` 相对部署 manifest 所在目录解析。`policy` 保留原现场执行策略，确认项默认关闭，不能为让启动通过而随意设为 true。

- `provider_ids.cloud`：提供 `robonix/primitive/lidar/lidar3d` 的前雷达。
- `provider_ids.localization`：独立定位 service，同一实例提供 `robonix/service/localization/odom` 和 `.../status`；不将定位数据冒充底盘原语。`provider_ids.odom` 仍可单独指定 odom 角色。
- `topic_remap`：显式话题绑定覆盖 Atlas；显式值覆盖 Atlas；未显式绑定的定位状态与 Odometry 来自所选 localization service。
- `tf` / `tf_static`：已有 `map→odom→base_link` 动态树和传感器静态外参，服务不另造一套。
- `global_grid`：`origin: [x,y]`、米制 `width/height`、`resolution`；只决定传感器地图范围，不是静态通行先验。
- `velocity_output_topic`：默认为非运动 sink；接真实底盘属于后续部署步骤。

### 定位就绪 JSON

当前兼容原 `/outdoor/localization`（ROS `std_msgs/String`）消息结构：

```json
{"ready": true, "grade": "fixed", "ownership_conflict": false,
 "extrinsics": {"ready": true}, "heading": {"ready": true}}
```

消息必须持续新鲜，不能仅靠一帧 `ready=true`。完整定位数据可额外带 `heading` 细节、`feedback`。
`require_chassis_ready=true` 时还要求外部 chassis JSON 有新鲜的 `ready=true`。里程反馈和 TF、雷达也分别检查新鲜度。

## 能力调用

平地临时途经点会先尝试附近空闲位置。规划仍失败时，若新鲜雷达回波与障碍地图
确认原点位被占用，则尝试后一个途经点（保持约 6 米规划范围），允许绕开被占用的拐点。
后续避障路径规划成功才记录跳过；未知区域、过期地图和最终目的地不会按此规则跳过。

`robonix/service/navigation_outdoor/follow_reference` 的 `request_json`：

```json
{
  "frame_id": "map",
  "reference_path": [{"x":0,"y":0},{"x":0,"y":10},{"x":10,"y":10}],
  "goal": {"x":10,"y":10},
  "request_id": "0123456789abcdef0123456789abcdef",
  "arrival_tolerance_m": 3.0,
  "localization_grade": "fixed"
}
```

只接受有限坐标、长度不超过 4096 的参考折线和与末点完全相同的目标。不能将参考路线写进 Nav2 障碍图。重试复用相同请求 ID；不同内容复用 ID 拒绝。新任务取消旧任务并等待释放/停车，不能争抢速度出口。

- `status(run_id)`：空 ID 查服务与当前执行；非空 ID 查对应执行。`succeeded` 才是确认到达并停车。
- `cancel(run_id)`：接受取消不代表已停稳，需要继续查终态。
- `stop()`：停用并等待确认停车，恢复需要 Driver activate。
- `costmap`：ROS2 全局传感器 OccupancyGrid，transient_local QoS；局部地图和执行路径也由执行节点发布。

### 斜坡高度门限与楼梯避障

雷达点的高度门限按离地高度计算。2026-10-30 室外实测（站立、三帧）地面在 `base_link` 下 z≈−0.42 米，即雷达离地约 0.42 米；`lidar_height_m`（默认 0.42）就是这个测值。配置的 `cloud_min_height_near_m`（默认 0.2 米）、`cloud_min_height_far_m`（默认 0.5 米）、`cloud_max_height_m`（默认 0.7 米）都是“离地高度”，过滤节点先按 TF 把点变换到 `base_link`，再减去雷达高度换算成 z 门限（例如离地 0.2 米＝`base_link` 的 −0.22 米）。

近端 0.2 米按水平距离线性增加，到 `cloud_height_ramp_m`（默认 8 米）达到 0.5 米。这样近处仍能发现低障碍，远处上坡的路面不会因为抬高而被当成障碍。原来的 `cloud_min_height_m` 只为兼容旧配置保留，已不参与投影；它当年的 −0.3～0.3 正对应离地约 0.12～0.72 米。

过滤在投影成 LaserScan 之前完成，`cloud_height_filter` 只保留高于当前距离门限、且不超过 `cloud_max_height_m` 的点。上限默认保持现场用的 0.7 米；若配置的上限低于“远端门限＋0.2 米”，过滤节点会把远端有效上限抬到该值并打印警告，避免远处真实障碍被整体删掉。

`stairs_disable_obstacle_layer`（默认开启）在楼梯步态被请求（距区段 1 米、已开始重试或已确认）后，只停止把雷达扫描送入 Nav2 障碍层，并调用 Nav2 自己的清除服务清掉已有标记；雷达话题本身仍是原样的真实扫描，看门狗和其他订阅者不受影响，不伪造传感器数据。离开楼梯步态后恢复送入障碍层。看门狗始终读真实扫描，雷达掉线仍会停车。该行为只改变障碍判定，定位/底盘/速度守卫不变；上下楼梯的实机效果未验收。

### 已标注路线的步态切换

可选字段 `map_id`、`version`、`origin_wgs84` 必须一起提供；`intervals` 只能描述同一条 `reference_path` 的累计二维路程，按本次行进方向排序，不能复用另一条规划线的下标。每段至少有 `start_m/end_m/gait/gait_code`，支持 flat、stairs、unknown，实际反馈原码与标签必须一致。原始手动码 0x1001/0x1003 分别映射为导航目标 0x3002/0x3003。

执行端校验路线原点与实时定位状态一致，当前只支持零 map 平移、零天线杆臂的迁移配置。地图内容版本随任务绑定并参与重复请求校验；Scene 仍须对照建图服务核实版本，不能把调用方自报的哈希当成源端验证。

启用配置 `gait_switching_enabled: true` 后，输出从所选 `provider_ids.chassis` 的 `robonix/primitive/chassis/gait_in` 发现；也可显式设置 `gait_output_topic`。默认关闭，默认输出为非运动 sink。底盘原语还必须显式启用步态出口；否则带区段的新任务拒绝。

楼梯区段前 1 米请求楼梯步态，离开后 1 米请求平地步态；邻近的扩展区间重叠时合并，避免在短缝隙反复切换。沿原参考折线有序跟踪进度，不用全局最近道路猜路段；反向行走必须使用已按方向重排的区段。

切换时先阻断速度输出，等待新鲜实测线速度、角速度低于停车阈值并持续 `stop_hold_s`，再每秒请求一次步态。只有新鲜 `/MOTION_INFO` 确认目标码后才继续；默认 `policy.gait_switch_timeout_s=10` 秒失败退出并停车。Scene 显示等待原因和任务失败原因。未知步态区段拒绝执行。

所有楼梯区段及上述缓冲使用 `StairsFollowPath` 沿参考线跟踪，暂停局部碰撞检查及 NavFn 绕行；平地切回原 DWB 和避障。需要安装 `nav2_regulated_pure_pursuit_controller`。保留急停、底盘状态、传感器新鲜度、定位断流及停车确认。默认到点容差仍为 3 米。

只请求 gait，不调用 posture、站起或使用模式切换。外部姿态指令改变步态时会停车重新确认。1 米缓冲不保证覆盖定位误差；本轮未验证真实上下楼梯。隔离真实 Nav2 测试入口：`tests/stairs_smoke.py`（仅域 188，虚拟传感器及命令出口）。

## Scene 接入

Scene 使用本包的 `outdoor_nav.scene.SceneNavigation`，只接收当前建图服务的参考路线，不读取旧 bundle、地点文件或旧网页。部署由机器人仓库的 `outdoor/` 提供，地图与原始记录始终由建图服务保存。

导航请求记录最多保留 1024 个，每个最多 2 MiB；达到上限时拒绝新请求并提示归档，不静默删除幂等重试记录。旧网页地图/规划/障碍注入入口已从导航进程移除。

## 测试

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=. python3 -m pytest -q
```

独立回归不需要原工程或校园资源。`tests/test_scene.py` 与 `test_scene_wire.py` 验证新地图身份、步态区段、幂等重试和真实 gRPC；`tests/stairs_smoke.py` 在隔离域 188 使用真实 Nav2 和虚拟传感器验证空地图启动、步态确认、楼梯避障暂停/恢复及超时停车。历史算法冻结快照仅用于回归来源对照，不在运行路径中。

## 惯导连续定位

定位状态 grade 支持 inertial：只允许已接收的任务在 ready=true 时继续，不允许新任务或
通过请求中的 fixed 字段绕过检查；已有请求 ID 重试和取消保持可用。
RTK 恢复的 recovery_id 变化触发停车、释放旧控制目标、重新规划；纯惯导到点停车等待
RTK 确认，等待上限沿用 navigation_recovery_timeout_s。定位误差超限和传感器断流仍会停车。
状态透传 fusion，并提供 new_task_ready；惯性速度为估计值，不是独立停车传感器。


定位消息、机器人位姿和 Nav2 各层坐标变换默认允许 3 秒数据龄期，分别由
`localization_timeout_s`、`pose_timeout_s`、`transform_tolerance_s` 控制。
规划请求使用独立实际计时，等待数据恢复不占用请求的 10 秒预算；恢复仍受恢复等待上限控制。
前端路线提供道路途经点，NavFn 根据障碍地图求可行路径，DWB 按路径计算实时速度。
中间途经点规划失败且近期雷达回波和占用格共同确认其在障碍中时，可以尝试下一点；
只有后续避障路径规划成功才记为跳过，最终目的地不会跳过。


Scene 通过 `navigation_http_url` 转发 `/api/costmaps/{global|local}`，保留全局紫色、局部青色的已有配色。快照在其自身坐标系下提供机器人和执行路径；坐标变换超过 3 秒时隐藏对应叠加。
定位状态的 `imu_stream` 原样传递，定位消息过期后置空；这些展示不增加停车条件。
