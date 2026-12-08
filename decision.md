# decision.md — 关键工程决策

> 只记「改变了实现方向」的决策。每条都要有当时的理由，避免后人重复讨论。
> 历史回执按其日期和传感器版本理解，不能推翻 README 当前门槛或 plan 顶部 FAIL。
>
> 检索导航：D1–D8 场地/地图/接口基线；D9–D26 初期联调与仓级门禁；
> D27–D30 命名空间、装配及下位机；D31 旧点云快照时序；D32 当前 Livox
> 角度图案（不含物理帧内扫掠）；D34–D38 A15 物理真值与在线失败证据；
> D39 文档职责和追溯。D 编号是历史索引，并非执行顺序。

## D1 仿真器口径：Ignition Gazebo Fortress（gz-sim 6），不是 Harmonic

- 参考的 SMBU 系仿真仓（`rmu_gazebo_simulator`）就是 **Humble + Fortress + `gz_version: 6`**，
  上游现成的世界插件组合、`ros_gz_bridge` 话题映射可直接照抄。
- 容器环境实测：`osrf/ros:humble-desktop-full` 自带 ignition-gazebo 6.18、`ros_gz_bridge`、
  `ros_gz_sim`，**无需自建镜像**即可起仿真。
- guodong 迁移包声明的是 Jazzy + Harmonic，**本仓只取它的资产**（网格/地图/复核参数），
  世界文件按 Fortress 重写（插件名前缀 `ignition-gazebo-*`，SDF 1.9 在 sdformat12 下可加载，
  已实测）。
- 代价：Fortress 的 `gpu_lidar` 需要显式加载 `ignition-gazebo-sensors-system`（带 `ogre2`），
  否则**静默不发数据**；世界必须自带 `<light>` 与地面，镜像里没有 `model://sun`。

## D2 官方 STEP 不入库

`source_cad/RMUL2027_3V3_V1.0.0.stp`（1.99 MB）版权归 RoboMaster 官方、仅用于几何审计，
体积也不适合进仓。只保留由它派生的**分件 DAE** 与复核参数（`maps/rmul_2027/*.json`），
获取方式写进 `THIRD_PARTY_NOTICES.md`。

## D3 先验点云由网格自行采样，不用上游网盘 PCD

`pb2025_sentry_nav` 的先验 PCD 不在 git（网盘分发），且是别的赛季场地。本仓改为
`make_pcd.py` 从同包网格表面采样：

- 只用顶点会得到 **166 点**（每个分件 36 个顶点 = 12 个三角形），GICP 完全不够用
  → 必须做**三角面内格点采样**；
- 采样间距 **0.08 m**：5 cm 时 260898 点 / 3.1 MB 过于臃肿，8 cm 得 102433 点 / 1.2 MB，
  且在 2.5 cm 栅格上仍能覆盖围挡全表面；
- 输出为**定长头 + binary** PCD，字段按字典序排列，保证同输入逐字节同哈希（sha256 可复现）。

## D4 A5 的 IoU 判定口径

两条数据链必须互相独立，断言才不是自证：占据图取官方 PGM，点云由网格采样。

- **点云占据**：栅格内存在 `z > 0.02 m` 的点。2 cm 是底盘可通行分界（中央控制区 10 mm、
  补给垫 3 mm 可通行；围挡 420 mm、高地 200 mm、工作台 403 mm、隧道顶 270 mm 记占据）。
- **比较范围**：外场矩形 `(-0.3, -0.3) – (12.3, 8.3)`（内场 12×8 + 0.3 m 围挡）。官方 PGM
  把场外 0.1 m 余量也标成占据，点云不含该区域，不排除会系统性拉低约 12% IoU。
- **表面膨胀**：点投影按采样半径 `spacing/2 = 0.04 m` 膨胀，否则 0.3 m 厚围挡上只留 7 行点，
  IoU 会掉到 0.22（首轮实测）。
- 结果：**IoU 0.9331 / 召回 0.9777 / 精确 0.9534**，门槛 0.90。

## D5 manifest 与栅格/PCD 同目录

`diesel_localization` 的地图加载按 `manifest 目录 / 字段值` 定位文件，`pcd_file` / `grid_file`
必须是相对路径且不含 `..`。因此地图目录固定为 `map/rmul_2027/`，`make_manifest.py` 只负责
读 nav2 yaml 的 `image/resolution/origin`、读 PGM 尺寸、算两个 sha256，**不猜、不手填**。

## D6 只交付一个 canonical 世界

迁移包提供 `rmul_2027.sdf` / `_preview` / `_native` / `_native_preview` 四个变体。调试变体
（内联模型、preview 机器人）不入库：世界只有一份，差异靠 launch 参数与 `visual_quality`
表达，避免四份世界各自漂移。

## D7 本仓层级为 META

仿真属于工具链，不在算法六层里。`.diesel-layer` 声明 `layer: META`、`depends_on_layers: []`，
与 `diesel_ws` 一致；它**运行时**依赖 `diesel_localization` 的可执行文件，但不链接其代码，
因此不构成层级依赖。

## D8 点云与 IMU 的仿真口径

- **线数与视场**：`<vertical><samples>32</samples>-0.12217304764…0.90757121104</vertical>`
  （-7°…+52°）、`<horizontal><samples>1875</samples>±π</horizontal>`，取自
  `pb2025_robot_description` 的 `resource/models/mid360/model.sdf.xmacro`（上游 pin 注解见
  `THIRD_PARTY_NOTICES.md`）。Fortress 的 `gpu_lidar` 支持 32 线，实测 `height=32`、
  `width=1875`、`point_step=32`，字段 `x/y/z/intensity(FLOAT32)/ring(UINT16)`。
- **nominal 10 Hz 而非 20 Hz**：Livox MID-360 默认出点率 10 Hz；`update_rate=20` 只会让渲染
  线程更吃力而不增加信息量。软件渲染（`LIBGL_ALWAYS_SOFTWARE=1`）下实测 6.8–7.2 Hz，
  与 RTF ≈ 0.7 一致；GPU 直通环境应达 10 Hz。因此 A1 的门槛按 normal 10 Hz 写，
  CI 只保证 ≥ 6.5 Hz。
- **IMU 必须靠 `imu-system`**：世界只加载 `sensors-system` 时 `gpu_lidar` 正常、`imu` 话题
  却根本不出现（连 `ign topic -l` 都查不到，`ros_gz_bridge` 也不报错——它按需懒订阅）。
  世界必须同时加载 `ignition-gazebo-imu-system`。`test_field_assets.py` 已把这条写成断言。
- **机器人本体不建轮系**：用 `ignition-gazebo-velocity-control` 平面速度控制，Nav2 直接给
  `/cmd_vel`；真实底盘的运动学差异不在「点云→定位→寻路」这条链路的验证范围内。

## D9 I6 暂停：上游 point_lio 在本仿真里收不到数据

**现象**：`point_lio` 进程存活、`ros2 topic info` 显示它订阅了 `/velodyne_points`（BEST_EFFORT）
与 `/livox/imu`、也是 `/aft_mapped_to_init` 的发布者，但插桩后 `sync_packages`
一秒不停打印 `lidar_buf=0 imu_deque=0 imu_en=1 last_imu=-1.000`——**两个回调从未被调用**，
`/aft_mapped_to_init` 一帧都没有，`diesel_localization` 因此 `pose_valid=false`、A2 无从取证。
同一时刻同一个容器里，`diesel_localization` 的 `map_server_node` 能正常加载地图、
python 探针能收到同两条话题的数据。

**已排除**（每条都实测过，回执见 `local/evidence-sim/i6-point-lio-blocker.txt`）：
- 节点名未 remap → 直接 segfault：`ros2 run point_lio pointlio_mapping` 时 YAML 的
  `point_lio:` 段不生效，`prior_pcd.enable` 回默认真值、`prior_pcd_map_path` 为空字符串，
  加载空路径崩溃。**跑 point_lio 必须 `-r __node:=point_lio`**（或走 launch）。
- 参数未生效：`ros2 param get` 逐项确认 `common.lid_topic=velodyne_points`、
  `common.imu_topic=livox/imu`、`preprocess.lidar_type=2`、`use_sim_time=True`、
  `prior_pcd.enable=False`。
- 点云里的 `inf`：仿真顶棚开放，约 79% 回波是 ±inf；用一个只保留有限点的调试节点过滤后
  再喂给它，**仍然没有回调**。
- 执行器：把 `executor.spin_some()` 换成 `rclcpp::spin_some(nh)` 报
  `Node '/point_lio' has already been added to an executor`（证明节点确实在 executor 里），
  换成「专用线程 `executor.spin()`」也仍然是零回调。

**三条备选路线**（下一步从这里挑一条，不在本次范围内）：
1. 继续查上游（可能是 RMW 事件队列 / `spin_some` 在 Humble 多线程 executor 上的行为，
   或需要打成 component 交给容器 spin）。
2. 换里程计源：`rmoss_gz_base` 或 `ignition-gazebo-odometry-publisher-system` 出 odom。
   代价是 A2 退化成「真值输入 + GICP 微调」，验收力度变弱。
3. 路线 2 + 一个几十行的漂移注入节点，让 GICP 真的需要纠偏，A2 仍有效。

**本次决定**：先停在这里，把 I1–I5 交付干净（资产 / PCD / manifest / 机器人 / 桥 / 点云时序），
I6–I8 留待下一轮；`localization_sim.launch.py` 与 `point_lio_sim.yaml` 保留在树里，
它们是下一个接手者直接可用的起点。

## D10 摆位必须用 MODE_GEOMETRIC

`diesel_localization` 的 `/localization/relocalize` 服务有两个模式：`MODE_GEOMETRIC=0`、
`MODE_PLACE=1`。本仓 `scripts/set_initial_pose.py` 必须用 **MODE_GEOMETRIC**：用 MODE_PLACE
会被拒（`place 后端默认关闭（D10）；请使用 MODE_GEOMETRIC 给定初值`），仿真里没有 place 后端。
服务名是**绝对名** `/localization/relocalize`（不是 `/diesel_localization/relocalize`）。

## D11 `ign_sim_pointcloud_tool` 的 `ang_bottom` 必须传正数（下沿角绝对值）

**现象**：I6 卡在「`/velodyne_points` 有数据、`point_lio` 回调也不报错，但
`lidar_buffer` 恒空」。插桩显示回调其实每秒 8 次正常进入（`lidar_cbk #421`），
`imu_deque` 只进不出，`/velodyne_points` 有 50015 点却**全部是 `inf`**，
`velodyne_handler` 出来 `pl_surf=0`，于是 `sync_packages` 永远凑不齐一帧。

**根因**：上游 `pb2025_sentry_nav/ign_sim_pointcloud_tool/src/point_cloud_converter.cpp`
用 `row_id = int((vertical_angle + ang_bottom_) / ang_res_y_)` 反算线号，`ang_bottom_` 的语义是
**下沿角的绝对值**——上游默认 `declare_parameter<float>("ang_bottom", 7.0)`，
`pb2025_nav_bringup/config/simulation/nav2_params.yaml` 也传 `7.0`。本仓原先传 `-7.0`，
算成 `row_id = (v - 7)/1.903`：真实回波（-7°…+52°）全被判 `continue` 丢掉，只剩
`atan2(inf, inf) = +45°` 那些点恰好落在 `row_id=19`，输出就变成「50015 个 `inf` 点」。

**决定**：`localization_sim.launch.py` 里用常量 `ANG_BOTTOM = "7.0"` 并就地注释语义，
不再允许传负值；`ANG_RES_Y` 保持 `1.903225806451613`（与 32 线、竖直视场 59° 的换算一致）。

**回执**：修后 `/velodyne_points` 恢复 `width=60000`，插桩 `velo_out pl_surf=1249`，
`/aft_mapped_to_init` 7.3 Hz。

## D12 `point_lio` 必须等 Gazebo 沉降结束再启动

**现象**：D11 修好后里程计能出，但**一启动就发散**——静止机器人在 40 s 时
`/aft_mapped_to_init` 已经跑到 `x=310 m / z=-1201 m`，53 s 到 `x=-759 m / z=-6506 m`，
70 s 量级到了 12 km；`diesel_localization` 用它做先验运动的 guess，ICP 直接 0 对应
（插桩 `guess_t=(152449, 344122, -3070468)`），看起来像「配准坏了」，其实是先验炸了。

**定位**：把同一份仿真**热着**（Gazebo 已经在跑）只重启 `point_lio`，`use_imu_as_input`
取 `true` / `false` 都稳定在毫米级漂移 ⇒ 与 `use_imu_as_input` 无关。差别只在
**`point_lio` 是否在 Gazebo 刚起、机器人还在落地的那几秒里启动**：它会在 `IMU_init`
用最初若干帧 `mean_acc` 定重力方向（`IMU_Processing.cpp` 的 `Set_init` / `IMU_init`），
沉降期的瞬时加速度把重力对齐带偏，之后积分再也不会回到正确姿态。

**决定**：`localization_sim.launch.py` 用 `TimerAction` 把 `point_lio` 延后启动，
新增 `DeclareLaunchArgument("point_lio_delay", default_value="4.0")`；仿真侧不 fork、
不打补丁上游 `point_lio`，`config/point_lio_sim.yaml` 保持上游默认值
（`use_imu_as_input: False`）。

**回执**：默认参数干净重启，52/64/76 s 时 `/aft_mapped_to_init` 为
`(-0.0011, 0.0007, 0.0005)` / `(-0.0016, 0.0005, 0.0007)` / `(-0.0022, 0.0001, 0.0004)`。

## D13 仿真侧健康时限：`odom 2.0 s` / `lidar 2.5 s` / `lost 5.0 s`

**现象**：里程计与配准都正常（插桩 `inlier=1.000 resid=0.0943 conv=1 iters=7`，
`probe_found=1688/1688`），`/localization/state` 却一直 `pose_valid=false`，
`age_sec` 只增不减。

**根因**：`diesel_localization` 的健康判定默认阈值是
`odom_timeout_sec 0.5` / `lidar_timeout_sec 0.2` / `lost_timeout_sec 1.0`，
而 **LOST 是粘滞状态，只能靠 Relocalize 恢复**。本仿真里两个量都贴着阈值：
- 里程计消息戳取 `lidar_beg_time`，比 `/clock` 落后约 0.17 s，`now-last_odom` 常态顶到 0.47 s，
  发布间隔最大 0.32 s；
- 软件渲染的点云在宿主机 12 核被占满时只有 4 Hz，帧间隔 p50 0.20 s、p95 0.60 s、
  p99 1.01 s、最长 1.60 s（`/tmp/gap.py` 45 s 采样：`over0.5=21`、`over1.0=2`）。

于是一次正常抖动就喂进一个「断流」样本，累计过 `lost_timeout_sec` 后永久 LOST。

**决定**：只在本仓 launch 的 `localization_params` 里放宽为
`odom_timeout_sec: 2.0`、`lidar_timeout_sec: 2.5`、`lost_timeout_sec: 5.0`，并声明这是
**仿真侧容差、不是定位算法指标**——真机口径由 `diesel_localization` 自己定，本仓不改它的算法。
配套把 `initial_pose_delay` 默认从 12 s 收到 6 s（`point_lio` 已在 4 s 起，摆位不必再等 12 s）。

**回执**：默认参数 95 s 采样 4737 条状态 ⇒ `{INITIALIZING: 314, OK: 4423}`，
**0 条 DEGRADED、0 条 LOST**；首次 OK 出现在仿真 3.78 s，位姿 `(6.0606, 4.0425)`，
与真值 `/sim/pose_info` `(6.0, 4.0, 0.011)` 的水平误差 0.083 m，`yaw=0.012°`。
A2 的三条判据（10 s 内 OK、位置 < 0.30 m、朝向 < 5°）全部满足。

> **D9 更正**：D9 里「point_lio 的两个回调从未被调用」是**误判**——插桩证明
> `lidar_cbk` 每秒 8 次、`imu_cbk` 每秒约 195 次都在正常进入，真正断在
> `ign_sim_pointcloud_tool` 的 `ang_bottom` 符号（D11）。D9 的路线 1（继续查上游）
> 已在本轮闭环，**不需要**降级到路线 2/3 的真值 odom。

## D14 仓级规范文件与 CI 门禁：把组织约束变成可执行断言

**背景**：`foray_docs/repository_structure.md` §10 要求每个仓含
`CODEOWNERS` 与 `.github/workflows/ci.yml`，§6.4/§6.5/§6.6/§7.3 给了具体口径。
本仓 2026-10 新建时只带了 AGENTS.md 与 `.diesel-layer`，缺这两个文件——同一份 AGENTS.md
（md5 `b4f2d108…`）在 interfaces/localization/navigation/sim 四个仓里逐字相同，
但只有本仓没有任何门禁去执行它，等于规矩只写在墙上。

**决定**：

1. `CODEOWNERS` 放仓根（§7.3 明确组织 `.github` 里那份不生效），正文与兄弟仓一致
   `* @ZQU-Foray/算法组`；owner 角色先记「集成」，因 §2 的 10 仓表尚未收录本仓
   （收录另走 `foray_docs` 的 PR）。
2. `.clang-format` 直接取 interfaces/platform 的 canonical 文件
   （md5 `631c338f79fd5d3fb2cd729a9576fdd2`）——本仓当前无 C/C++，但 tree.md 已声明它存在，
   且 2 空格回退是 clang-format 的默认陷阱，先放好过等有代码了再补。
3. `pyproject.toml` 只声明 `[tool.ruff] target-version = "py310"`，与 humble 的 Python 对齐。
4. `.github/workflows/ci.yml` 从组织模板裁剪为 7 个作业：`dir-layout` · `file-hygiene` ·
   `doc-sync` · `layer-check` · `lint-python` · `lint-c`（无 C/C++ 时自动跳过） · `build-ros2`。
   门禁实现放 `scripts/ci/`，只用标准库，本地与 CI 跑同一份代码。

**刻意不引入的三个作业**（照抄他仓会让它们恒跳过，形成「假绿灯」）：

- `param-contract`：本仓不发布 msg/srv/action，参数清单在 README §4；
- `contract-lock`：同上，没有接口契约面；
- `gate-selftest`：门禁自检需要注入缺陷的沙箱，本仓先立门禁，自检留作 D15 的欠账。

**代价（一次性）**：现有 14 个 `.py` 按 black 重排、ruff 修 27 项（其中 5 项手工：
`dll` 未用变量改 `_dll_handle`、`subprocess.run` 补 `check=False`、顶层兜底 `except Exception`
加 `noqa: BLE001` 并注明理由、`dict()` 改字面量、`int(round(x))` 去多余 `int()`）；
5 个 CAD/STEP 导出 JSON、`model.config`、两个 SDF 的行尾由 CRLF 统一为 LF，两个 SDF 补末尾换行。
素材只动行尾与末尾换行：JSON 逐个 `json.loads`、XML 逐个 `minidom.parse` 复验通过。

**回执**：`ruff check .` → `All checks passed!`；`black --check .` → `17 files would be left unchanged`；
`python3 scripts/ci/check_style.py` → 通过；`check_tree_doc.py` → 「91 个文件、30 个目录与仓库双向一致」；
`check_layer.py` → 「layer=META，depends_on_layers=[]」。

## D15 CI 不跑整链仿真；门禁自检留作欠账

**决定**：`build-ros2` 作业只做 `colcon build` + `ros2 pkg executables` + `launch --show-args` +
`colcon test`，**不在 GitHub runner 上起 Gazebo**。

**理由**：
- 本仓两个包都是 `project(... NONE)` 的纯资源/装配包，构建期不需要上游运行时；
  `point_lio` / `ign_sim_pointcloud_tool` / `diesel_localization_ros` 等都是 `exec_depend`，
  rosdep 用 `-r` 跳过即可。
- 整链验收（A0–A7）依赖软件渲染的 Gazebo，帧率随宿主机负载在 4–7 Hz 之间漂
  （见 D13 的实测），在共享 runner 上既不稳也不快；它已经由 `docker/` 镜像 + 本地容器回归覆盖。
- 镜像构建要拉 `pb2025_sentry_nav` 与 Livox-SDK2，耗时远超 CI 合理预算。

**欠账**：`gate-selftest`（向仓库注入已知缺陷，证明每道门禁真的会红）尚未做。
localization 的 D15/D18 已经证明「恒跳过的门禁」是本组织最真实的失败模式，
本仓下一轮补上，届时同步更新 `decision.md` 与 ci.yml 的作业集合。

**实证（A2 整链门对宿主状态敏感）**：把 A2 判据固化成门脚本（清理 → 起 launch → 70 s 采样 → 判据）
之后，2026-10-30 连跑两次出现过一次误判：第二次输出
`samples=3451 first_ok_delay=5.01 s max_xy_err=2.261 max_yaw=4.220 last_state=3 lost=True -> FAIL`。
诊断：上一轮 launch 的 `ign_sim_pointcloud_tool` 进程没被清掉，容器内同时有两个实例在转点云，
叠加宿主 `loadavg 14.6`（12 核）⇒ 帧率塌陷触发 LOST。`docker restart` 清空后同一套用例
`8 passed`。所以**整链门只当本地人工回归用，判红前先确认容器内没有残留 gz/ign 进程**；
这也是它不进 CI 的又一条理由（runner 上无法保证这种干净度）。

## D16 Nav2 用**派生**导航栅格，官方 PGM 只给定位

**决定**：定位继续吃 `src/diesel_rmul_2027_field/maps/rmul_2027/rmul_2027.pgm`（A4/A5 的
哈希契约不动），Nav2 另起一张**派生图** `src/diesel_simulation_bringup/map/nav2/rmul_2027_nav.pgm`，
由 `scripts/make_nav_map.py` 从官方图逐像素复制后，只把隧道顶投影矩形
（x 3.325–3.675 / y 7.06–7.86，共 462 格）由全占据改成全自由，其余 res/origin/thresholds 逐字保持。

**理由**：
- 官方图把高地与隧道顶的**投影**都画成占据，对平面底盘偏保守；`parameters.json` 的
  `limitations` 自己写着「The supplied PGM conservatively blocks highlands and tunnel roof
  footprints for this planar robot」「A lidar-only occupancy slice differs from a chassis
  traversability map」。也就是说，官方图不是「底盘能不能走」的图，直接喂 Nav2 必然判隧道不可通。
- 反过来，从 PCD 重建栅格不成立：`map/rmul_2027/rmul_2027.pcd` 是 8 cm 采样（102433 点），
  投到 0.025 m 栅格只点亮 1510 格，中间有洞，Nav2 会当成零星障碍物。
- 隧道金属顶在 z 0.25–0.27，底盘包络 z 0–0.15，垂直净空 0.2495 m ⇒ 底盘物理上能过，
  「占据」只对雷达投影成立。派生图清掉的正是这一块不该算给底盘的格子。

**代价与护栏**：多一张图就必须防它被手改。`test/test_nav_map.py` 固化了三条断言：
差异必须**只有**这 462 格且全部落在投影内（不许新增占据）、矩形内必须全自由、
x=2.6/3.0/3.3375/3.5/3.6625/3.9/4.3 各列连续自由带 ≥ 0.70 m。生成脚本幂等
（固定 PGM 头 + 只改 yaml 的 `image:` 行），仓库里的 sha256 是
`00f3d2f775d7fbb784a0d2aa8153df60dbdc193082ac15e6cd9c62cbbc6eeb1b`。
隧道顶投影的边界从 `parameters.json` 的 `highland_southwest` / `metal_strip_west_offset` /
`metal_strip_width` / `highland_north_y` / `tunnel_clear_span` 现算，不在脚本里写死数字。

## D17 `odom→base_footprint` 由上游 `sensor_scan_generation` 补，Nav2 只做装配

**决定**：不自己写 TF 广播节点，用上游两件套补链条：
`loam_interface`（`/aft_mapped_to_init` → `/lidar_odometry` + `/cloud_registered`，只发
`odom→雷达` 的里程计消息，不发 TF）+ `sensor_scan_generation`（订阅这两条，发
`odom→base_footprint` TF 与 `/odometry` 话题）。Nav2 本体用
`IncludeLaunchDescription(nav2_bringup/launch/navigation_launch.py)` 装配，不手抄 8 个节点；
`map_server` 与它的 lifecycle_manager 由本仓单独起，**不用 amcl**。

**理由**：
- `diesel_localization` 只发 `map→odom`，`robot_state_publisher` 吃的是无 joint 的 SDF，
  所以 `odom→base_footprint` 这一段在本仓原本是空的——Nav2 的 costmap 一查就
  `Extrapolation Error ... from frame [base_footprint] to frame [map]`。
- `sensor_scan_generation` 恰好就是干这件事的上游实现（`publishTransform(tf_odom_to_chassis,
  odometry->header.frame_id, base_frame_)`），且 `robot_base_frame` 可配；我们没有云台，
  三个 frame 参数都填 `base_footprint`。
- 不启 amcl：amcl 会自己发 `map→odom`，和 `diesel_localization` 抢同一条边，定位会跳。

**代价**：`sensor_scan_generation` 依赖 `lidar→base` 静态 TF，那条边由
`localization_sim.launch.py` 发，所以 `navigation_sim.launch.py` 必须 include 它而不是
另起仿真；两个节点都用 `respawn=True` 兜住启动顺序。

## D18 验收脚本入库（A2/A3/A6），门禁自检也入库

**决定**：把运行时判据固化成 `scripts/accept.py`（`ready` / `a2` / `a3` 三条子命令，
单行 `key=value` + `verdict=PASS|FAIL`），并把 `scripts/ci/selftest.py` 接进 CI。
D15 里「A2 判据门脚本没入库」的欠账一并还清。

**理由**：
- 判据写在会话里、结论写在 `plan.md` 里，等于不可复现：D15 自己就记了一次误判
  （残留进程 + 高负载 ⇒ 假 LOST）。判据只有变成能重跑的命令，才谈得上「取证」。
- 脚本取不到真值时打印 `ground_truth=none` 并让判据失败，而不是悄悄用过默认起点——
  假通过比判红危险。
- `gate-selftest` 的理由同 D15 的欠账段落：一个被改坏的门禁会安静地一直通过。
  `selftest.py` 复制仓库到临时目录、`git init` 后注入五类缺陷
  （CRLF / tree 少一行 / 多一个未登记文件 / 删掉已登记文件 / `.diesel-layer` 反向依赖），
  断言对应门禁非零退出，最后跑干净副本必须三门全绿。它不需要 Docker，所以能进 CI。

## D19 本仓采用 Apache-2.0

**决定**：仓根 `LICENSE` 用 Apache License 2.0 全文（202 行，取自 Debian
`/usr/share/common-licenses/Apache-2.0`，逐字节未经改写）；两个 `package.xml` 的
`<license>` 由 `TODO` 改为 `Apache-2.0`；`THIRD_PARTY_NOTICES.md` §5 记版权行
`Copyright 2026 ZQU-Foray` 与授权范围。

**理由**：上游 `pb2025_*`、`rmu_gazebo_simulator`、`rmoss_*` 都是 Apache-2.0，同许可证
才能逐文件搬用片段而不引入混用；同时保留专利授权与免责条款。场地迁移包与官方 STEP
不在授权范围内（§2 已声明），本次不改它们的归属说明。

## D20 `cmd_vel` 桥接的 gz 侧话题必须带 `/model/` 前缀

**决定**：`src/diesel_simulation_bringup/config/bridge.yaml` 的 `cmd_vel` 条目的
`gz_topic` 由 `/diesel_sim_robot/cmd_vel` 改为 `/model/diesel_sim_robot/cmd_vel`。

**理由（实测证据）**：`ignition-gazebo-velocity-control-system` 在模型命名空间下订阅，
启动日志原话是 `VelocityControl subscribing to twist messages on
[/model/diesel_sim_robot/cmd_vel]`。原来的桥接把 ROS `/cmd_vel` 转发到
`/diesel_sim_robot/cmd_vel`，桥接日志照样打印「Creating ROS->GZ Bridge」、ROS 侧
`ros2 topic pub` 也照常成功，**但车永远不动**——是一个只靠 `ign topic -l` 看不出、
只有对比真值位姿才会暴露的静默错接。

- 错接时：`ros2 topic pub -r 20 /cmd_vel ... "{linear: {x: 0.5}}"` 持续 10 s，
  `/sim/pose_info` 里 `diesel_sim_robot` 一直停在 (6.0, 4.0)。
- 改对后：同样命令 9 s，真值 x 由 6.0 变 7.35（墙钟 9 s、RTF ≈ 0.3，与
  `0.5 m/s × 仿真时间` 相符）。

**影响**：A3（Nav2 穿隧道）在修复前不可能通过——`controller_server` 只会反复
`Failed to make progress`，因为速度从未进到物理引擎。A1/A2/A4/A5 不涉及运动，
所以这个错接从迁移起一直没被发现。凡是以后改模型或桥接，必须用「发速度 + 读真值」
验证闭环，不能只看话题列表。

## D21 `rviz_config` 只收视图名或绝对路径，找不到就启动失败；调车视图另开 `tune.rviz`

**决定**：`launch/simulation.launch.py` 新增 `rviz_config` 参数（默认 `sim.rviz`），
并在 `localization_sim.launch.py`、`navigation_sim.launch.py` 逐层透传；
`scripts/sim_up.sh` 增 `--rviz-config F` 与 `--tune` 简写。解析规则：含路径分隔的绝对
路径直接用，否则拼 `share/rviz/<名字>`；文件不存在时抛错并列出现有候选，不静默空窗。
调车视图另立 `rviz/tune.rviz`，`rviz/sim.rviz` 一字不改，仍作 A0/A2 取证的最小集。

**理由**：
- RViz 用不存在的 `-d` 配置启动时窗口照开、只是一片空场，调车时最容易被误判成
  「话题没数据」。把失败前移到 launch 阶段，一行报错胜过半小时 echo。
- 视图是调试物，不该随着调车需求反复改验收基线：`sim.rviz` 的显示项被
  `test/test_tune_configs.py` 锁成 `{TF, /livox/lidar, /map}`，谁改谁红。
- 手写 `.rviz` 的话题名打错时 RViz 只会显示空数据，所以话题进白名单
  （每条注明来源：`bridge.yaml` / nav2 参数 / launch 常量），新话题必须显式登记。

**已知限制（待容器回执）**：宿主没有 `rviz2`/`gz`，本轮只做到 YAML 结构、
话题白名单与 launch 参数解析一级；「窗口真开出来且每项有数据」、
`Odometry` display 是否支持 `Keep`（累积轨迹）、`/map` 是否被
`diesel_map_server` 与 nav2 `map_server` 双发布，都要在
`diesel_sim:humble-fortress` 容器里补证。

## D22 gz GUI 面板用绝对 x/y 摆放，`WorldControl` 必须显式 `start_paused=false`

**决定**：`config/gui.config` 在原有 `MinimalScene` + `GzSceneManager` 之后追加
`WorldControl`、`WorldStats`、`EntityTree`、`ComponentInspector` 四个面板，每个用
`<ignition-gui><property key="x"/"y">` 给绝对像素位置（左上两块、右侧两块），
`WorldControl` 显式写 `<start_paused>false</start_paused>`，
`test/test_tune_configs.py` 把「必需面板集合」「浮窗必须有 x/y」「start_paused 必须是
false」三条写成断言。

**理由**：
- 面板不给 x/y 时全部叠在窗口左上（3D 视图正中），调车时等于没开。
- `start_paused` 若写成 `true`，世界一启动就停在暂停态：`/clock` 不走、`/livox/lidar`
  一帧不推，A2/A3 会表现为「全链没数据」，而 GUI 侧看起来完全正常。
- `WorldControl` 的 `<service>` 与 `WorldStats` 的 `<topic>` 故意留空：不写才按当前
  世界名推导（`/world/rmul_2027/...`），写死会在换世界后静默失效——和 D20 同一类坑。

**待补回执**：宿主无 `gz`，插件注册名尚未在容器内用 `ign gui -l` 逐条核对；布局也只
按经验值摆放（1400 px 宽窗口）。容器里首次开 GUI 时需确认：四个面板都出现、
没有压在机器人身上、暂停/单步按钮可用。若某面板类名与实际注册名不符，
`gz sim` 会在终端打印 `Failed to load plugin`，此时改 `gui.config` 的 `filename`
并同步 `KNOWN_GZ_GUI_PLUGINS`。

## D23 调车 rqt 用启动器按需拉面板，且不写进 `package.xml`

**决定**：新增 `scripts/tune_rqt.sh`（装到 `lib/diesel_simulation_bringup`），由
`navigation_sim.launch.py` 的 `rqt:=true` 以普通 `Node` 拉起；`sim_up.sh` 加 `--rqt`
（`--no-nav` 时自动收掉，因为 `localization_sim.launch.py` 没有该参数）。
脚本逐个 `command -v` 检查 `rqt_graph`/`rqt_topic`/`rqt_plot`/`rqt_console`/
`rqt_tf_tree`/`rqt_image_view`，缺哪个就打印 `ros-<distro>-rqt-*` 包名再继续，
一个都没有才非零退出；`trap` 统一收摊。**`package.xml` 不声明 rqt 依赖。**

**理由**：
- 不用 `rqt --perspective-file`：perspective 是 Qt 的二进制布局，手写必然与安装的 Qt
  版本不符，加载失败时只得到一片空白窗口，比没开更误导。按需拉独立面板则降级自然。
- 缺面板不整组失败：调控制器时最要紧的是 `rqt_plot` 的「下发 vs 实际速度」，
  不能因为没装 `rqt_graph` 就全丢。
- 不写 `package.xml`：rqt 只是可选调试工具，写进 `exec_depend` 会让 CI 镜像与
  `rosdep` 安装链条变重，而 CI 从不打开任何窗口。代价是容器里要手动装，
  脚本已经把该执行的命令打出来了。
- `test/test_tune_rqt.py` 把三条行为锁住：语法、面板清单、缺 rqt 时的非零退出与包名提示；
  另加 `sim_up.sh --rqt` 的透传与 `--no-nav` 收敛断言。

**未覆盖**：面板真实弹出、`rqt_plot` 三条曲线真的有数据，需在
`diesel_sim:humble-fortress` 容器 + X11 下人工确认。

## D24 调车快照用统一采样窗口，缺数据标 `missing` 而不是 0 Hz

**决定**：新增 `scripts/tune_report.py`（装到 `lib/diesel_simulation_bringup`），用一个
`--window` 窗口同时采样 `/livox/lidar`、`/cloud_registered`、`/aft_mapped_to_init`、
`/odometry`、`/localization/state`、`/cmd_vel`、`/sim/pose_info`，并按
`map→odom→base_footprint→front_mid360` 逐段查 TF，最后输出人读表格或 `--json`
（顶层键 `generated_at`/`window_s`/`topics`/`tf`/`localization`/`cmd_vs_truth`）。
失效阈值直接复用 D13 的 `ODOM_TIMEOUT_SEC=2.0`、`LIDAR_TIMEOUT_SEC=2.5`、
`LOST_TIMEOUT_SEC=5.0`；顶层不 import rclpy，判断逻辑全在纯函数里。

**理由**：
- 调车时「车不动」至少有四种成因（速度没进物理引擎、点云断流、TF 断链、定位 LOST），
  逐条 `ros2 topic hz` 采样窗口各不相同，结论对不上；统一窗口才能互相印证。
- 取不到就标 `missing`、`hz` 留 `None`：把「没数据」显示成 `0 Hz` 会让人误判成
  「发布者存在但极慢」，而实际是根本没发布者。
- 顶层不 import rclpy，宿主就能跑 `test/test_tune_report.py`（10 Hz 合成序列、
  2.0 s 边界判 stale、空序列判 missing、`--json` 键契约），不必等容器。

**已踩过的坑（写进代码注释）**：`/sim/pose_info` 桥过来是 `tf2_msgs/TFMessage`
（gz 的 `pose/info`），不是位姿消息本体；要按 `child_frame_id` 取
`diesel_sim_robot/chassis`，退回模型根位姿。`LocalizationState` 用
`state` 常量 + `pose_valid`，没有 `status` 字段——初版按 `status` 写是错的。

**未覆盖**：真实话题上的频率数值、TF 查询在 `use_sim_time` 下的表现、
`/cmd_vel` 与真值位移的偏差量级，都要在容器里跑一次才有回执。

## D25 仿真链补 `base_footprint → body` 静态 TF，父方向不可反

**决定**：`launch/localization_sim.launch.py` 增一条 `body_static_tf`
（`tf2_ros/static_transform_publisher`：父 `base_footprint`、子 `body`、六个分量全 `0.0`），
并新增 `test/test_localization_sim_launch.py`（ctest 名 `localization_sim_tf`）做结构性断言：
父帧必须是 `base_footprint`、子帧必须是 `body`、`body_tf` 必须出现在 `LaunchDescription` 里、
且没有第二条静态 TF 以 `body` 为父。

**理由**：
- `point_lio` 把机体帧硬编码成 `body`（`laserMapping.cpp:228` 点云 header、
  `:270` odom 的 `child_frame_id`），而它**从不发布 `body` 的 TF**——它广播的那条在
  `:280-292`（`publish.tf_send_en` 默认 `true`），是 `camera_init → aft_mapped`。
  定位节点只在 TF 查得到 `body → base_footprint` 时才收点云，缺这条就一帧不吃、
  `publish_state()` 四支成因全不命中，状态冻在 `INITIALIZING`（实测 `ready=FAIL`、
  每 2 s 一条 `TF body->base_footprint 失败`）。
- 方向只能是 `base_footprint → body`：`base_footprint` 的父已经是上游里程计（D17），
  再给它挂一个父会把 TF 树拆成两棵互不相连的树（tf2 单亲规则），实测日志
  `Could not find a connection between 'base_footprint' and 'body'`；改成这个方向后
  `ready=PASS`、准静态探针 1218/1218 帧 `state=OK`。
- 六个分量取 `0.0` 是实测口径，不是几何推导：`body` 是 `point_lio` 自己的机体原点，
  与 `base_footprint` 的偏差会同时进里程计与雷达外参。实车若量出固定偏移，只改这一条参数。
- 断言用静态 AST、不 `import` ROS：`colcon test` 不该为一条帧契约拉起 gazebo；
  负向自检已确认它拦得住——把方向改成 `body → base_footprint` 时报出两条问题
  （父帧、子帧各一条）。

**未覆盖**：实车链同样缺这一层（`point_lio` 两个仓都不发 `body` TF），实车 launch 要单独落实；
本仓只有仿真 launch。另 `camera_init → aft_mapped` 是一对孤立的两节点树，当前没有订阅者
跨树查询，所以留它不做改动。

## D26 仿真点云下采样按「够配准」定，不照抄上游的 32 线机械雷达口径

- **背景**：审计 L7 报 `GICP 无有效对应（source=64~70 target=4137 iterations=0）`，
  localization 长期 `LOST`，A2 掉锁 5571 帧。查下来 `source` 是配准源点数，
  一帧 `/livox/lidar` 有 60000 条射线，但只有 **9985（16.6%）** 有回波——
  `model.sdf` 里 MID-360 的垂直视场是 `-7° ~ +52°`，场地 `rmul_2027` 只有约 7 m 见方
  且没有高处结构，朝上的射线基本打空。剩下的有效点再经 `ign_sim_pointcloud_tool`
  按 `row_id` 过滤（`ring` 全为 0 的点都在第 0 行）、`point_filter_num: 8` 抽稀、
  `filter_size_surf: 0.2` 体素化，最终只剩 500 出头。
- **决策**：`config/point_lio_sim.yaml` 取 `point_filter_num: 3`、`filter_size_surf: 0.1`，
  `filter_size_map` 保持 `0.2`。
- **实测（本机 GPU，headless，干净 `ROS_DOMAIN_ID`）**：
  - `/cloud_registered` 572 → **1352 点**；
  - `GICP 无有效对应` 每 2 s 一条 → **0 条**；
  - 退化告警 5/6 方向不可观（condition≈1e10、点面约束 64~74）→ **2/6（condition≈3.3e3、点面约束≈780）**；
  - `accept.py ready` FAIL → **PASS**（`ready_delay_s=0.3`、`last_state=OK`）；
  - `accept.py a2 --duration 60` FAIL（`lost=5571`）→ **PASS**（`samples=12122`、
    `max_xy_err=0.035 m`、`lost=0`）。
- **不取 `point_filter_num: 1`**：全量入 ikd-tree 后单帧负担翻 8 倍，实测那一轮
  `/aft_mapped_to_init` 跑到 1e4 量级（配准与下游一起垮）。先按「够用」推进。
- **`filter_size_map` 不动**：它决定全局地图密度，改小对内存与单帧耗时的影响远大于
  `filter_size_surf`，而配准源点数由前者决定。
- **已知未解**：`accept.py a3` 仍 `ABORTED`（`path_len_m=356`、`max_xy_err=262`），
  期间 `/aft_mapped_to_init` 跑到 `x=511 y=-639`——**运动状态下 point_lio 会发散**，
  与参数无关（静止时位姿稳定、A2 原地旋转 PASS）。另有一次冷启动 `52` 条
  `GICP 无有效对应`、`state_reason="no valid registration"` 后不再自恢复，
  说明「首次配准失败」没有重试路径。两者都待单独处理。
- **测量注意**：链一次只能有一条。`pkill` 在新的 PID 命名空间里杀不到上一轮进程，
  旧链会和新的同时发 `/clock`，把 RTF 量成 2.4（真值 1.000）。每次验证换新的
  `ROS_DOMAIN_ID`。

## D27 Nav2 整栈进 `/diesel/<robot>`：三处必须显式做的事

<!-- lint: allow-long-lines -->
Context：定位侧的话题改相对名后（`diesel_localization` D61），导航侧也要落到同一个
`/diesel/<robot>`，否则多机同场时 `bt_navigator`、`costmap`、`cmd_vel` 会互相抢。

Decision：

1. **用 `PushRosNamespace` 包住 nav2 include**。humble 的
   `nav2_bringup/launch/navigation_launch.py` 里 `namespace` 只用于参数 YAML 的
   `root_key` 与组合容器名，非组合模式下**不给各 Node 加 namespace**。只传
   `namespace:=` 的结果是参数键被改写成 `/diesel/sentry/<节点>`、节点名仍是全局的，
   于是 Nav2 退回默认参数——实测日志 `Couldn't load critics!`、
   `Controller frequency set to 20.0000Hz`（本仓配置是 10.0）。
2. **参数 YAML 顶层键是相对节点名，进命名空间后必须重写**。`nav2_params_sim.yaml`
   一直是相对键（`bt_navigator:` 等），`sentry.yaml` 也是（`diesel_localization:`、
   `diesel_map_server:`）。节点进了命名空间，这些键匹配不上，ROS 2 会**静默丢弃**
   整份参数——症状是启动行打印的是代码默认值而不是兵种配置。
   对策：仿真侧两个 include 都在 launch 里用 `nav2_common.launch.RewrittenYaml`
   以 `root_key=LaunchConfiguration("robot_namespace")` 包一层；`root_key` 解析为空串
   时 `RewrittenYaml.perform()` 不改写，实车（无 namespace）行为不变。
3. **跨边界话题写绝对名，TF 帧名不进 namespace**。`/odometry`（Nav2 的
   `odom_topic`）与 `/cmd_vel`（gz 桥的 `ros_topic`）在两侧都被写死成绝对名，
   否则相对名会解析成 `/diesel/sentry/odometry`、`/diesel/sentry/cmd_vel`，
   桥建得起来、日志不报错，车永远不动。TF 帧（`map` / `odom` / `base_footprint` /
   `body`）是全局契约，不随命名空间变化。

Reason：`/cmd_vel` 与 `map` 是跨机器人共享资源的唯一入口，一旦进 namespace，
gz 桥、`nav2_map_server` 与上游里程计就各自指向不同的话题，多机同场必然互相覆盖。

Consequences：`accept.py` 的生命周期探针与 `NavigateToPose` action 客户端改为
`<ns>/bt_navigator/get_state`、`<ns>/controller_server/get_state`、
`<ns>/navigate_to_pose`；`robot_namespace` 提成 `navigation_sim.launch.py` 的
launch 参数（默认 `/diesel/sentry`），实机换机器人只改这一个值。

已知未决（2026-11-12 记，未修）：本机自编栈起链时 `align_source≈1223`、
degeneracy `4/6 个方向不可观`，跨过 `max_unobservable_dofs: 3` 就会一路 LOST；
M11 时代的容器栈是 `align_source≈1697`、`2/6`。点云为何变稀（`voxel=2171` 对
M11 的 `3197`）尚未定位，不动兵种阈值——那是安全边界，不能为了仿真好看放宽。

## D28 Nav2 进 namespace 后必须用 `tf_relay` 把全局 TF 喂进去（`SetRemap` 无效）

<!-- lint: allow-long-lines -->
Context：D27 把 Nav2 整栈推进 `/diesel/sentry` 之后，`accept.py ready` 一直超时：
节点全在、参数也对，但代价地图每秒刷 `Timed out waiting for transform from
base_footprint to odom to become available, tf error: Invalid frame ID "odom" …
frame does not exist`，`bt_navigator` 停在 `inactive`，`controller_server` 连
`activating` 都没完成。定位侧同时是健康的（`state: OK`、`a2 verdict=PASS`）。

实测证据（`navigation_sim.launch.py headless:=true`，t≈40 s）：

```
/diesel/sentry/tf          Publisher count: 0   Subscription count: 5
/tf                        Publisher count: 4   Subscription count: 3
```

Nav2 各节点的 tf2 监听器按**相对名**订阅 `tf`/`tf_static`，`PushRosNamespace`
之后落到 `/diesel/sentry/tf`；而 TF 发布者（`point_lio`、`sensor_scan_generation`、
`diesel_localization`）都在根 `/tf` 上。于是监听器永远收不到帧——**D27 第 3 条只说了
「TF 帧名不进 namespace」，漏了「tf 话题本身会被 namespace 吃掉」这一层**。

Alternative（已试，**无效**）：在 Nav2 那组 `GroupAction` 里 `PushRosNamespace` 之后加
`SetRemap(src="tf", dst="/tf")` + `SetRemap(src="tf_static", dst="/tf_static")`。
重跑后错误一条不少（仍 346 条），查子进程命令行 `grep -c "tf:=/tf"` = **0** ——
`launch` 的 remap 不随 `IncludeLaunchDescription` 传播进被 include 的 nav2 描述，
子进程压根没拿到 remap 参数。这条修法「看着对」，验收时只看 launch 文件也会通过，
所以必须留痕。

Decision：新增 `scripts/tf_relay.py`（`tf_relay` 节点），把根 `/tf`、`/tf_static`
中继到 `<robot_namespace>/tf`、`<robot_namespace>/tf_static`，随 `PushRosNamespace`
一起放进 Nav2 组，用 `tf_relay:=false` 可关。QoS 必须与发布端一致：
`/tf` 用 `best_effort + volatile`，`/tf_static` 用 `reliable + transient_local`
（QoS 不匹配时 ROS 2 不报错、只静默不投递）。

Reason：TF 是全局契约（帧名全局唯一），而 nav2 各节点的 tf2 监听器写死了相对名
`tf`/`tf_static`、拿不到 remap；在「不能改上游」的前提下，唯一干净的做法是让命名空间里
多出一个 TF 发布者。上游实机只有一个命名空间，掩盖了这件事；仿真里 Nav2 在 namespace、
发布者在根，问题才暴露。

Consequences：`test/test_navigation_sim_tf_remap.py` 静态断言「同一个 `GroupAction` 里
既有 `PushRosNamespace`、又引用了 `tf_relay` 节点、其 `target_namespace` 引用
`robot_namespace`，且没有 `SetRemap` 残留」，注册为 ctest `navigation_sim_tf_remap`
（`colcon test` 即跑，不用起仿真）。
代价：`tf` 在命名空间里会被复制一份（带宽翻倍，仿真可接受）；实机把整栈放根命名空间时
需 `tf_relay:=false`，否则中继节点的空 `target_namespace` 保护会直接退出（`SystemExit(2)`）。

## D29 装配层解耦：引擎调用 / 资产选择 / 桥接契约都是声明式输入

Context：三条 launch 把场次名（`simulation.launch.py:31` `WORLD_NAME = "rmul_2027"`）、
机器人名（`:32` `ROBOT_NAME = "diesel_sim_robot"`）、gz 话题全名（`config/bridge.yaml:8`
`/world/rmul_2027/model/diesel_sim_robot/link/front_mid360/sensor/...`）、验收目标点与隧道窗口
（`scripts/accept.py:40` `TUNNEL_RECT`）分别写死在 Python、YAML 和脚本里。换个场次名或换个
机器人名时桥接**照建、不报错、数据全断**（与 D20 同一类静默错接），换一套场地做几何与算法
的交叉验证也无从下手。而 `simulation.launch.py:34-60` 的 `gz_bridge_arguments()` 已经是
「从 `bridge.yaml` 生成 `parameter_bridge` 参数与 remappings」的生成器——解耦方向本来就在，
只是停在半路：生成器只处理桥，场地/机器人/验收仍是字面量。

Decision：

1. **四层，launch 退化为解释器**。L0 资产层（`diesel_rmul_2027_field`，纯数据无节点）；
   L1 引擎适配层（`diesel_sim_tools/engine_gz.py`：资源路径、世界启动参数、spawn 参数、
   真值话题 是 gz 的唯一出口）；L2 桥接契约层（`config/bridge.yaml` + `bridge.render()`）；
   L3 装配层（`config/fields/*.yaml` + `config/robots/*.yaml` 决定用哪个世界、哪台机器人、
   哪些桥接件）；L4 验收层读 profile 的目标点与窗口。
2. **桥接走「模板 + 占位符」，不做结构化派生**。gz 话题写成
   `/world/{world}/model/{robot}/link/front_mid360/sensor/front_mid360_lidar/scan/points`，
   不做 `kind/link/sensor` 三段拼装——拼装等于把 gz 的命名规则编码进 Python，换引擎或换
   传感器就要改代码；模板让「gz 侧怎么写」留在声明里，reviewer 直接可读。占位符渲染后
   **残留未替换即启动失败并指出条目 `id`**：这个话题写错不会报错、只会静默断流（D20）。
3. **不拆资产包**。场地资产已独立成包；机器人只有一份 `model.sdf`，拆包不带来收益，却要
   同步 `tree.md` 双向校验、CI 的 `dir-layout`、`docker/Dockerfile` 三处。
4. **不做多引擎插件化、不做资产热切换、不把 nav2/定位参数 profile 化**。前者只有 Fortress
   一个引擎（D1），此时抽象引擎接口是空壳，差异收敛到一个文件就够；资产热切换超出需求；
   nav2 与定位参数属下游仓职责（README §8）。

Reason：切换维度横跨 SDF 世界、gz 话题名、地图契约、验收目标点四个平面，只加一个
`world:=` 参数会得到「能启动、没数据」的空链。声明式化的收益是**新增一路桥接件不改 Python**，
而不是「支持多引擎」。

Consequences：新增 A8（装配可配置）与 A9（桥接契约自检）两条需求，见 README §1；
`accept.py ready` 承担契约自检，`bridge.yaml` 每条要写 `expect`（发布者/订阅者 + 频率）。
等价性判据不是 A3 通过（A3 现为 FAIL），而是 A0–A2 回执与 **A3 失败指纹**（`path_len_m` /
`max_xy_err` / `cross_samples` 量级、报错链顺序）与重构前一致。

回退：库包与 YAML 读取是按提交切的等价替换，逐提交 `git revert` 即可；单条桥接件改回
字面量话题只会让 A9 断言失败，不影响运行。

## D30 下位机链路在仿真里用「固件源码 + 虚拟 CDC」，不用 QEMU/Renode

Context：`/cmd_vel` 目前由 `config/bridge.yaml` 的 `id: cmd_vel` 直接桥进 gz
（`/model/{robot}/cmd_vel`），协议层被完全绕过——仿真验不到「上位机发一帧、下位机收一帧」
这段最容易出错的接口。真车侧的栈是 RoboLink v0.2 over USB CDC：PC 侧在
`diesel_platform::link`（`usb_cdc_port.hpp` / `robolink_frame_parser.hpp` /
`robolink_host_link.hpp`，500 ms 判活），契约在 `diesel_interfaces`（X2），固件侧在
`foray_mcu`（`src/hal/usb_cdc.hpp`、`src/middleware/robolink/session.hpp`、`app/pc_link`）。
其中 PC 侧只有离线单测（192/192），固件侧收到快照只记账不执行，两边都没实机对账。

Decision：

1. **固件侧新增 host 后端，跑真源码**。`foray_mcu` 的 `platform/host_sim/` 实现
   `hal::UsbCdc`（PTY 上做非阻塞读写、`MAX_WRITE_LENGTH=512` 照契约），`hal::os` 用
   `steady_clock`，can/uart/spi/gpio/pwm 复用既有 `platform/mock/`。跑道是**同一份**
   `hal::UsbCdc` + `robolink::Session` + `app/pc_link`，所以切帧、CRC、握手、判活都是真代码。
2. **虚拟 USB CDC 用 PTY 对，不用 usbip / tty0tty / 内核 gadget**。`virtual_cdc.py` 建一对
   PTY，两端 `raw`、`VMIN=0 VTIME=0`，`select` 双向中继，符号链接给两个稳定路径。
   usbip 需要内核模块与真实设备、tty0tty 要编内核模块，都超出「本地可复现」的成本线；
   PTY 没有设备权限和加载模块的前置。
3. **不做 QEMU/Renode 全系统仿真**。QEMU 没有 STM32H7 整机模型更没有 USB OTG device 模型；
   Renode 有 `stm32h7.repl`，但 STM32 的 USB CDC 至今未支持（renode#722、#533 均 open）——
   真固件能在里面跑，`hal::UsbCdc` 却没有外设，链路永远连不上。等这两个上游补上再评估。
4. **底盘执行暂由仿真侧过渡桥顶替**。固件 `app/` 下没有 chassis 能力，若坚持「只走真固件」，
   A10 就只能验到「快照被收下」，验不到车动。因此 `diesel_sim_mcu` 扮演上位机侧（`RoboLinkHostLink`），
   把 `chassis_vx/vy/wz` 转成 gz 车体速度；电控组补上 chassis + CAN 电机后，这一层退化为
   「CAN 电机替身」，**协议侧不再有替身**。
5. **只覆盖底盘平面速度**。云台/发射机构一律不驱动——协议未冻结，PC 侧文档原文即
   「不得据此驱动云台或发射机构」。

Reason：这条链路的验证价值在「接口」而非「物理」，而接口的真伪取决于**跑的是不是同一份
编解码与状态机**。host 后端让真源码进链路，成本是一个后端文件加一个 profile；QEMU/Renode
的成本是等上游补齐 USB CDC，且即使补齐也只能验固件内部逻辑，验不到 PC 侧与固件的字节对账
（那本来要在实机上做）。

Consequences：新增 A10（下位机链路可用）与 A11（链路自检），见 README §1；
`mcu_link:=true` 时 launch 把桥接契约的 `id: cmd_vel` 剔除，gz 侧只剩过渡桥一个写入者
（ROS 侧 Nav2 仍会发该话题，故量底盘速度要 `start_nav2:=false`）；
PTY 无法检测对端是否打开，host 后端以「端口打开即 connected」近似，实机的连接语义留到上机验。
跨仓改动（`foray_mcu`）owner 是电控组，落地前需协调；不可动时的替代是仓内验证夹具 + PR 草案。

实现与验证（2026-11-13）：

- 固件侧：`foray_mcu` 的 `platform/host_sim/`（`host_os.cpp` / `host_usb_cdc.cpp`）+ `app/host_sim/main.cpp`
  + `test/host_sim/host_sim_link.cpp`，commit `d2315f8`（分支 `feat/host-sim`，未推送——跨电控组仓）。
  `host_sim_link` 14 项断言通过；宿主测试 91/91。
- 仿真侧：`src/diesel_sim_mcu/`（`sim_mcu_bridge.cpp`，上位机侧 `RoboLinkHostLink`）+ I27 的 `mcu_link`
  四参数（`sim_up.sh` → navigation → localization → simulation 逐层转发）+ I29 的 `accept.py link`。
- **闸门判据两次被实测否掉**：`control_msg_age_ms <= 500` 恒不成立（固件该字段停在 `0xFFFF`，见上文）；
  `last_rx_control_seq >= 已排队条数` 因回读滞后一拍而永不成立。最终只认固件自报的
  `link_state == ACTIVE` 且 `last_rx_control_seq > 0`。
- 整链回执（`ROS_DOMAIN_ID=174`、`GZ_PARTITION=m174`）：`ready=PASS ready_delay_s=0.94 bridge_missing=none`、
  `a2 max_xy_err=0.033 verdict=PASS`、`link status_hz=50.0 frame_errors=0 verdict=PASS`；
  停固件后 `drop_detect_ms=520`（门限 500 + 40 量化）。
- P2 回执（`ROS_DOMAIN_ID=176`、`GZ_PARTITION=n176`、`start_nav2:=false`、起点 (2.954, 5.201) `yaw=1.50`）：
  `+0.5 m/s` 实测 **0.498 m/s**（位移方向与航向单位向量一致）；`-0.5` 实测 0.499；`angular.z=0.5` 实测 0.498 rad/s。
  测量必须用 `/clock` 仿真时间——wall-clock 会把启动加速段算进去。
- 顺带记录两条现场约束：多个 `virtual_cdc` 并存时 `/tmp/diesel_host` 指向最后创建的那一对（PTY 符号链接是
  全局单例），每轮测试前必须清场；Nav2 空闲时 `behavior_server` 也发零速，量底盘速度必须 `start_nav2:=false`。

回退：`mcu_link` 默认 `false`，链路整段不装配，回归到 D29 的直连桥；固件侧 `platform/host_sim/`
与 `config/profiles/sim_dm_mc02/` 是纯新增，删除不影响 ARM 构建与既有 profile。

---

## D31 仿真的点云是瞬时快照：`timestamp_unit: 2` 是对的，"运动下发散"要先分清里程计与配准

Context：D26 把「运动状态下 point_lio 会发散」记成未解项（`a3` ABORTED、`path_len_m=356`、
`max_xy_err=262`），当时的怀疑集中在程序侧的点云时序：`ign_sim_pointcloud_tool` 写
`new_point.time = (point_id % horizon_scan_) * 0.1f / horizon_scan_`（单位**秒**），而
`point_lio_sim.yaml` 声明 `timestamp_unit: 2`（µs），于是 `curvature = time * 1e-3 ≈ 1e-4 ms`，
`laserMapping.cpp:583` 的 `time_current = curvature / 1000.0 + pcl_beg_time` 把整帧压成同一时刻，
看起来"运动补偿被关掉了"。顺着这条线还怀疑了 `% horizon_scan` 取错行宽、`header.stamp`
是扫描结束时刻而偏 0.1 s。**这三条假设全部被实测推翻**，下面按证据留痕。

Decision：

1. **保留 `timestamp_unit: 2`，并在 yaml 里写明"故意如此、不要顺手改成 0"**。
   gz 的 `gpu_lidar` 是**瞬时快照**：一帧 60000 条射线在同一时刻、同一位姿下渲染完成，
   桥过来的 `/livox/lidar` 字段只有 `x, y, z, intensity, ring`，**根本没有逐点 time**。
   转换器合成的那个 0…0.09995 s 扫掠是**不存在的东西**；按 µs 解释后 `curvature ≈ 0`，
   恰好等于快照的物理真相。改成 0 是把假扫掠当真，会**注入**不存在的畸变。
2. **不新增本仓的点云预处理节点**。原计划打算自己写一个节点重算逐点时间并平移 stamp，
   既然快照没有扫掠可补、stamp 也没有系统性偏置，这个节点就是纯粹的多余复杂度。
3. **验收侧新增 `accept.py pio`：不依赖 Nav2 的开环运动量具**。口径两条硬规矩：
   真值必须**插值到被测消息自己的 `header.stamp`**；误差只比**位移**（首帧做一次刚体对齐）。
   纯函数部分落在 `diesel_sim_tools/lio_eval.py`，宿主无 ROS 也能单测。
4. **`a3` 的 `max_xy_err` 改用同一套时间对齐口径**，并新增 `truth_aligned` / `truth_fallback`
   计数。`a3` 的 verdict 仍由 `SUCCEEDED` + `cross_samples` 决定，判据不动——改的只是诊断量。
   `a2` 保持原样：它是静止保持，速度为 0，延迟乘速度仍是 0。
5. **D26 的归因更正**：`a3` 失败的主因**不是 point_lio**，而是 `diesel_localization`
   的先验图配准在运动中退化。两者必须分开量，`pio --passive` 就是为此存在。

Reason：

- **快照的证据**（`/livox/lidar` 与 `/velodyne_points` 各采多帧解码）：每帧恒 60000 点；
  有限点 9920（16.5%），未命中射线保留为 `inf` 而非丢点；raw 的 ring 0…31 **各 1875 点**，
  方位角步长 0.192° = 360/1875 且单调递增 → **`% 1875` 是正确的**，行宽假设作废。
  只有 ring 0…5（仰角 -7°…+2.5°）有回波，`inf` 点仰角算成 45° 被转换器塞进 ring 27，
  但 point_lio 按 `det_range` 丢掉，无害。
- **stamp 的证据**：raw 相邻帧 `header.stamp` 差**精确 0.1 s**；`/clock - stamp` 为
  0.028–0.030 s（raw）、0.046–0.062 s（转换后，多约 20 ms 处理）。这是渲染与传输延迟，
  **不是**"扫描结束打戳"造成的 0.1 s 系统偏置，不需要平移 stamp。
- **外参的证据**：本链实际用的模型是 `src/diesel_simulation_bringup/models/diesel_sim_robot/model.sdf`
  （**不是** vendored 的 `pb2025_robot_description/.../mid360/model.sdf`，后者 `samples=1500`
  与本链无关）。本链 SDF 水平 `samples` 就是 **1875**，且 `front_mid360_lidar` 与
  `front_mid360_imu` **都没有自己的 `<pose>`** → 两个 sensor 同原点，
  `extrinsic_T: [0,0,0]` 与单位阵 `extrinsic_R` **正确**。
- **A/B 的证据**（同一条 5.766 m 直行，唯一变量是 `timestamp_unit`）：

  | 口径 | `move_max_xy_err` | `move_max_yaw` | verdict |
  |---|---|---|---|
  | `unit=2`（现状） | **0.0324 m** | **0.094°** | PASS |
  | `unit=0`（原计划的"修复"） | 0.1013 m | 1.066° | FAIL |

  改单位让位置误差差 3.1 倍、偏航误差差 11 倍。**原计划的主因假设被证伪。**
- **量具自身制造误差的证据**：`/aft_mapped_to_init` 的戳取 `lidar_end_time`
  （`laserMapping.cpp:274`），比 `/clock` 落后约 0.10 s（`pio` 的 `*_max_latency_s` 直接量到）。
  拿"最新里程计"比"最新真值"时，5.77 m 直行量出 0.13 m；把真值插值到里程计自己的 stamp 后
  降到 0.028 m。**差值就是延迟 × 速度，不是漂移**——量出来的数比被测对象大一个数量级。
- **真正成因的证据**（整链 `navigation_sim` + `a3`，旁路 `pio --passive` 同时量里程计）：
  `ready=PASS ready_delay_s=28.64`；`a3 result=ABORTED time_s=68.41 path_len_m=12.824
  cross_samples=0 max_xy_err=5.495`；同期 point_lio 里程计 `truth_path_m=6.742`、
  `max_xy_err=1.257`、`max_yaw=3.866°`。定位日志里退化**随运动恶化**：
  `2/6 个方向不可观 (condition=3555.6 点面约束=789)` → `3/6 (condition=6497.6)` →
  `4/6 (condition=14654.8 点面约束=1184)`，而 `no valid` / `not converged` 计数为 **0**
  ——配准一直"成功"，只是解在退化方向上不受约束。时间线：Nav2 从 (6,4) 往**西南**开
  （目标在 (2.0,7.4) 西北），10 s 内到 (3.19,0.12) **撞南墙卡住 46 s**，期间里程计误差稳定
  0.19 m；t=57 s 里程计从 (-2.85,-3.70) **跳到 (-1.65,-3.66)（1.2 m）**而真值几乎没动。
  定位位姿偏 5.5 m → Nav2 在错帧里规划 → 撞墙 ABORTED。**point_lio 同期只差 0.2 m，不是主因。**

Consequences：

- **README 新增 A12（里程计漂移可量）**：按「README 是唯一需求源」，`pio` 必须先在 README
  立需求才算合规实现。A12 的阈值（`max_xy_err ≤ 0.05 m`、`max_yaw ≤ 0.5°`）直接取自下面的
  A/B 实测，`--min-path` 守卫也写进判据。README §4 同时补上「点云是瞬时快照」的说明。
- `accept.py` 新增 `pio` 子命令与全局 `--odom-topic`（默认 `/aft_mapped_to_init`，
  point_lio 发的是**绝对名**，不吃 namespace）；`pio` 是本仓第一个会发 `cmd_vel` 的验收命令，
  `--passive` 时不发。`finally` 里无条件补发零速，避免留下还在跑的控制指令污染下一次验收。
- `pio` 有 **`ROBOT_DID_NOT_MOVE` 守卫**：真值位移低于 `--min-path`（默认 1.0 m）直接判 FAIL。
  这条不是洁癖：`rmul_2027` 在 y=4 那条走廊只有 x∈[4.6,7.4]，从 (6,4) 出发**两个方向都只能走
  1.35 m 就撞墙**，撞墙时"误差很小"是假象。干净长走廊在 **y≈2.0、x∈[0.2,7.2]**，
  故 `pio` 默认 0.5 m/s × 12 s ≈ 6 m，起点用 (1.0, 2.0)。
- `lio_eval` 的空阶段返回 `None` 而不是 0，区间外插值返回 `None` 而不外推：
  "没量到"绝不能被读成"没误差"。
- **新开项（不在本次范围）**：先验图配准在 7 m 见方、只有 6 个环有回波的场地里退化到 4/6，
  需要 `diesel_localization` 侧的可观测性处置（退化方向不更新 / 换配准约束 / 补高程结构），
  以及"首次配准失败无重试路径"（D26 已记）。两条都登记进 plan.md，各带触发条件。
- **死参数留痕**：`point_lio/src/parameters.cpp:105-106` 读 `common.time_diff_lidar_to_imu`
  但全仓无使用点；`li_initialization.cpp:5` 的 `time_lag_IMU_wtr_lidar` 恒 0、`:161` 用它减 IMU 戳。
  **想靠这两个参数补时间偏置是无效的**，yaml 注释已写明。另：`laserMapping.cpp:628/658/748`
  的 `dt` 全由实际时间戳差算出，不用 `imu_time_inte` 常量，"固定 dt 导致积分漂移"这条怀疑也排除。

实现与验证（2026-11-16）：

- 新增 `src/diesel_sim_tools/diesel_sim_tools/lio_eval.py` + `test/test_lio_eval.py`
  （6 组断言，含"延迟不算漂移"的正反双向断言），`CMakeLists.txt` 的 `foreach` 加 `lio_eval`。
- `accept.py`：`pio` 子命令、`/clock` 与里程计订阅、`TruthTrack` 时间对齐、`a3` 诊断量对齐。
- 单测：`python3 src/diesel_sim_tools/test/test_lio_eval.py` → `PASS test_lio_eval`。
- 整链回执（`ROS_DOMAIN_ID=91/92`、`GZ_PARTITION=plio91/plio92`，起点 (1.0,2.0)）：
  `unit=2` → `pio samples=240 unaligned=0 truth_path_m=5.766 move_max_xy_err=0.0324
  move_max_yaw=0.094 result=MEASURED verdict=PASS`（exit 0）；
  `unit=0` → `move_max_xy_err=0.1013 move_max_yaw=1.066 verdict=FAIL`（exit 1）。
  **量具能拦住那个有害的"修复"**，这是它存在的主要价值。
- 测量纪律（沿用 D26）：每轮换新 `ROS_DOMAIN_ID` / `GZ_PARTITION`；链一次只能有一条，
  旧链共发 `/clock` 会把 RTF 量成 2.4。跑 ROS 的脚本不要 `set -u`——
  `source /opt/ros/humble/setup.bash` 会因 `AMENT_TRACE_SETUP_FILES` 未绑定而报错。

回退：`lio_eval.py` 与 `test_lio_eval.py` 是纯新增，`pio` 是新增子命令，删除即回到 D26 的
验收面；`point_lio_sim.yaml` 本次**只改注释**（`yaml.safe_load` 回读确认 `timestamp_unit` 仍为 2、
`time_diff_lidar_to_imu` 仍为 0.0），无行为变更；`a3` 的 verdict 判据未动。

---

## D32 点云用「gz sensor 插件 + 官方 Livox 角度表」做非重复扫描，替换规则网格快照

Context：旧仿真点云是 `gpu_lidar` 的**规则网格瞬时快照**（`width=1875` × `height=32`，一帧
所有点同一位姿渲染），与真车 MID-360 的**非重复 rosetta 扫描 + 逐点时间戳**严重不符——
`point_lio` 的 `avia_handler` 拿不到真实的 `offset_time` 分布，运动去畸变在仿真里被假数据
喂偏。这是早期为跑通整链做的有意妥协（与兄弟分支 `fix/point-lio-sim-timing` 的 D31 记录的
快照时间戳问题同源）。用户明确指出「仿真的点云没有吻合 Mid-360 的非重复扫描效果，与真车
严重不符」，要求在三个方案（A 真车 bag 回放 / B 角度表重采样 / C 移植 gz sensor 插件）里
选 **C** 落地。

Decision：

1. **新增 `diesel_sim_livox` gz system 插件，自持细网格 `GpuRays`，渲染线程进程内采样**。
   插件按官方 `mid360.csv` 角度表（800000 点 = 40 帧 × 20000，`line = i % 4`）逐点取方向，
   从 `GpuRays` 缓冲按方向采样深度，`rclcpp` 直发 `livox_ros_driver2/CustomMsg`。一帧 20000
   个方向、`offset_time = i × 5000 ns`（5 µs 网格 = 200k 方向/s）、`tag = 0x10`、`timebase`
   为帧首仿真时间。
2. **不用 `RayQuery`，唯一批量机制是 `GpuRays`**。源码取证：CPU 路径
   `Ogre2RayQuery.cc` 的 `ClosestPointByIntersection` 暴力遍历所有三角形无空间加速
   （场地 3511 三角形 × 200k/s ≈ 7 亿次求交/秒）；GPU 选择缓冲 `Ogre2SelectionBuffer.cc`
   的 `ExecuteQuery` 每射线一次整场渲染 + 回读。两条路都撑不住 200k 方向/s。
3. **网格取 2048×336，放弃 4096×672**。`GpuRays` 1st pass 面分辨率 =
   `clamp(next_pow2(max(hs, vs)), 128, 1024)`：1875×32 与 2048×336 都落 512²（1st pass
   代价同现状），4096×672 落 1024²（4× 代价）。进程内 bench：2048×336 单帧 update 17.78 +
   copy 1.25 ≈ 19 ms → 52.6 Hz（**5× 余量**）；4096×672 ≈ 85 ms/帧（否掉）。独立进程订
   `LaserScan` 的细网格 points/s 卡在 6.1–6.2M，**瓶颈是序列化 + IPC 不是 GPU**——进程内
   读缓冲绕开 2.75 MB/帧的 IPC，这是选「插件进程内采样」而非「插件发点云再桥接」的理由。
4. **同帧发两路话题**。`CustomMsg → /livox/lidar`（喂 `point_lio` 的 Livox 路径）+
   `PointCloud2 → /livox/lidar_points`（喂 `diesel_localization`，它只订 `PointCloud2`，
   `localization_node.cpp:191`）。两路用同一份采样点 / 仿真时间 / frame_id，保证同帧一致。
5. **诚实限制：单帧瞬时快照采样，不做帧内运动畸变的物理仿真**。一帧 20000 点在同一位姿
   渲染，`offset_time` 是按序号合成的良构时间戳。达成的是：真非重复角度 ✓、Livox 预处理
   路径激活 ✓、逐点时间戳良构 ✓；**不达成**帧内运动畸变的物理仿真（列为非目标）。
6. **命中率 ~10% 是场地属性，不是缺陷**。本场地墙高 0.42 m、雷达高 0.3 m，俯仰 ≤ +5°
   的方向仅占 24.4%，约 75% 方向朝上打空 ⇒ 一帧 20000 方向只出 ~2000 点。故验收口径
   （A13 的 a3_rate）是「采样率 200k 方向/s @ 10 Hz，出点数由环境命中决定」，**不要求
   200k 点/s**。

Reason：这条改动的验证价值在「点云保真度」而非「物理仿真」。官方角度表保证非重复图案
与真车一致（novelty 实测 0.963，规则网格会趋近 0）；进程内采样绕开 IPC 瓶颈，让 200k
方向/s 在软件渲染下也跑得动。把「点云长得像真车」和「定位能不能收敛」分开验——前者本仓
负责，后者是 `diesel_localization` 的算法问题。

Consequences：新增 **A13**（非重复扫描质量，`accept.py livox` 四子项 a1–a4），见 README §1；
**A1 改写**为 Livox 非重复 `CustomMsg` + 同帧伴生 `PointCloud2`；`model.sdf` 的 `gpu_lidar`
缩到 32×4 仅作渲染初始化触发器（IMU-only 实测不起渲染引擎），数据不桥接；`point_lio_sim.yaml`
切 `lidar_type=1` / `scan_line=4` / `timestamp_unit=3` / `point_filter_num=1`；假扫掠转换器
`ign_sim_pointcloud_tool`（`cloud_tool`）退役。**README A2（定位收敛）当前 FAIL**：忠实非重复
点云把墙面点从旧规则网格的 ~10000/帧降到 ~2000/帧，暴露 `diesel_localization` 在本场地
（7 m 见方、墙高 0.42 m，只有低俯仰打墙）的可观测性不足——`a2` 实测 `max_xy_err` 在
0.314 ↔ 0.690 间波动（阈值 0.30），均 FAIL，`last_state=DEGRADED reason="insufficient
observability"`。**这是跨仓定位算法的已知限制，主人已拍板接受为已知限制、先交付插件**
（不降 A2 阈值放水）。曾试 `points_per_frame=40000` 加密，`a2` 反而 `samples=0 last_state=LOST`，
已回退默认 20000。D31（快照时间戳 / `timestamp_unit` A/B）在兄弟分支 `fix/point-lio-sim-timing`
（PR #15 待合），本分支决策编号用 D32 自包含，合并时由主人协调编号。

实现与验证（2026-11-18）：

- 新包 `src/diesel_sim_livox/`：`pattern.hpp/.cpp`（纯核心：`PatternTable::LoadCsv` /
  `RangeGrid::Sample` 反深度双线性 / `SampleFrame`）+ `livox_mid360_system.cpp`（world 插件，
  `ISystemConfigure` + `ISystemPostUpdate`，渲染线程 `OnPostRender` 采样）+ `scan_mode/mid360.csv.gz`
  （6.5 MB）+ `test/`（pattern 34 断言 + 包断言）。角度约定经双箱标定与 `GpuRays` 一致
  （azimuth 从 +x 朝 +y CCW、elevation v 增朝上），无需修正。
- 整链回执（`ROS_DOMAIN_ID=98`、`GZ_PARTITION=livoxonly$$`、软件渲染）：
  `livox frames=25 points=48053 achieved_hz=9.90 dirs_per_frame=20000
  nominal_sampling_dirs_per_s=198020 offset_grid_ok=PASS novelty=0.963 offset_max_ms=63.04
  a1_nonrepeat=PASS a2_offset=PASS a3_rate=PASS a4_msg=PASS verdict=PASS`。
  `offset_max_ms=63.04` 只反映最后**命中**方向（高序号朝上打空），不反推采样率。
- `point_lio` 日志 `lidar_type:1`、IMU Initializing 100%、`/aft_mapped_to_init` 存在 ⇒
  Livox 预处理路径真激活（本决策核心目标）。`diesel_localization` 收云配准但持续退化
  （condition 4292–54817、点面约束 366–742），即上文 A2 受限。
- `a2` 复跑（同链 `--duration 40`）：`samples=5438 max_xy_err=0.690 max_yaw=5.422 lost=0
  last_state=DEGRADED verdict=FAIL`（另一轮 0.314/1.509，均 FAIL，跑跑不稳定）。
- A9 回归：`bridge_missing=none`（五条契约 ROS 侧均有对端；`lidar_points` 的 `ros_type`
  改 `CustomMsg`，`gz_topic` 指向触发器仅 schema 完整，`skip_ids` 恒含 `lidar_points`）。

回退：`diesel_sim_livox` 是纯新增包，删除不影响其余包；`model.sdf` 移除 model 级 plugin、
`gpu_lidar` 尺寸回 1875×32、`bridge.yaml` 的 `lidar_points` 改回 `PointCloud2`、`point_lio_sim.yaml`
回 `lidar_type=2` / `scan_line=32` / `timestamp_unit=2`、`localization_sim.launch.py` 恢复 `cloud_tool`
与 `cloud_topic=/livox/lidar`，即回到旧规则网格快照链路。

## D33 先验点云只采「场内看得见的面」：面级法线判据 + 采样高度裁剪

issue #17：原始 `make_pcd.py` 对分件 DAE 的顶面、侧面、底面**全部**格点采样，于是先验图里
含有场内雷达永远扫不到的面——每面 0.3 m 厚围墙的内外**两张平行面**（西墙 −0.300/0.000、
东墙 12.300/12.000、南墙 −0.300/0.000、北墙 8.300/8.000），以及所有分件的**底面**。

后果不是「点多了」这么简单：两面墙的残差在这条方向上几乎一样平（真解 0.011 m、假解
0.031 m），GICP 偏进「内面贴外面」的 0.30 m 假解后出不来，还报 `state=OK`、
`confidence≈0.90`。

**决策：三道判据叠加，全部离线、零新增依赖、整场 1.9 s。**

1. **面级判据**（`surface_visible`）。底面（法线 −z）直接丢；顶面（法线 +z）保留；
   竖直面沿法线外推 `PROBE_REACH = 0.12 m`，第一个非占据格落在场内 → 可见，落在场外
   或整段探不到空地 → 丢。0.12 m 取自 issue 作者的实测。
2. **采样高度裁剪**（`FIELD_SURFACE_Z = 0`）。侧面三角形的下沿落在围挡底面 z = −0.1，
   面级判据保留下来的侧面仍会在角落带进地面以下的点，逐点按场地平面筛一次。
3. **分层基准解耦**（`LAYER_ORIGIN = 0`）。`footprint_key` 的纵向分层原本用
   `VISIBLE_Z_MIN` 起算，改动高度阈值会连带改变整张图的纵向分布——两个常量必须是独立的。

**实测回执**（`diesel_rmul_2027_field` 官方 PGM，`--spacing 0.08`）：

| | 修复前 | 修复后 |
|---|---|---|
| 点数 | 102433 | 51396 |
| PCD 字节 | 1229370 | 616924 |
| `test_pcd_align.py` IoU | 0.9331 | 0.9335 |
| 召回 / 精确 | 0.9777 / 0.9534 | 0.9768 / 0.9547 |
| 场地平面以下点 | 38332 | 0 |
| 围墙外表面点 | 7345 | 682 |
| 耗时 | 1.9 s | 1.9 s |

**刻意不做的两件事，连同理由一起记下来，避免后人重复试**：

- **不追「围墙外表面清零」。** 残留的 682 点全部来自**顶面三角形（z = 0.4）的外沿顶点**：
  顶面法线朝上本来就该保留，而官方 PGM 的围墙占据格正是这 0.3 m 厚顶面的**俯视投影**，
  这批点与地图是对得上的。实测把它们按「贴外沿线」删掉后，墙顶点数掉 81%、
  IoU 从 0.9335 跌到 0.8871、召回跌到 0.9282——**删它们等于让点云偏离官方地图**。
  `test_pcd_align.py` 因此把外表面点数上限锁在 700：判据一旦被改回不裁剪会立刻变红。
- **不把逐点射线可见性设为默认。** 代码里保留了 `point_visible` /
  `--strict-visibility`（真视线检查，能连外沿点一起判掉），但纯 Python 下每点要扫全部
  站点，整场十几分钟，不作为默认路径。真要用请先解决向量化。

**回退**：`surface_visible` 一律 `return True`、删掉两处采样过滤、`footprint_key` 的
分层基准改回 `VISIBLE_Z_MIN`，再跑 `make_pcd.py` + `make_manifest.py` 即回到旧图
（sha256 会回到 `7915f37f…`）。改判据后必须同步 `test/test_pcd_align.py` 的三条断言。

## D34 A15 先建立可审计的物理真值采样戳与独立零噪声配置（进行中）

现有 `/sim/pose_info` 虽来自 Gazebo 而非定位算法，但桥接后的 transform header.stamp
可能是零；`accept.py pio` 会退回接收时的 `/clock`，只能作为历史 A12 口径，不能当作
A15 运动下的严格时序验证。Livox 插件已有 Gazebo ECM `worldPose(link)` 与该帧采样
`simTime`，故额外发布 `/sim/lidar_ground_truth` (`geometry_msgs/PoseStamped`)，
其 map/world 参考系位姿和两路雷达帧使用同一个仿真采样戳；测得的是物理引擎位姿，
绝不回读 point_lio 或定位输出。真值是雷达 link 位姿；以 profile 外参逆变换得到
base_footprint，不能把雷达安装偏移直接计入定位误差。IMU 单独由 gz 桥出，
仍需运行时验证它的戳单调且与此时间基一致。

A15 零噪声开关只在 launch 临时生成机器人 SDF，把已有 sensor Gaussian stddev 置零，
默认 false 且模型原件不变，保留历史 A2/A12 口径。`gpu_lidar` 是渲染触发器，
真正点云插件的 GpuRays 无额外随机噪声。物理真值与点云同戳也不能把合成的
逐点 offset_time 当成真实运动畸变（D32 限制不变）。

零噪声原始 bag `.dsh/experiments/noiseless-177` 复核 175 组 CustomMsg、PointCloud2
和 ECM 真值严格同戳同帧（点数相同），3537 帧 IMU 采样戳单调；这证明**输入关卡**，
不代表定位精度通过。五份既有算法输出 bag 的量化结果见 D36。

## D35 A15 录包时钟与回放发布者的唯一性（进行中）

录制由已有 ROS 2 Humble `ros2 bag record --use-sim-time` 实施，不再造自定义
存储格式；轨迹按 `/clock` 计算的仿真时间执行，拒绝时钟倒退。录制原始
`/clock`、`/livox/imu`、`/livox/lidar`、`/livox/lidar_points`、
`/sim/lidar_ground_truth` 与原 `/sim/pose_info`，同时保留基线状态/里程计作
诊断；每份 bag 写固定控制轨迹、代码提交、SDF/profile/点云模式哈希和运行域。
回放只选择五路原始话题，**禁止回放历史 estimator 输出**，且发现直播仿真
仍占用同名话题就拒绝执行。为避免 `--clock` 产生另一个发布者，回放直接选择
bag 内原 `/clock`；ROS2 Humble 版本已现场查证 `bag play --topics` 与 `bag
record --use-sim-time` 存在。实际 `ROS_DOMAIN_ID=177` 的零噪声原始 bag（`.dsh/experiments/noiseless-177`，
生成产物不入 Git）记录 `/clock=8842`、IMU=3537、两路雷达=175/175、
物理真值=175，真值净位移 **4.8048 m**、静止/运动段 gyro.z 标准差
`1.93e-13 rad/s`；元数据含类型与 offered QoS。`ROS_DOMAIN_ID=178`
回放五路输入均收到至少 3 帧，播放器退出码 0。后续五份已有算法输出 bag
的物理真值误差与 pose_valid 时间线见 D36；此处原始回放回执本身不证明定位精度。
首次误选
`ROS_DOMAIN_ID=247` 超 FastDDS 端口允许范围导致仿真节点退出，改用 177
隔离并按新分区重新验证，不将失败轮当作成功样本。

## D36 A15 单变量离线故障不篡改物理真值（进行中）

用 rosbag2_py `SequentialReader/Writer` 原类型、原 QoS 重写另一个 bag；
源 bag 原封不动。以首个物理真值的采样时刻为零点，默认窗口 [5,7) s，
明确提供随机种子与 IMU gyro.z 的 bias/noise 实验数值（**不是实车标定**）；
雷达断流同一时间窗同时删除 CustomMsg/PointCloud2，遮挡同时按雷达局部坐标
`x>0` 过滤两路点。/clock、IMU（雷达故障时）、物理真值完全保留。
初轮四种录包实测：IMU bias 400 帧、noise 400 帧，雷达断流删 40 帧
（两路各 20）、遮挡改 40 帧。状态/误差的数值只在重播算法输出也经记录后
报告；`replay_only:=true` 让定位 launch 不启动第二套 Gazebo/桥以免污染输入，
回放前遇任何同名直播发布者直接拒绝。恢复时序绝不从脚本退出码推断。

现有 `.dsh/experiments/{baseline-179,lidar-drop-eval-180,imu-bias-eval-181,
imu-noise-eval-182,lidar-occlusion-eval-183}` 五份结果 bag 经本轮脚本与各自
原始物理真值 bag 重算：基线 point_lio 位移轨迹 `170` 帧、max XY `0.05425 m`，
定位有效姿态 `829` 帧、max XY `3.7225 m`（尚无可宣称通过的无故障精度基线）。
IMU bias/noise 和遮挡各有 20 帧故障窗口里程计样本；断流窗口仅 1 帧，
因此**窗口内漂移 NOT_MEASURED**，绝不能报 0。断流结果 bag 的窗口外
point_lio max XY 竟达 `419.0783 m`，属于必须排查的异常，不因窗口内一帧
误差 `0.0313 m` 就算故障精度通过。断流的定位 `pose_valid=false` 首见
`26.024 s`，比窗口起点迟 `2.020 s`，该 bag **无观测到的后续恢复**；
其余故障 bag 未在各自故障起点之后观测到 `pose_valid=false`，不得捏造恢复延时。
这些是既有 bag 的离线结果，未为其追加新仿真回放。A12 的原判据不改：
从零噪声基线 bag 按首帧刚体对齐、首真值时刻后 [3,13) s 运动段复算
99 帧 max XY `0.0478861 m`、max yaw `0.332921°`，真值轨迹 `4.80476 m`，
可与原阈值 `0.05 m`/`0.5°` 和 `1.0 m` 最小位移对照；
**此离线复算不是运行原 `accept.py pio` 在线门禁**。A2 的原判据
`10 s` 内误差 `<0.30 m`、`<5°` 不改；基线既有录包定位最大 XY
`3.72251 m`，故不能据此宣布 A2 通过，且在线收敛时序/朝向仍待原门禁
核验。三个涉及的 ROS 包 `colcon build` 成功；仓库文件卫生、目录同步、
依赖方向门禁通过，`ruff`、`black` 针对受控源码通过。CI 自检在只含跟踪文件
的隔离副本五项故障注入及干净基线全通过；原工作区存在用户未跟踪的
Ignition 源码档案，其进入自检复制和全仓扫描会污染结果，未修改/删除档案。
候选消费接口未提供、实车 IMU 噪声/偏置标定缺失，不从模拟数值推断实车能力。

`compare()` 使用独立 source bag 真值时曾漏传 profile 的雷达到车体外参，
因此发生 `TypeError` 且不会产生有效比较报告。本轮修复并增加同包/独立源
两个报告路径的行为单测；27 项 I3 单测通过。修复只影响评估转换，不改原始
数据、既有 A2/A12 阈值或算法参数。

复现命令（先 `source /opt/ros/humble/setup.bash`、`source install/setup.bash`，
使用空闲的合法 `ROS_DOMAIN_ID`，并确保对应输出路径不存在）：

```bash
ros2 launch diesel_simulation_bringup simulation.launch.py experiment_zero_noise:=true
# 另一终端，同样加载 overlay 与 ROS_DOMAIN_ID；无 Nav2/其他 cmd_vel 发布者
ros2 run diesel_simulation_bringup imu_experiment.py record .dsh/experiments/new-baseline
ros2 run diesel_simulation_bringup imu_experiment.py check .dsh/experiments/new-baseline
# 退出 live 仿真后在另一隔离 DDS 域运行；不得同时启动相同话题发布者
ros2 run diesel_simulation_bringup imu_experiment.py compare .dsh/experiments/new-baseline --output .dsh/experiments/new-eval
ros2 run diesel_simulation_bringup imu_experiment.py inject .dsh/experiments/new-baseline --output .dsh/experiments/new-drop --fault lidar-drop --start 5 --duration 2 --seed 0
ros2 run diesel_simulation_bringup imu_experiment.py compare .dsh/experiments/new-drop --output .dsh/experiments/new-drop-eval
```

`compare` 严格使用输入 bag 的物理真值，生成既有算法输出与状态指标；
`report` 单独检查同包输出，故障输出跨包比较需走 `compare`。未验证的候选算法
没有接入，实车噪声参数必须实测校准。

## D37 — 在线 A2/A12 量具同戳真值返工（2026-11-27）

在线首验使用默认 `x:=6.0 y:=4.0`：`ready` PASS，A2 70 s 最大
XY `0.659 m`、yaw `5.352°` FAIL；原 `pio --duration 12` 真值走
`1.351 m`、运动段最大 XY `0.0592 m` FAIL。原 `accept.py` 从
`/sim/pose_info` 的零 `header.stamp` 回退到**收到时**的 `/clock`，
运动真值的采样时刻因此不可信；离线 bag 的 `0.0478861 m` 不能代替
在线门禁。

取舍：不修改 A2 `<0.30 m` / `<5°`、A12 `≤0.05 m` / `≤0.5°`
与最小 `1 m` 原判据，也不改 diesel_localization/point_lio 参数。
验收节点订阅已由 Gazebo 插件按扫描采样时刻打戳的
`/sim/lidar_ground_truth`，复用机器人规格中 `base_footprint→front_mid360`
外参反算基座位姿；零戳、错误世界帧、乱序、非有限位姿/坏四元数拒绝，
绝不从接收时钟伪造精度。10 Hz 物理真值常晚于同戳的 odom 到达：
`pio` 暂存原 stamp 和阶段，等下一真值帧后才插值；不外推，窗口外样本
计入 `unaligned`。这只修**测量**，不是定位精度调参。

同一 shell 同域启动全链并跑验收以免沙箱跨命令 DDS 通信伪影：
`ROS_DOMAIN_ID=197`、`navigation_sim.launch.py headless:=true` 默认起点，
`ready --deadline 90` PASS，`a2 --duration 70` 回执
`first_ok_delay=0.00`、`samples=34684`、最大 XY `0.630 m`、
yaw `5.055°`、最终 `DEGRADED / insufficient observability`，
**原 A2 仍 FAIL**，不能用更正量具声称定位修复。`ROS_DOMAIN_ID=198`
将起点移至干净走廊 `x:=1.0 y:=2.0 yaw:=0.0` 后，第一次 `pio`
只有一帧已配对、139 帧到达时尚无下一物理真值，结果
`NO_ALIGNED_SAMPLE` FAIL；上述等待插值修复后必须重新在线运行，
不可把空样本当成功。延迟配对后在 `ROS_DOMAIN_ID=199` 相同开阔走廊、
同一原 `pio --duration 12` 复测：`ready=PASS`；`samples=138`、
`unaligned=0`、`truth_path_m=4.457`、`truth_timebase=lidar_acquisition_header`，
运动段最大 XY **`1.0910 m`**、yaw `0.433°`，结果 `MEASURED`
但 **A12 仍 FAIL**。这次是同戳真值的实测漂移，不能用旧零噪声 bag
或接收时钟 0.04789 m 的离线数掩盖。原默认噪声与该坐标的环境是本次
条件；尚未隔离定位噪声、初始化和场景可观测性造成的各自贡献。
日志 `.dsh/a15-navigation-accept-{197,198,199}.log`。

## D38 — A2/A12 扩围诊断：噪声不是单因、快照时间与 A13 契约冲突（2026-11-27）

用户确认扩大上游排查范围（任务 `SIM-UPSTREAM-REPAIR-20261127` v1）；
`navigation_sim.launch.py` 原本没有将已经存在的 `experiment_zero_noise`
从导航传给定位→仿真层，现补默认 `false` 的透传并加静态正反向回归。
不修改原机器人 SDF 或 A2/A12/A13 门限。全部在线试验使用
`x:=1.0 y:=2.0 yaw:=0.0`、同一控制顺序 `ready --deadline 95` →
`a2 --duration 70` → `pio --duration 12`、同一源码与起链方式，
每轮隔离 ROS domain 和 Gazebo partition，使用同戳物理真值与逐帧严格插值：

| 域 / 唯一输入变量 | A2 70 s (XY / yaw) | A12 真值行程 / 最大运动 XY / yaw | 原门禁 |
|---|---|---|---|
| 201 / 默认带噪 | 0.202 m / 4.826° | 4.516 m / 0.2354 m / 0.342° | A2 PASS，A12 FAIL |
| 202 / 仅 SDF 噪声 stddev=0 | 0.092 m / 0.734° | 4.516 m / 4.4064 m / 37.825° | A2 PASS，A12 FAIL |
| 203 / 默认带噪，仅插件逐点 offset 归零（诊断） | `ready=FAIL`，最终 LOST | 未执行；没有资格报告 A2/A12 | 未测量 |

201/202 的配对样本为 140/141，`unaligned=0`，因此不是空样本
或无真值伪影；A2 在不同运行/起点曾 FAIL（D37），这两轮 PASS
不证明跨场景稳定。域 203 的 `ready` 最终因
`no valid registration during initialization` 失败，虽因早退
没有后续门禁，但反证「只改 offset 就能简单修好」这一假设。
**全零 offset 同时违反 README A13 的严格递增、5 µs 网格与覆盖
[80 ms,100 ms) 公开契约**，故试验结束已撤销源文件和测试改动，
并重新构建恢复原二进制；不将诊断变体伪装为修复。

定位上游版本另有独立差异：运行工作区 `diesel_ws` 的
`diesel_localization` 是 11 月 12 日源码/安装二进制（仓提交
`f48cbaa`），另一个 `diesel_localization` 仓在 11 月 17 日已
修复不可观方向投影误吞 odom 的 D62（提交 `d4bee6e`）；
D62 在**较早、不同的雷达实现**上对父/修二进制 A/B 已证明
前进量 10%→98%，但不能把它的旧数值冒充此次 Livox 插件的
在线 A2/A12。point_lio 在本次 `/aft_mapped_to_init` 仍直接失败，
单换定位二进制不会修复 A12。当前插件以一帧 `worldPose` 和单次
GpuRays 渲染生成整帧点，却给点标注 0…100 ms 逐点采集时间；
point_lio 按 `curvature` 推进滤波的实现见
`diesel_ws/src/pb2025_sentry_nav/point_lio/src/laserMapping.cpp`。
若要同时保持 A13 的原始时间契约和 A12 的精度，需要实际随时间
采集/渲染或经确认的仿真专用算法语义，不可未经需求决策偷换 A13。
日志 `.dsh/a15-ab-noisy-201.log`、`.dsh/a15-ab-zero-202.log`、
`.dsh/a15-snapshot-noisy-203.log`；域 201/202 的启动插件哈希为
`b6d11c5b7ed08ca5a07fb07602780de3fc00fb41afa9d43fe55b9147d50eb669`，
域 203 诊断插件为
`d012c255cf0a0a38581bf7b4e261ada5d482ec0e633932b9e29d30bbc76944a8`，
实验结束已恢复原哈希。数值受起链随机性影响，单轮数据不作统计保证。

## D39 — 文档职责与历史回执的阅读路径（2026-11-28）

README 是唯一需求来源，保留 A0–A15 原验收数值；修正“真实扫掠”误称：
当前插件只有非重复**方向**、帧内单姿态快照和合成逐点时标（D32/D38），
故旧链 D31 或一次静止 A2 PASS 不证明当前运动 A12 通过。
`plan.md` 顶部只放可恢复的 A15/扩围工作和未达标门禁；旧里程碑的
重复命令、回执移到 D 编号/Git 可追索的短索引，不删除旧阶段独有取证。
`tree.md` 保留完整逐文件镜像供 CI 校验；包内场地说明将旧 Jazzy/Harmonic
命令标为迁移史料，Livox 表说明同时陈述 Mid-360S 尚未经证实的限制。
A2/A12/A13 的原阈值和旧回执的来源、日期、适用传感器保持不变；
本次文档整理不构成新的在线验收、算法修复或旧 PR 状态更新。

## D40 — 机体系 TF 单一来源与 RViz Fixed Frame 取雷达帧（2026-11-29）

**决定**：
- `base_footprint -> front_mid360` 与 `base_footprint -> body` 两条静态 TF **只由
  `launch/simulation.launch.py` 发布**（`_static_tf` / `_body_frame_actions`）；
  `launch/localization_sim.launch.py` 删掉自己那两份（原 `lidar_tf` / `body_tf` 节点），
  只把 `body_tf` 开关透传给 include，故障注入路径不变。
- 雷达装位继续只取自 `config/robots/sentry.yaml` 的 `lidar.pose`，`_static_tf` 不写字面量（D29）。
- `rviz/sim.rviz` 与 `rviz/tune.rviz` 的 `Fixed Frame` 由 `map` 改为 `front_mid360`。
- 门禁拆成两半：新 ctest `simulation_sim_tf`（`test/test_simulation_sim_launch.py`）守
  「仿真链必须发两条、装位取自规格」，原 ctest `localization_sim_tf` 改守
  「定位链不再重复发同一对父子、`body_tf` 开关仍在」。

**理由**：
- 只起 `simulation.launch.py` 时 TF 树里根本没有机体系：本文件原先一个
  `static_transform_publisher` 都没有，机体系全靠定位链补。`robot_state_publisher` 又是
  以 `arguments=[robot.sdf]` 起的（ROS 2 只吃 URDF），所以静态 TF 是唯一来源。
- RViz 的 Fixed Frame 写 `map`，而 `map` 只由定位/Nav2 链发布。症状是整屏空白却
  不报错——实测 `ros2 topic hz /livox/lidar_points` 稳定 8.78 Hz、话题全在，
  唯独 `tf2_echo base_footprint front_mid360` 报
  `Invalid frame ID "base_footprint" passed to canTransform argument target_frame`。
  取 `front_mid360` 是因为它在纯仿真链里必然存在（雷达装在本车上）。
- 两条 TF 必须同源：分别发会让 tf2 收到同一个 child 的两个父，拆成两棵互不相连的树
  （D25 已实测 `Could not find a connection between 'base_footprint' and 'body'`）。

**顺带修掉的既存偏差**：`test/test_tune_configs.py` 仍断言点云话题是 `/livox/lidar`，
而 `c5a7514` 起两份 rviz 已改为 `/livox/lidar_points`（D32 后 `/livox/lidar` 是 CustomMsg，
RViz 的 PointCloud2 插件读不了）。用例跟着改，不改配置——配置才是现行口径。

**同批核实但不改的结论**（避免下次重复排查）：
- 「车体拖到半空不下落」不能由模型 SDF 解释：无界面 Fortress 实测旧模型与改造模型
  落地后都是 `chassis z=0.075`、`front_mid360 z=0.2046`，两版都受重力。
- 「下落极缓慢」是渲染链拖慢墙钟：`/world/rmul_2027/stats` 按 iterations 折算，带
  Sensors 插件约 1.0× 实时因子，去掉传感器纯物理约 9.5×，物理本身没有被限制。
- 未改动 `model.sdf`：雷达实际比 `lidar.pose` 的 z 低 7.5 cm 这一既存偏差仍存在，
  单独评估，不在本次范围。

见 D41：本轮实测发现雷达高度与场地规格矛盾，已按「SDF 为唯一几何来源」修正。

**未覆盖（本仓无可用 GUI 环境）**：宿主 `nvidia-smi` 报 driver not loaded、无 `/dev/dri`，
Gazebo GUI 报 `Failed to create OpenGL context`，所以「窗口里点云真的可见」只能靠
TF 与话题的静态取证，需在有 GPU 的机器上补一次。

**另一处环境坑（写进文档省下一次排查）**：用户 shell 是 zsh，`source /opt/ros/humble/setup.bash`
在 zsh 下 `BASH_SOURCE[0]` 为空，会去当前目录找 `setup.sh` 并报「没有那个文件或目录」；
zsh 下要用 `setup.sh` / `local_setup.sh` 后缀版本。

## D41 — 雷达装位以地面基准为绝对高度，几何 TF 由 SDF 单一推出（2026-11-29）

**决定**：
- `models/diesel_sim_robot/model.sdf` 两个 link 的 `<pose>` 一律按**相对 `base_footprint`
  地面基准的绝对装位**书写：`chassis` 给 `0 0 0`（落地后中心稳定在 0.075 = 车体半高，
  与碰撞 box 自洽），`front_mid360` 给 `0.08 0 0.27962`（高于 200 mm 高地、低于 270 mm 隧道顶）。
- 几何链 `base_footprint -> chassis -> front_mid360` **只由 `robot_state_publisher` 从 SDF 推出**；
  `simulation.launch.py` 只补一条 SDF 里不存在的 `base_footprint -> body`。
- `sentry.yaml` 的 `lidar.pose` 保持 `0.27962` 不变——它现在与物理一致，不再是「配置口径」。

**为什么必须改**（实测，不是推导）：
- Humble 的 `robot_state_publisher` 经 `sdformat_urdf` **直接吃 SDF**（早前"rsp 只吃 URDF"的判断
  是错的）。实测它发布两条静态变换：`base_footprint -> chassis` z=0.075、
  `chassis -> front_mid360` z=0.20462，合起来 URDF/TF 世界里雷达在 0.27962。
  而 gz 物理里 `front_mid360` 的实际世界高度只有 **0.20462**——TF 与物理差 7.5 cm。
- 根因：SDF 里 `front_mid360` 的 pose 在 Fortress 中被解成相对 `base_footprint` 的绝对装位，
  而 0.27962 当年是照「相对 chassis 的偏移」写的，于是落到地面后雷达比 200 mm 高地还低。
- 改后实测（无界面 Fortress，独立 spawn 并读 `/world/<world>/pose/info`）：
  `chassis` z=0.07500、`front_mid360` z=0.27962，与 `sentry.yaml`、上游
  `parameters.json` 的 279.62 mm 三层一致；TF 链 0.075+0.20462 仍是 0.27962，不再矛盾。
- 同一次排查还纠正了两条**错误结论**：(a) 「根 link 无质量导致整车 kinematic」——旧模型与
  改造模型实测都受重力落地；(b) 早前推算的「底盘中心 0.095、雷达 0.3746」口径整体错误，
  以 `pose/info` 实测为准。

**风险与代价**：雷达抬高 7.5 cm 会改变扫描平面——A2/A12/A15 的历史回执与新回执不能直接
比大小，重测前必须视为不同量具。已知 `chassis` 若保留 0.075 会叠加成 0.15，故给 0。

**遗留**：`base_footprint` 是空壳根 link，`kdl_parser` 会报
`The root link base_footprint has an inertia specified in the URDF` 警告（kdl 不支持带惯量的根
link）。当前不影响发布，是否补一个零质量 dummy 根另议。

## D60 `map_server` 必须留在根命名空间，且与自己的 lifecycle manager 同进同出

<!-- lint: allow-long-lines -->
Context：D27 把 Nav2 整栈推进 `/diesel/sentry` 时，`map_server` 是与
`lifecycle_manager_map` **分开声明**的两个动作（前者挂了 `namespace=robot_namespace`，
后者漏挂）。症状是全场最难查的一类：Gazebo 里场地、机器人、点云全部正常，RViz 的
`Map` 显示项只是**空白**——没有报错、没有 warning 级别的日志，`/map` 零发布。
同一时刻 `map_server` 那台永远停在 `unconfigured`，因为 manager 去
`/map_server`（根）上找它，那里没有节点。

Decision：

1. **地图是跨机器人共享资源，`/map` 留在根命名空间**。`map_server` 不挂
   `namespace`，`topic_name` 写**绝对名** `/map`（D27 第 3 条同一口径：跨边界话题
   写绝对名，别让读的人靠命名空间去推）。多机同场时先验图只有一份，各机的
   costmap 都订它。
2. **`map_server` 与 `lifecycle_manager_map` 同进同出**。manager 也留在根，且
   `node_names` 写全名 `/map_server`——lifecycle 是**按全名**找节点的，写相对名
   `map_server` 时 manager 会用自己的命名空间去补前缀，两者一旦分开就必然错配。
3. **用真装配的回归钉住它，不写静态断言**。「命名空间对不对」在全名上才看得出来，
   而 `ast` 只能看到 `namespace=...` 这个关键字存在与否——D27/D28 那种静态断言
   在这里恰好会「通过」。`test/test_navigation_sim_launch.py` 因此**真的执行**
   `generate_launch_description()` + 装配函数，按 launch 自己的
   `PushRosNamespace` / `prefix_namespace` 规则展开全名，再断言：发布者在根、话题是
   `/map`、manager 的 `node_names` 逐字命中，且这一对仍与 Nav2 同处一个受
   `start_nav2` 控制的 `TimerAction`（`map_server` / `lifecycle_manager_map` 是
   `TimerAction` 的同级动作，Nav2 是其中的 `GroupAction`——**两者不在同一个容器里**，
   所以断言写的是「同一个 launcher」，不是「同一个 group」）。

Reason：这条链的失败模式是「静默」，且症状（RViz 空白）与「话题名笔误」「地图文件
缺失」「Fixed Frame 不对」几乎无法区分，靠肉眼和日志都定位不到。只有把「节点全名」
这一层写成断言，才不会在下一次改 launch 时重演。

Consequences：
- 新增 ctest `navigation_sim_map_namespace`（`colcon test` 即跑，不需要起仿真，
  但需要 `launch`/`launch_ros` 可导入）。**这条用例自己备环境**：同目录
  `test/conftest.py` 在收集前发现缺 `launch_ros` / `diesel_sim_tools`，就
  source `/opt/ros/humble/setup.bash` 后把整个进程重跑一次（`REEXEC_ENV` 防递归，
  退出码取子进程的），因此裸 shell 里直接 `pytest` 也能跑。两个坑记在这里：
  ① 这个判定**不能**写在用例文件里——pytest 是收集阶段才 import 用例文件的，
     那时 `pytest_configure` 早已触发完，写在里面的钩子永不执行且不报错；
  ② 只 source 发行版、**不** source 工作区 `install/setup.bash`——后者会把本包解析到
     `install/` 下的旧副本，于是测的是别处的代码而不是仓库里的这一份（ament 的 share
     查询在用例里另行桩掉）。
- `test_tune_configs.py` / `test_navigation_sim_tf_remap.py` 一直是 argparse 式脚本，
  `pytest` 收集不到用例，导致「跑一遍 pytest」在用例数为 0 时也算通过。两份各补了
  一个与 `main()` 同口径的 `test_*` 入口。
- `rviz/tune.rviz` 的 Nav2 话题必须带 `robot_namespace` 前缀：`/diesel/sentry/global_costmap/costmap`、
  `/diesel/sentry/local_costmap/costmap`、`/diesel/sentry/local_costmap/published_footprint`。
  写成根上的 `/local_costmap/costmap` 时 RViz 订阅一个不存在的绝对名，同样静默空白
  （`test_tune_configs.py` 现在会从 launch 里 `ast` 读出 `robot_namespace` 的默认值，
  把这三条全名一起钉住；换机器人改 launch 默认值时若忘了改 rviz，这个门禁会失败）。
- 代价：换 `robot_namespace` 默认值时，`tune.rviz` 里这三条要跟着改（门禁会提示，
  不会静默）。实机若整栈在根命名空间（`robot_namespace:=""`），rviz 这三条要回退成
  根上的相对名——目前实机用 `sim.rviz`，不受影响。

## D61 浏览器观测复用导航栅格与定位状态

A14 使用独立的 Humble 节点和回环 HTTP。地图变更时传输一份栅格，平时传输位姿与就绪快照。
本地入口默认端口 18777，便于与参考项目的 8765 同时使用。地图和地图服务状态取全局名称，
定位、动态 TF 与 Nav2 状态使用机器人命名空间。墙钟用于识别仿真停推，动态 TF 必须能在共同
仿真时刻查询。仿真时钟回拨后淘汰旧地图与动态状态，并重新订阅持久地图。

全局和局部代价地图的静态层都显式订阅 `/map`。此前两处采用默认的相对话题名，展开后是
`/diesel/sentry/map`。这会让网页收到导航栅格，但 Nav2 的静态层仍没有地图。

## D62 浏览器通过 Nav2 Action 操作仿真

HTTP 线程只读取快照和排队命令，ROS 执行器串行处理目标。预览用 `ComputePathToPose`；确认后才
使用 `NavigateToPose`。地图版本与任务 ID 校验阻止过期预览执行。地图回拨或替换使预览失效，并向
已提交目标请求取消。取消面板以 Action 终态为准。运动入口要求有效地图、定位、同一仿真时刻的 TF、
激活的 Nav2 和独立物理真值；静态代价地图几何应与 `/map` 一致。

验收通过固定用例名调用 `accept.py`，局部收集输出与进程退出码。网页导航和验收互斥，避免 A3
和手工目标彼此覆盖。A3 超时或收到网页进程的停止请求时向自己的 Action 发取消。浏览器不直接发布
底盘速度。

## D63 对称导航开口与场地显示

D16 原先只对红方开放段作导航派生。两侧现用同一份场地尺寸与中心对称规则。运行时确认官方图的
顶板投影在 X 方向多留了最多一列边缘像元，封住已清的通道，导致 Nav2 绕行。派生范围沿 X 各补一列，
Y 方向只纳入格中心落在开放段的像元。红蓝原图边缘占据数量不同，实际各清 481 / 512 格。
逐格核对 0.150 m 剖面为空。官方 PGM、定位 manifest 和 A3 西北采样窗口沿用现有版本。

场地显示从 Gazebo 模型 SDF 解析共用的碰撞和视觉网格。俯视用最高可见表面的材质和原始贴图，
高度剖面按每格中心沿 Z 轴与网格求交，合并同一面的重合交点，再用表面方向判定实体内部。
剖面范围止于最高围挡，交点和图片缓存由浏览器服务持有。显示层与导航层按 `map` 的分辨率、
范围和原点对齐，目标校验与路径规划继续使用 ROS `/map`。

## D64 浏览器目标确认与仿真状态换代

确认键同时校验当前表单与预览的 XY 和朝向。穿隧道验收会移动底盘，开跑时作废已有预览。
仿真时钟回拨或导航地图换代时，浏览器向自行启动的穿隧道验收进程请求取消，并等进程退出后
才解除互斥。回拨也会中止同一时间线上的其他浏览器验收。后端进程每次启动都有新的会话标识，
用于丢弃旧场地图片和切片请求。页面状态轮询与命令响应共用一个更新入口，过期响应不覆盖当前状态。
Navigation Action 进入终态时清除上一条距离反馈。

## D65 浏览器仿真测试的包边界

栅格生成与场地网页共用 `diesel_sim_tools.map_geometry` 提供的 PGM 读取和隧道开放段坐标。
仓库源码中的 `make_nav_map.py` 直接读取同一份库，保留尚未构建工作区时的派生地图入口。

`diesel_simulation_web` 安装网页后端和静态资源。导航 launch 从该包启动节点，并通过
`profile_share` 和 `accept_executable` 提供配置共享目录与已安装的验收脚本。
网页包对启动包无反向包依赖。原 `ros2 run diesel_simulation_bringup browser_nav.py` 入口
负责提供相同配置，仍可直接附着。场地图与导航栅格的联合测试留在拥有派生地图的启动包。
