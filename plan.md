# plan.md — 计划与进度

> 状态：`[x]` 已完成并有可追溯回执 · `[~]` 进行中 · `[ ]` 未开始。
> 任意时刻中断后从这里恢复。旧阶段回执均保留其当时版本，不覆盖顶部当前断点。

## A14 独立网页包（D65）

- [x] 抽取共用场地栅格与开口几何。直接运行源码重新派生，PGM 字节与 YAML 内容一致。
- [x] 拆出网页包并接入整链启动和原有附着入口。
- [x] 在 WSL Ubuntu 22.04 从干净检出构建 6 个 ROS 包。普通安装和符号链接安装均识别
      新旧两个网页入口，三个启动文件均能解析。安装后的地图工具生成的 PGM 和 YAML 与基线逐字节一致。
- [x] 整链联调。Gazebo 同命令创建 3D 窗口，网页返回彩色场地、两个隧道、512×352 导航栅格、
      5 个有效高度切片和 3 个无效高度响应。真实 Nav2 路线预览、确认成功、执行中取消均通过。
      地图外目标、过期地图版本及导航期间启动验收均被拒绝。网页发起 `ready` 并收到退出码 0。
- [x] 附着和无导航联调。旧入口在已有仿真中附着并显示场地及就绪诊断，只读模式拒绝操作。
      `--web --no-nav` 可无界面启动，场地图层可用，无导航地图时仍拒绝操作。
- [x] `colcon` 共 25 项通过，含网页后端 10 个用例及场地图层 4 个用例。文件卫生、目录一致性、
      依赖方向、门禁缺陷注入、Ruff、Black 和 JavaScript 语法通过。

范围外记录

- 单独运行文档追踪 pytest 时，4 个反例通过，仓库断言因历史决策 D42–D59 缺失失败。对 `dev`
  基线 `d5f2145` 单独运行同一检查可复现。现有 CTest 直接执行 pytest 文件，未运行其中的断言。
- 首次隔离联调的 Nav2 `controller_server/change_state` 服务响应超时，网页诊断保持未就绪。
  使用默认 ROS 发现配置换隔离域复测后 Nav2 成功激活并完成上述联调。

## A14 浏览器验收复测（D64）

- [x] 修正预览后修改表单仍能执行旧目标，以及时钟回拨、导航地图换代和网页服务重启时的
      旧任务与图层状态。Action 结束后清除残留的距离反馈。
- [x] Gazebo GUI 与网页同次启动。浏览器实测占据叠加、输入 0.260 m 看顶板、在剖面上
      点击坐标预览、编辑后禁止执行旧路线、重新预览并确认成功、取消预览和运行整链就绪验收。
- [x] 在线 API 复测 0 / 0.150 / 0.260 / 0.280 / 0.420 m、非法高度、地图外及占据目标、
      过期地图版本、执行中取消、验收互斥和仿真暂停恢复。导航栅格换代使浏览器 A3 收到
      Nav2 的 `CANCELED` 并返回退出码 1。仿真时钟回拨后正在执行的 A2 退出且网页拒绝运动。
      在同一端口先后启动两个只读会话，验证了会话更新和控制请求被拒绝。
- [x] 本机 5 个 ROS 包构建、25 项回归通过。浏览器节点和任务定向测试 9 项、场地图层定向测试 4 项通过。
      Python 格式、JavaScript 语法、文件卫生、目录一致性、依赖方向和门禁缺陷注入通过。

本轮非浏览器功能验收记录（WSL Ubuntu 22.04，浏览器以外的代码沿用基线）

| 口径 | 结果 |
|---|---|
| A0、A6、A8、A9 | Gazebo 世界加载并显示。整链就绪回执通过，桥接预期端点无缺失，装配静态门禁通过。 |
| A1 | 原始包有 163 组同戳的 CustomMsg、PointCloud2 与真值。IMU 3305 帧，仿真时间 200 Hz。较长采样的扫描帧率 9.89 Hz。 |
| A2 | 默认起点和开阔走廊均 PASS。最大 XY 分别 0.085 / 0.101 m，最大偏航误差 0.481° / 0.707°。 |
| A3 | 按 README 从默认起点运行，约 240 s 超时。当前 `accept.py` 用反向 TF 计算开口命中，`cross_samples=0` 本身不足以判定实际穿越。浏览器另行验证了真实的接受、成功、取消和失败返回。 |
| A4、A5 | 单字节篡改被拒绝加载，地图节点进程由测试超时停止。点云投影 IoU 0.9335。 |
| A7 | 已核对第三方归属说明文件。 |
| A10、A11 | 固件握手 Active，错误帧 0。停固件后上位机在 509 ms 判定断开，A11 脚本按 540 ms 容差通过。另停上位机桥后独立真值仍移动约 0.157 m，A10 的双向停止门槛未通过。 |
| A12 | 开阔走廊实测真值轨迹 0.670 m，低于 1.0 m。运动段 XY 0.0531 m、偏航 1.345°，均超门槛。README 的纯仿真启动命令也未启动 point_lio。 |
| A13 | 脚本两组报 PASS。短组最大偏移 61.80 ms 仍通过，现有计算把 80 ms 下限写成了 8 ms。独立录包逐帧测量中，163 帧仅 74 帧的末点落在文档区间。 |
| A15 | 零噪声录包与四类故障注入均完成，基线及四类输入均可回放。真实轨迹约 0.78 m，五组回放定位精度均为 `NOT_MEASURED`。雷达断流窗口仅一条里程计样本，无法量化窗口内漂移。 |

另外，README 的导航栅格派生命令遗漏必填的 `--parameters`。手工运行 `test_doc_trace.py` 报告
基线已经存在的决策编号 D42–D59 缺口。当前机器未找到 `clang-format`，C/C++ 专用格式项未执行。

## A14 彩色场地、高度剖面与双隧道（D63）

- [x] 再生红蓝导航开口并通过地图回归。红方清 481 格，蓝方清 512 格，逐列检查连续通行。
      所有被清像元在 Gazebo 的 0.150 m 剖面为空，支承保留。
- [x] 从 Gazebo 场地材质生成彩色俯视图及碰撞剖面。两侧开口、顶板和支承回归通过。
- [x] WSL Ubuntu 22.04 原样运行 `sim_up.sh --web --gui`，Gazebo 窗口与默认端口 18777 同时
      启动，网页导航链就绪。实测彩色地标、滑块、数字输入、占据叠加，25 项回归通过。
- [x] 两侧用 Nav2 `ComputePathToPose` 检查，规划各有 14 点落入开口，支承在实时导航图中为占据。
- [x] 复核物理真值。红方测试从 x=4.246 m 到最小 x=3.249 m，采到 18 个开口内真值点，
      随后定位退化，测试在未抵达目标时取消。蓝方入口局部定位初始化超时，单独测试物理直行时两端
      均能进入开口，限时内未穿完整段。
- [ ] A3 运动验收和蓝方端到端导航仍待定位及底盘运动排查。

## A14 浏览器仿真测试（D61/D62）

- [x] 迁入地图、位姿、TF 和生命周期状态页面，保留仿真时钟回拨和地图失效处理。
- [x] 全局和局部代价地图的静态层显式订阅 `/map`，加入 D60 装配回归。
- [x] 接入 Nav2 路线预览、确认执行、请求取消和 Action 结果。网页绘制定位与物理真值轨迹。
- [x] 接入 `ready`、`a2`、`a3`、`livox` 及 `sim_up.sh --web`，导航与验收任务互斥。
- [x] WSL Ubuntu 22.04 构建 5 个包，`colcon test-result` 24 项通过。Windows Edge 实测渲染
      512 × 352 地图和就绪诊断。全局、局部静态代价地图都订阅 `/map` 并接收完整栅格。
- [x] 测试页启动 `ready` 并收到 `PASS`。Nav2 对到达容差内的目标返回 `SUCCEEDED`；另一条已
      开始执行的任务收到 `CANCELED`，控制器记录已停止。旧地图和越界目标被拒绝。
- [x] 网页运行 A3 后显示真实失败，`TIMEOUT`、239.95 s、`cross_samples=0`，退出码 1。
- [ ] 穿隧道的运动验收仍需排查。另一个 0.36 m 短程目标在 45 s 内仍处于执行中，
      所以容差内的 `SUCCEEDED` 只用于核对 Action 结果传递。

## 当前断点（2026-12-01，解 PR #19 与 `dev` 的合并冲突）

分支 `fix/sim-gravity-kinematic`（#18 之上叠 D40/D41）在 2026-12-01 合入 `dev`
（`0dfad50`，含 PR #20 / D60），解三处冲突：`decision.md` 的编号段、`plan.md` 的
断点与复现入口、`test/test_navigation_sim_launch.py` 的同名（`dev` 那份是 D60 真装配
回归，本分支那份 A15 零噪声开关回归改名 `test_navigation_sim_zero_noise.py` 并存）。

- [ ] 合并后复跑整链门禁（`colcon build` + `colcon test`）。
- [ ] 在线取证仍缺：D40/D41 的「窗口里确实可见」与雷达抬高 7.5 cm 后的 A2/A12/A15
      重测都待有 GPU 的机器（见下节）。

## M16 `/map` 静默零发布：map_server 与它的 lifecycle manager 命名空间错配（2026-11-30，分支 `fix/nav2-map-server-ns`）

决策见 `decision.md` D60；对应 I17。

现象：整链起得来、Gazebo 正常、点云正常，RViz 的 `Map` 显示项**空白**，无任何报错。

- [x] 定性：`map_server` 挂了 `namespace=robot_namespace`（落在 `/diesel/sentry`），
      `lifecycle_manager_map` 漏挂（落在根），`node_names=["map_server"]` 于是让 manager
      去 configure 根上的 `/map_server`——那里没有节点，`map_server` 永远停在
      `unconfigured`、`/map` 零发布。上游 `diesel_map_server` 只发 `localization/map_meta`、
      不发 `OccupancyGrid`，所以没有第二个发布者兜底。
- [x] 修法：`map_server` 不挂 `namespace`、`topic_name: "/map"`（跨机共享资源留根，
      与 D27 第 3 条同口径）；`lifecycle_manager_map` 同样留根、`node_names: ["/map_server"]`
      （lifecycle 按**全名**找节点）。
- [x] 回归 `test/test_navigation_sim_launch.py`：真执行 `generate_launch_description()`
      + 装配函数，按 launch 自己的 `PushRosNamespace`/`prefix_namespace` 展开全名，断言
      发布者在根、话题是 `/map`、manager 的 `node_names` 逐字命中、这一对仍在受
      `start_nav2` 控制的 `TimerAction` 里。注册为 ctest `navigation_sim_map_namespace`。
      **反向取证**：把 launch 退回修前版本跑同一用例 → 4 条 FAIL（topic 是 `map`；
      发布者 `/diesel/sentry/map_server`；manager 要管 `/map_server`；两者命名空间不同）。
- [x] `rviz/tune.rviz` 的 Nav2 三话题改绝对名：`/diesel/sentry/{global_costmap/costmap,
      local_costmap/costmap, local_costmap/published_footprint}`。原来写的
      `/local_costmap/costmap` 在 RViz 里被解析成根上的全局名，订阅一个不存在的绝对名，
      同样是静默空白（I11 的「`/map` 是否双发布、每项是否有数据」因此有了结论）。
- [x] `test/test_tune_configs.py` 补一条：用 `ast` 从 `navigation_sim.launch.py` 读出
      `robot_namespace` 的字符串默认值，断言 tune.rviz 里那三条话题正好等于
      `<robot_namespace>/<相对名>`。换机器人改默认值时若忘改 rviz，门禁会失败。
- [x] 回归的可移植性：一条要真装配描述树的用例绕不开 `launch_ros`，而调用方未必
      source 过 ROS（CI 的 `colcon test` 会，`dev_task` 的验证命令与裸 shell 里的
      `pytest` 不会）。原先写在用例文件里的 `pytest_configure` 永远不会被调用——
      pytest 是在**收集阶段**才 import 用例文件的，`pytest_configure` 早已触发完，
      写错了也不报错、只静默失效。改为同目录 `conftest.py` 收集前判定：缺
      `launch_ros` / `diesel_sim_tools` 就 source `/opt/ros/humble/setup.bash` 后
      **整进程重跑一次**（`REEXEC_ENV` 防递归），退出码取子进程的。只 source 发行版、
      不 source 工作区 `install/`（否则 arm 会测 install 里的旧副本）。
      直接 `python3 test_xxx.py` 时由 `__main__` 调同一个函数。
      四种调用环境（裸 pytest / 裸直跑 / source 过 ROS / source 过 ROS+install）全绿。
- [x] 补一个**门禁真空**：`test_tune_configs.py` 与 `test_navigation_sim_tf_remap.py`
      是 argparse 式脚本，`python3 -m pytest` 收集不到用例，于是验证组在
      `test_count=0` 时也算通过（实测确实如此）。各补一个与 `main()` 同口径的
      `test_*` 入口，现在三份文件共 3 个用例，退化成 0 就会红。
- [x] 门禁回执：`ctest`（.dsh-tmp 一次性 build 目录）**11/11 通过**（含新增
      `navigation_sim_map_namespace`，2.1 s）；`check_style` / `check_tree_doc`
      （144 文件 / 46 目录）/ `check_layer` / `ruff` / `black` 全绿；
      `pytest` 三用例 3 passed、`test/` 全目录 5 passed。
- [x] `scripts/ci/selftest.py` 修掉一个**与本次修复无关但会挡住所有提交**的缺陷：
      `tempfile.TemporaryDirectory()` 的默认位置被沙箱重定向成仓库根，而副本目录就建在
      `REPO_ROOT` 下，于是副本把自己再复制一遍，递归到 `Errno 36`；`IGNORE_DIRS` 又没含
      `.dsh-tmp`。改成显式 `dir=REPO_ROOT/".dsh-tmp"` 并把 `.dsh-tmp` 加进忽略清单与
      `.gitignore`。复跑：5 条注入全被拦下、干净副本三门全绿（`exit 0`）。
- [ ] **开窗回执待容器**：起整链后 `ros2 topic info /map` 应有 1 个发布者
      （`/map_server`）且生命周期为 `active`；`rviz/tune.rviz` 的
      `global_costmap` / `local_costmap` / `footprint` 三项应出图。这是 A3/A6 的
      前置条件——修前 `accept.py` 能在 `bt_navigator` 里「PASS」只是因为代价地图有
      静态层，而静态层吃的是 `map/nav2/*.yaml`，不是 `/map`。

## 仿真链 TF 与 RViz 视图修复（2026-11-29，代码与门禁已完成，在线取证待补）

任务 `SIM-SIM-TF-FRAME-20261128` v1 经用户确认；只修「只起仿真链时 TF 树缺机体系」与
「RViz Fixed Frame 指向不存在的 `map` 帧」两件事，决策见 `decision.md` D40。

- [x] 机体系 TF 改由 `simulation.launch.py` 单一发布（`base_footprint -> front_mid360`
      取自 `config/robots/sentry.yaml` 的 `lidar.pose`；`base_footprint -> body` 六分量
      `0.0`，`body_tf:=false` 仍可复现 L1）；`localization_sim.launch.py` 删掉重复的两条。
- [x] `sim.rviz` / `tune.rviz` 的 Fixed Frame 改为 `front_mid360`；`test_tune_configs.py`
      同步修正 `c5a7514` 起就过期的点云话题断言（`/livox/lidar` -> `/livox/lidar_points`）。
- [x] 门禁：新 ctest `simulation_sim_tf` 守仿真侧两条 TF 与外参来源，`localization_sim_tf`
      改守定位链去重与故障注入开关；`bringup` 验证组 4 项 pytest 通过。
- [ ] 在线取证（验收条件①③④的「窗口里确实可见」部分）：宿主 GLX 不可用
      （`nvidia-smi` 报 driver not loaded、无 `/dev/dri`，GUI 报 `Failed to create OpenGL
      context`），需在有 GPU 的机器上补 `tf2_echo base_footprint front_mid360` 与点云目视回执。
- [x] 雷达装位与 TF 对齐（D41）：实测 `robot_state_publisher` 会从 SDF 推出
      `base_footprint -> chassis -> front_mid360`，而 gz 里雷达实际只有 0.20462 m；按
      「SDF 为唯一几何来源」把 `chassis` pose 置 0、`front_mid360` pose 写地面基准绝对高度
      0.27962，实测落地后 0.075 / 0.27962，与 `sentry.yaml`、`parameters.json` 一致；
      launch 只补 `base_footprint -> body`。
- [ ] 雷达抬高 7.5 cm 改变扫描平面：A2/A12/A15 需重测，旧回执不能与新回执比大小（D41）。
- [ ] `base_footprint` 仍是空壳根 link，`kdl_parser` 报根 link 带惯量警告；是否补零质量
      dummy 根另议（D41 遗留）。

## 文档整理（2026-11-28，文档与门禁已完成）

任务 `SIM-DOC-CLEANUP-20261128` v1 经用户确认；只整理六份 Markdown，
保留 README 原门槛、D1–D38 取证与旧版独有数值，不碰用户 RViz/未跟踪 Ignition。

- [x] D1 子会话整理包内场地/角度表说明：旧环境/来源醒目标识，相关 4 项 pytest 通过。
- [x] D2 仓根 README 纠正非物理扫掠误称，计划旧阶段归入历史索引，
      决策加检索导航与 D39，目录与两包内说明同步；六份 Markdown 相对链接均有效。
- [x] 六份文档通过树/格式/差异门禁、两组既有回归共 25 项；
      功能提交指纹以 Git log 为准。不以静态测试冒充在线 A2/A12 通过，
      不在本项修复算法。

## A15 扩围的 A2/A12 根因验证（2026-11-27，进行中）

新需求 `SIM-UPSTREAM-REPAIR-20261127` v1 已经用户确认；原 A15 账本另存。
本轮不能把诊断实验或单次达标冒充完成，具体原始回执和二进制指纹见 D38。

- [x] I1 子代理完成导航→定位→仿真 `experiment_zero_noise` 透传，
      默认 `false` 不改变原带噪模型，4 项静态回归通过。独立域同起点在线 A/B：
      默认带噪 A2 `0.202 m/4.826°` PASS、A12 `0.2354 m` FAIL；
      零噪声 A2 `0.092 m/0.734°` PASS、A12 `4.4064 m/37.825°` FAIL。
      两组真值行程均 `4.516 m`，不是无样本或未对齐。
- [~] I2 快照时序假设：曾单变量编译零 offset 插件，域 203
      `ready=FAIL`、LOST（初始化无有效配准），而且零 offset 与 README A13
      严格递增/覆盖 [80,100) ms 契约冲突。**已回滚源文件与纯核心测试变体，
      重编恢复原插件 SHA256 `b6d11c5b7ed08ca5a07fb07602780de3fc00fb41afa9d43fe55b9147d50eb669`**。
      原 A12 未达标；不得合并不合约的诊断变体。待决定保持 A13 的真实扫掠方案
      或重新确认仿真专用消费端语义，不为 0.05 m 门槛造假。
- [~] I3 文档同步新实测、恢复状态和目录描述；需在最终技术路线确定后再核审。

## A15 在线门禁返工（2026-11-27，同一功能分支，进行中）

原始 I1–I4 实现提交 `f57c383` 已存在；在线测量未通过，工程账本已按缺陷
回退到代码开发，不能用旧离线回执宣称完成。保留原用户 RViz 修改与 Ignition 源码。

- [x] I1 `accept.py` 不再把 `/sim/pose_info` 零戳的接收时 `/clock` 冒充采样时刻；
      改用已存在的同帧 `/sim/lidar_ground_truth`，从机器人规格换算到 base_footprint，
      对零戳、错帧、乱序、非有限位姿和坏四元数拒绝输入；10 Hz 真值延迟到达
      时缓冲 odom 严格插值。47 项 i1-truth 单测通过，A2/A12 均有 FAIL 回执。
- [x] I2/I3 既有轨迹、故障和回放交付逐项复核完成：i2-record 17 项、
      i3-fault 35 项单测通过；原故障窗口样本不足和外窗异常仍按 D36 保留。
      汇总实验单测 62 项通过，不等于在线精度通过。
- [~] I4 原阈值不变：默认起点 A2 已复测 FAIL（XY 0.630 m、yaw 5.055°）；
      A12 开阔走廊 `x:=1.0 y:=2.0 yaw:=0.0` 复测有 138 个配对、走 4.457 m，
      运动误差 1.0910 m，仍 FAIL，见 D37。定位可观测性不足与运动里程计漂移
      不能靠修量具掩盖；须另行决定上游算法诊断范围。

## A15 最小 IMU 优先实验链（2026-11-25，feat/imu-first-experiment）

需求版本 `.dsh/tasks/SIM-IMU-CHAIN-20261124/requirement.md` v1 经用户确认；
本分支起自 `dev` `0860598`，原工作区两份 rviz 修改及 Ignition 源码包保留、排除。
先零噪声时空关卡，再轨迹与录包回放，最后单变量故障与误差/恢复报告；
候选接口未给由 diesel_localization 阻塞，实车 IMU 参数待实车校准。

- [x] I1 README A15 立需求、Gazebo ECM 物理位姿与点云同戳发布、独立零噪声 SDF；
      原始 bag 的 175 组同戳/同帧点云与真值、3537 帧单调 IMU 实测通过。
- [x] I2 `/clock` 驱动的同轨迹录包/只回放原始传感器输入、元数据指纹与
      直播发布者冲突检查；隔离域回放五路输入各收到至少 3 帧。
- [~] I3 四种单变量故障已生成且五份既有算法录包已用物理真值重新计算报告；
      修复独立真值分支漏传外参，27 项 I3 pytest 通过；见 D36 的实际失效/恢复和
      419 m 异常。无故障算法定位精度未通过，故障精度不宣称成功。
- [~] I4 A12 原阈值未变；基线 bag 按原首帧刚体对齐+运动段口径离线复算
      99 帧 max XY 0.04789 m、max yaw 0.33292°、真值位移 4.80476 m，
      但不是原 `accept.py pio` 在线运行回执。A2 原判据 10 s 内定位误差
      <0.30 m、<5° 不改；基线既有录包定位最大 XY 3.72251 m，不能证明 A2
      通过。3 个 ROS 包构建通过，CI 仅在隔离跟踪文件副本里自检通过（本地
      未跟踪 Ignition 上游源码污染全仓扫描）。候选接口缺失、实车 IMU 标定待做，
      详见 D36，绝不据故障录包声称精度达标。

## 已完成阶段索引（历史回执，非当前断点）

下面是旧分支/旧传感器版本的结果，不得用来覆盖上方 **A15 在线 FAIL**；
每项的工程理由与原始 A/B 数值可从 `decision.md` 的对应 D 编号追溯，
提交及 PR 可从 Git 查证。旧 `2026-11-16 当前断点` 已由顶部 A15 断点取代。

| 历史阶段 | 已落地与尚需保留的边界 | 证据 |
|---|---|---|
| M15（2026-11-16，旧规则网格点云） | 验证 60000 点快照无逐点时间；`timestamp_unit=2` 对 5.766 m 直行偏差 0.0324 m/0.094°，误设 0 为 0.1013 m/1.066°；新增 `pio` 真值插值/首帧刚体对齐及未运动守卫。PR #15 曾报 CI 8/8（run `43878944271`）；旧版结论**不能**证明当前 Livox 插件 A12 通过。 | D31，Git `4af3f8e` / `d730661` / `9f8c43e` / `55f76dc`；旧 PR 状态不是今日合并状态 |
| M12（2026-11-12，命名空间与 TF） | Nav2 进入 `/diesel/sentry` 后用 `RewrittenYaml` 保留参数，`tf_relay` 补订阅隔离；旧域 85 `ready=PASS`、静止 A2 0.034 m，不能转述为当前点云链的连续通过。 | D27/D28；旧记录见 Git |
| M13（2026-11-12，装配解耦） | `diesel_sim_tools` 的引擎、profile、桥渲染接三层 launch；旧域 155 A2 0.041 m，但 A3 `ABORTED`、69.720 m 路径、10.508 m 误差，不能说导航已通过。 | D29；旧分支 `feat/sim-assembly-decoupling` |
| M15（2026-11-18，Livox 插件） | 官方 800000 点角度表+GpuRays 同姿态快照、CustomMsg/PointCloud2；域 98 A13 novelty 0.963、9.90 Hz PASS，A2 0.314–0.690 m FAIL；零点数假设/加密 40000 试验都不能替代后续精度验收。 | D32；旧分支 `feat/livox-gz-sensor` |
| M14（2026-11-13，虚拟下位机） | 虚拟 CDC + 固件 `host_sim`，链路/失联回执 20 ms RTT、50.0 Hz 状态、520 ms 检出，底盘 ±0.5 m/s/0.5 rad/s 各测约 0.498–0.499；跨仓 `foray_mcu` 的 `d2315f8` 当时**未推送**，现状应向仓主复核。 | D30；旧分支 `feat/mcu-link-sim` |
| M11/M12（2026-11-12，联调与稠密度） | 静态 TF、场景 FOV 与健康时限修复；点云由 572→1352，旧静止 A2 0.035 m PASS、运动 A3 仍 ABORTED（356 m 轨迹、262 m 误差）；定位算法跨仓问题未由该回执解决。 | D11–D15、D25/D26；旧分支 `fix/m12-cloud-density` |

下表保留原计划中未在 D 编号重复的少量**旧版本回执**，不等于现行验收：

| 旧阶段 | 独有取证和 Git 线索 |
|---|---|
| M12 命名空间 | 修前 `Invalid frame ID` 1280 条；修后旧域 85 A2 5280 样本，PR #10 修复提交 `6bd7daa`；参数 `observability_ratio=0.050` 为当时实际装载值。 |
| M13 装配 | 基线 `2639d93` / `95cb331`；旧域 149 RTF `0.9996`、雷达 `9.104 Hz`、A2 `0.040 m`；域 155 雷达 `9.992–9.996 Hz`、ready `0.64 s`、A2 6789 样本/`0.214°`，A3 `154.66 s` ABORTED。 |
| M14 下位机 | 基线 `9aba6e8`、虚拟 CDC 提交 `6e13363`；旧域 174 A2 9615 样本；速度方向向量约 `(0.07, 1.00)`。跨仓未推送提交见 D30。 |
| M11/M15 旧链 | M11 原始点数 `18818`、静止误差 `0.039 m`；Livox 初测 frame=1/51 约 `2049/20000` 点。旧 PR #3 合并 `99a07ae`，重复 PR #4 的 `19d3d0d` 已关闭；Livox 插件旧基线 `92709bb`。 |
| PR #15 CI | 旧 run `43878944271` 对应 `d460d4f`（当时 8/8）；这只是历史 CI 指纹，不表示今天的 PR/门禁状态。 |

以下 M1–M5 是建仓时期的详细计划与取证，**保留作历史档案**；其中未勾选项目
和旧容器/宿主限制只对应当时条件，现阶段执行顺序始终以本文件顶部断点和 README 为准。

## M1 场地资产（A0 / A5 的一半）

- [x] **I1 迁移包落盘与自检**：解包 70 文件、`verify_package.py` → `PASS: 69 package files verified`、
      `tools/test_rmul_field.py` → 5 tests OK。
- [x] **I2 新仓骨架与文档**：`README.md` / `AGENTS.md` / `tree.md` / `plan.md` / `decision.md` /
      `THIRD_PARTY_NOTICES.md` / `.diesel-layer`(META) / `.gitignore`。
- [x] **I3 场地资产移植**：`src/diesel_rmul_2027_field` 成形；世界改为 Fortress 口径
      （`ignition-gazebo-*` 四插件 + `sensors` 带 `ogre2` + 自带 `directional` 光），容器内
      `ign model --list` 见 `rmul_2027`、话题 `/clock` 正常、日志无错误；
      `test/test_field_assets.py` 在 `colcon test` 里通过。

## M2 地图与定位契约（A4 / A5）

- [x] **I4 PCD + manifest**：
      `scripts/make_pcd.py` 三角面格点采样 0.08 m → **51396 点 / 616924 字节**
      （issue #17 后只采场内看得见的面，见 D33；修复前为 102433 点 / 1229370 字节）；
      `scripts/make_manifest.py` 生成 `map/rmul_2027/manifest.yaml`（pcd sha256 `a01b7012…483c2f`、
      grid sha256 `cbc170a5…31801`）；
      `test/test_pcd_align.py` → **IoU 0.9335**、场地平面以下 0 点、围墙外表面 682 点 ≤ 700
      （门槛调到 0.93，三条断言一起锁质量）；
      `test/test_manifest.py` → PASS；
      容器内用真实 `diesel_localization` 验证：正例 `地图版本 1.0.0，51396 点，栅格 512x352`，
      篡改 1 字节后 `栅格 sha256 不匹配`。

- [x] **I18 先验图可见性裁剪**（issue #17，分支 `fix/pcd-visible-surface`）：
      `make_pcd.py` 加面级判据 `surface_visible`（底面丢 / 顶面留 / 竖直面沿法线外推
      0.12 m 看落点是否场内）+ 采样高度裁剪 `FIELD_SURFACE_Z` + 分层基准解耦
      `LAYER_ORIGIN`；三条判据与「为什么不清零外表面」的理由记在 D33。
      回执：51396 点、IoU 0.9335（不低于修复前 0.9331）、底面 0 点、外表面 7345 → 682 点、
      耗时 1.9 s、零新增依赖。另留 `--strict-visibility` 逐点射线模式（整场十几分钟，非默认）。
      `test_pcd_align.py` 门槛 0.90 → 0.93，并新增「底面 0 点」「外表面 ≤ 700」两条断言；
      `map/rmul_2027/rmul_2027.pcd` 与 `manifest.yaml` 的 pcd sha256 同步更新。
      待补：容器内用真实 `diesel_localization` 重测 issue #17 的 0.2 m 初值偏置用例。

## M3 机器人 / 桥 / 点云时序（A1）

- [x] **I5 机器人模型、桥、点云时序**（代码与 A1 取证完成）：
      - `models/diesel_sim_robot/model.sdf`：`base_footprint` + `chassis` + `front_mid360`，
        `gpu_lidar`（1875×32、-7°…+52°、`update_rate` 10）+ `imu`（200 Hz），
        平面运动用 `ignition-gazebo-velocity-control-system`（不建轮系）。
      - `config/bridge.yaml`：`/clock`、`/livox/lidar`、`/livox/imu`、`/cmd_vel`、`/sim/pose_info`。
      - `launch/simulation.launch.py`：`ros_gz_sim` + `create` + `parameter_bridge` +
        `robot_state_publisher` + 可选 rviz/gui；`scripts/sim_up.sh` 是它的薄封装。
      - A1 实测（`osrf/ros:humble-desktop-full`，headless，软件渲染）：话题全部出现；
        点云 `height=32`、`width=1875`、`point_step=32`、字段 `x/y/z/intensity/ring`；
        `/velodyne_points` 7.85 Hz、`/livox/lidar` 约 7 Hz，与 RTF ≈ 0.7 一致（见 D8）。

## M4 定位 / 寻路 / 一键（A2 / A3 / A6）

- [x] **I6 定位链路**（A2，见 D11/D12/D13）：`config/point_lio_sim.yaml`、
      `launch/localization_sim.launch.py`、`scripts/set_initial_pose.py` 打通。
      三处修复：`ang_bottom` 传 `7.0`（D11）、`point_lio` 用 `TimerAction` 延后 4 s 启动（D12）、
      仿真侧健康时限放宽为 `odom 2.0 / lidar 2.5 / lost 5.0`（D13）；另修 4 个脚本的可执行位。
      回执：默认参数 95 s 采样 4737 条状态 ⇒ `{INITIALIZING: 314, OK: 4423}`、零 DEGRADED/LOST；
      首次 OK 在仿真 3.78 s，位姿 `(6.0606, 4.0425)`，与真值 `(6.0, 4.0, 0.011)` 相差
      **0.083 m**，`yaw=0.012°`；`/aft_mapped_to_init` 7.1 Hz、静止漂移毫米级。
- [~] **I7 导航装配与整链（A3 / A6，见 D16/D17/D18）**：代码与文档已落盘，运行时判定待外部修复。
      已完成：`scripts/make_nav_map.py` + `map/nav2/rmul_2027_nav.{pgm,yaml}`（从官方图派生，
      只清隧道顶投影 462 格，`test_nav_map.py` 断言差异有界与通道宽度 ≥ 0.70 m）；
      `config/nav2_params_sim.yaml`（omni 控制器、`inflation_radius 0.20`、footprint 四点、
      res 0.025/0.05、只用静态层）；`launch/navigation_sim.launch.py`（`loam_interface` +
      `sensor_scan_generation` 补 `odom→base_footprint`，再 TimerAction 起 map_server 与
      `nav2_bringup/navigation_launch.py`）；`scripts/sim_up.sh` 默认起整链；
      `scripts/accept.py` 三条子命令（`ready` / `a2` / `a3`）；
      `config/bridge.yaml` 的 `cmd_vel` gz 侧话题改为 `/model/diesel_sim_robot/cmd_vel`
      （D20：错接时桥接日志与 `ros2 topic pub` 都正常、车却不动；改后 0.5 m/s 发 9 s，
      真值 x 由 6.0 变 7.35）。
      回执（代码级，2026-10-30）：`colcon test` 3/3（`manifest_consistency` / `pcd_align` / `nav_map`）、
      `ros2 pkg executables` 含 `make_nav_map.py` 与 `accept.py`、`navigation_sim.launch.py --show-args` 通过、
      整链起后 `map_server` 成功加载派生图并激活、`lifecycle_manager_navigation` 把
      controller/planner/behavior/bt_navigator/waypoint_follower/velocity_smoother 全部激活、
      `/odometry` 2.2 Hz（说明 `loam_interface`→`sensor_scan_generation` 接线生效）。
      回执（2026-11-02，`diesel_sim:humble-fortress` 容器内独立复跑）：`colcon build` 2 包通过、
      `colcon test` 4 个测试 0 failures（bringup 3 + field 的 `test_field_assets`）、
      `scripts/ci` 三门禁与 `selftest.py` 全绿、`ruff check` / `black --check` 0 待改、
      `tree.md` 与仓库 100 文件 / 31 目录双向一致。
      **未完成**：`accept.py ready` 仍是 `localization_s=none`，因为 `diesel_localization`
      在本次会话期间切到 PCL GICP 后端且无法收敛（见 I10），A3/A6 的正式判定要等它修好。
- [x] **I9 组织规则同步（D14/D15）**：补齐 `CODEOWNERS`、`.clang-format`、`pyproject.toml`、
      `.github/workflows/ci.yml` 与 `scripts/ci/{check_style,check_tree_doc,check_layer}.py`；
      现有 14 个 `.py` 通过 ruff+black，导出素材行尾统一 LF；`tree.md` 重写为逐文件镜像
      （91 文件 / 30 目录）。回执：三条门禁全绿、`ruff check` 0 问题、`black --check` 0 待改。
      后续：`gate-selftest` 已在 I7 补上（D18）；`foray_docs` 的仓表与 scope 词表尚未收录本仓。
- [ ] **I10**：解除 A3/A6 判定阻塞（外部仓 GICP，见「阻塞与待确认」）。
- [ ] **I8**：跨仓收尾——`diesel_ws/.repos` 增 `diesel_simulation`，`foray_docs`
      §6.6 加 scope 词表、`repository_structure.md` 补仓列表，`diesel_localization/decision.md`
      的 D17 一并提交。
- [ ] **I11–I16（M5 调车可视化）**：I11 / I12 / I13 / I15 代码与门禁完成（开窗与真实频率回执
        待容器），I16 可选未做、I14 阻塞在相机契约，
      逐项清单见下节
      `## M5 调车可视化`；其中 I14 会新增对外话题，须先由 `diesel_interfaces` 定契约。

## M5 调车可视化（调试支撑，不改 A0–A7 验收口径）

> 目的：在容器里调车时每一环都有窗口可看，不必退回 `ros2 topic echo` 手工盯。
> 口径：本节是**工程支撑**（与 I9 同类），不是 `README.md` 的新需求；I14 会新增对外话题，
> 必须先由 `diesel_interfaces` 定契约、再回 `README.md` 立需求。

现状（2026-11-11 勘察）：能给的窗口只有两个——Gazebo GUI（`config/gui.config` 里只有
`MinimalScene` + `GzSceneManager`，纯 3D 场景）和 RViz2（`rviz/sim.rviz` 只有 `TF` /
`/livox/lidar` / `/map`，俯视 `TopDownOrtho`）。`rqt` 在 launch、`package.xml`、
`docker/Dockerfile` 里都没有出现；`model.sdf` 只有 `gpu_lidar` + `imu`，没有相机。

- [ ] **I11 调车版 RViz 视图**（`rviz/tune.rviz` + `rviz_config:=` 启动参数）：验收最小集
      `sim.rviz` 保持不动，另出一份全量视图：
      - `RobotModel`（`/robot_description`，`robot_state_publisher` 已经起了）；
      - `TF` 打开 `Show Names`，一眼看出 `map→odom→base_footprint→front_mid360` 断在哪；
      - `/cloud_registered`（`loam_interface` 输出）与 `/lidar_odometry`；
      - `/map` 与派生导航栅格 `rmul_2027_nav` 叠看（D16 的清隧道要在图上可验）；
      - `/diesel/sentry/{local_costmap/costmap, global_costmap/costmap,
        local_costmap/published_footprint}`（D27 之后 Nav2 在 `robot_namespace` 下，
        话题全名必须带前缀；写根上的相对名等于订阅一个不存在的绝对名，静默空白）；
      - `/plan`（全局）与 `/local_plan`（局部），以及 `/odometry`（先只放朝向箭头）；
      - 轨迹：RViz2 的 `Odometry` display 能否保留历史位姿（`Keep`）需在容器里实测，
        能才开历史轨迹；否则轨迹交给 I15 的文本报告，不承诺 RViz 里的累积轨迹；
      - 工具：`SetInitialPose`（`/initialpose`）、`SetGoal`（`/goal_pose`）、
        `PublishPoint`（`/clicked_point`）、`Measure`（量隧道净空）；
      - 两套视图预设：`TopDownOrtho`（对图、发目标）与 `Orbit`（看隧道顶与场地高差）。
      - 状态（2026-11-11）：代码完成——`rviz/tune.rviz`、三层 `rviz_config` 透传、
        `sim_up.sh --tune`、门禁 `test/test_tune_configs.py`（话题白名单 + 最小集不许改）
        均已落在 `feat/i7-nav-a6`。**开窗、每项显示是否有数据、
        `Odometry` 是否支持 `Keep` 仍待容器回执**，故本项暂不勾选。
      - 状态（2026-11-30，M16/D60）：`/map` 是否双发布**已定性**——只有一个发布者
        （nav2 `map_server`），上游 `diesel_map_server` 只发 `localization/map_meta`；
        那三个代价地图话题改成带 `robot_namespace` 的绝对名，并由
        `test_tune_configs.py` 从 launch 里读默认值交叉钉住。
- [ ] **I12 Gazebo GUI 补面板**（`config/gui.config`）：现在只有 `MinimalScene` +
      `GzSceneManager`。补 `WorldControl`（暂停/单步，调车时定住一帧）、`EntityTree`、
      `ComponentInspector`、`WorldStats`（可选再补 `TransformControl`、`ViewAngle`）；该文件由
      `simulation.launch.py` 用 `--gui-config` 传给 `gz sim`，改一份即对全链生效。
      插件类名以容器内 `ign gui -l` 的真实输出为准（候选名单按上游 `ign-gui6` 与
      `ign-gazebo6` 的插件目录核对得出），类名写错时 gz 会静默丢掉该面板、窗口里什么都不报。
      - 状态（2026-11-11）：代码完成——四个面板已写进 `config/gui.config`，各自带绝对
        `x/y`；`WorldControl` 显式 `start_paused=false`（否则世界启动即暂停，全链无数据）；
        `test/test_tune_configs.py` 断言「必需面板集合 / 浮窗必须有 x/y / start_paused 为
        false」，并做过注入 `start_paused=true` 的反向验证。**面板是否真的出现、布局是否
        压到机器人、`ign gui -l` 的名字是否与 `filename` 一致仍待容器回执**，故不勾选。
- [ ] **I13 rqt 面板组**（`rqt:=true` + `scripts/tune_rqt.sh` 启动器）：一次开出
      `rqt_graph`（谁连谁）、`rqt_topic`（关键话题频率）、`rqt_plot`（`/cmd_vel` 与
      `/odometry` 速度对照，调控制器先看这张）、`rqt_console`（过滤 `ros_gz_bridge` 噪声）、
      `rqt_tf_tree`、`rqt_image_view`（等 I14）。启动器逐个检查面板是否可用，缺哪个就打印
      对应的 `ros-humble-rqt-*` 包名再继续拉起其余面板（不整组失败），Ctrl-C 统一收摊。
      - 状态（2026-11-11）：代码完成——`scripts/tune_rqt.sh`（缺面板打印 `ros-humble-rqt-*`
        包名后继续，一个都没有才非零退出，`trap` 统一收摊）、`navigation_sim.launch.py` 的
        `rqt:=true`、`sim_up.sh --rqt`、门禁 `test/test_tune_rqt.py`（语法 / 面板清单 /
        缺包行为 / 透传与 `--no-nav` 收敛）均已落地；`package.xml` 按 D23 不加 rqt 依赖。
        **面板真实弹出与曲线有数据仍待容器回执**，故不勾选。
      2026-11-11 勘察修正：**不再盲写 `config/rqt/tune.perspective`**——perspective 是 Qt 的
      ini 布局快照、靠 GUI 保存产生，凭空手写极可能开出一片空窗；只有在容器里人工保存的
      perspective 被验证可用后，才可选入库。基础镜像是 `osrf/ros:humble-desktop-full`，
      rqt 大概率自带；缺则把 `ros-humble-rqt*` 补进 `docker/Dockerfile` 并在回执写清。
- [ ] **I14 相机 / 图像链路（接口决策点，不阻塞 I11–I13）**：要在窗口里看点云以外的画面，
      需 `model.sdf` 加 `camera` 传感器、`bridge.yaml` 加 `/camera/image_raw` 桥、RViz 加
      `Image` 显示。这是**新增对外话题**，超出 `README.md` 现有 A0–A7，按「README 是唯一
      需求源」必须先由 `diesel_interfaces` 定契约（话题名、编码、`camera_info` 口径）再回
      README 立需求；在此之前只规划、不动手。
- [ ] **I15 话题健康快照**（`scripts/tune_report.py`）：把调车时反复手打的命令收成一个——
      关键话题实测频率与帧间隔、`/localization/state` 的健康字段（`accept.py` 已订阅该契约）、
      TF 链完整性、`/cmd_vel` 指令与 `/sim/pose_info` 真值对照；默认人读表格，`--json` 给机器。
      不依赖仿真也能跑（空数据路径自检），并纳入 `colcon test` 回归。
      - 状态（2026-11-11）：代码完成——统一窗口采样六路话题 + TF 链 + `/cmd_vel` vs 真值，
        `--json` 顶层键固定，顶层不 import rclpy；门禁 `test/test_tune_report.py`
        （10 Hz 合成 / 2.0 s 边界判 stale / 空序列不补零 / JSON 契约）已接入 `colcon test`。
        修正一处早期误判：`/sim/pose_info` 是 `tf2_msgs/TFMessage`、
        `LocalizationState` 用 `state` 常量而非 `status` 字段。
        **真实频率数值与真值偏差量级仍待容器回执**，故不勾选。
- [x] **I17 `/map` 静默零发布（M16 / D60，2026-11-30）**：`map_server` 与
      `lifecycle_manager_map` 命名空间错配，后者去 configure 根上的 `/map_server`（不存在），
      `map_server` 永远 `unconfigured`、`/map` 零发布，RViz 的 `Map` 显示项静默空白。
      修法：`map_server` 留根、`topic_name: "/map"`；manager 留根、`node_names: ["/map_server"]`。
      回归 ctest `navigation_sim_map_namespace`（真装配描述树、按全名断言）+ `tune.rviz`
      Nav2 三话题改绝对名并由 `test_tune_configs.py` 交叉钉住。**开窗回执待容器**。
- [ ] **I16 浏览器路线（可选，无 X11 时的替代）**：`foxglove_bridge`（Humble 有
      `ros-humble-foxglove-bridge`）→ Foxglove Studio 网页看 3D / 曲线 / 图像，还能顺手录
      bag 复看。与 `use_sim_time` 的兼容性、网页端 `PointCloud2` 带宽都需实测；真要用就在
      `docker/Dockerfile` 装包，并把「rqt 还是 foxglove」的取舍写进 `decision.md`。

外部参考（2026-11-11 勘察）：

- 上游 `rmu_gazebo_simulator` 的 `rviz/visualize.rviz`：`RobotModel` + `TF` + `LaserScan` +
  `PointCloud2`(`/livox/lidar`) + `Camera`，工具位带 `SetInitialPose` / `SetGoal` /
  `PublishPoint`——I11 的工具集照它对齐：
  <https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator>
- `pb2025_sentry_nav` 的 `pb2025_nav_bringup/rviz/nav2_default_view.rviz`：Nav2 官方视图，
  costmap / plan 的显示项照它抄：
  <https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav>
- `rmu_gazebo_simulator/scripts/player_web/`：Flask 网页面板（`ros_handler.py` 发布底盘 /
  云台 / 发射指令），I16 网页路线的同类实现；
- `foxglove_bridge` 与 `rqt_graph` 在 Humble 的可用性已核对：
  <https://index.ros.org/p/foxglove_bridge/>、<https://index.ros.org/p/rqt_graph/>。

## 2026-11-11 完成度审计

审计基线：`README.md` §1 的 A0–A7（唯一需求源）+ 本文件 I1–I16（计划）。`dev`（`05b6992`）
与本分支各复跑一次，结论如下。

| 层面 | 结论 |
|---|---|
| 需求 A0–A7 | **6/8 有回执**：A0/A1/A2/A4/A5/A7 通过；**A3/A6 无 PASS 回执**（I10 未解） |
| 计划 I1–I10 | **完成 7、进行中 1、未做 2**：I1–I6、I9 完成；I7 代码完成、判定阻塞；I8/I10 未做 |
| 计划 I11–I16（M5） | **I11 已实现**（`tune.rviz` / `rviz_config` / `tune_configs` 门禁，
宿主回执齐全；开窗待容器核；`/map` 发布者已由 M16 定性）；I12–I16 未开工 |
| `dev` 分支 | 落后本分支若干提交（`git rev-list --count origin/dev..HEAD` 现查），且其 `plan.md` 仍写 I7 未开始 ⇒ 从 `dev` 恢复会重做 I7；本分支以 PR 对齐 |

本机复跑（`colcon` + 标准库脚本，不依赖容器）：

- `colcon build` 2 包通过；`colcon test` → `dev` 3 tests、本分支 4 tests，均 0 failures；
- `scripts/ci/{check_style,check_tree_doc,check_layer}.py` 三门全绿（本分支 100 文件 / 31 目录）；
- `scripts/ci/selftest.py` → 5 条注入全部被拦下，干净副本三门全绿；
- `test_pcd_align.py` 复算 **IoU 0.9331**（召回 0.9777 / 精确 0.9534）、`test_manifest.py` PASS；
- `ros2 pkg executables diesel_simulation_bringup` → 6 个可执行体（含 `accept.py`、`make_nav_map.py`）。

**本轮复核不了的项**（宿主未装 `docker`；`/opt/ros/humble` 下无 `nav2*` / `ros_gz*` /
`point_lio`；`pip` 缺失）：

- A0/A1/A2/A3/A6 的运行时回执只能在 `diesel_sim:humble-fortress` 容器里重跑；
- `ruff check` / `black --check` 的回执本轮未能独立复验，仍由 CI 的 `lint-python` 作业守。

## 阻塞与待确认

- **I31（新，2026-11-16，阻塞 A3/A6）：先验图配准在运动中退化到 4/6，定位位姿偏 5.5 m**。
  这是 D26 里被误记成"point_lio 运动下发散"的**真正成因**（更正见 D31）。整链实测：
  `a3 result=ABORTED path_len_m=12.824 cross_samples=0 max_xy_err=5.495`，同期 point_lio
  里程计只差 `max_xy_err=1.257`（静止段 0.19 m）。定位日志里退化随运动恶化：
  `2/6 (condition=3555.6 点面约束=789)` → `3/6 (condition=6497.6)` →
  `4/6 (condition=14654.8 点面约束=1184)`，而 `no valid`/`not converged` 计数为 **0**
  ——配准一直"成功"，只是解在退化方向上不受约束。Nav2 因此在错帧里规划，从 (6,4) 往西南开
  撞南墙卡 46 s。**本仓只装配，修不了**：需 `diesel_localization` 侧做退化方向处置
  （不可观方向不更新 / 换约束 / 提高先验图高程结构）。
  **触发条件**：`accept.py pio --passive` 与 `a3` 同跑时，若 `pio` 的 `move_max_xy_err` 合格
  而 `a3` 的 `max_xy_err` 仍是米级，就是这一条，不要再去动 point_lio 参数。
- **I32（新，2026-11-16）：首次配准失败没有重试路径**。D26 记过一次冷启动 52 条
  `GICP 无有效对应` + `state_reason="no valid registration"` 后不自恢复。
  **触发条件**：`ready` 超时且 `last_state=LOST`、`state_reason` 含 `no valid`，
  重启定位节点即恢复 → 属于这一条，需 `diesel_localization` 侧补重试。
- **I33（新，2026-11-16，本轮**主动不做**）：point_lio 的 IMU 初始化窗口与噪声口径**。
  原计划打算把固定 `point_lio_delay:=4.0`（D12 的墙钟兜底）换成「静止判据门控」，
  并 A/B `imu_meas_acc_cov` / `imu_meas_omg_cov`（现值 `0.1` 照真机抄，而仿真 IMU 无噪声）。
  **不做的理由**：这两条都是为「point_lio 运动下发散」准备的放大器假设，而 D31 实测
  证明该发散不存在（5.766 m 直行 `max_xy_err=0.0324 m` / `0.094°`），真正的米级偏差在
  先验图配准（I31）。在没有可复现失败的情况下改初始化门控与协方差，属于**无证据的调参**，
  会把一个已合格的基线推到未知状态。故本轮只登记、不动手。
  **触发条件**：`accept.py pio` 在**冷启动**（`point_lio_delay` 调到 0–1 s，让 point_lio
  撞上 Gazebo 沉降）下出现 `settle_max_xy_err` 分米级、或 `move` 段误差随时间单调增长；
  届时先用 `pio` 做 `point_lio_delay` 的 A/B 确认因果，再改门控，最后才动协方差。
  `MAX_INI_COUNT=100`（`IMU_Processing.h:26`，0.5 s@200 Hz）与 `laserMapping.cpp:488-508`
  用 `mean_acc` 定初始重力并写进 kf 状态，是这条的机理入口。
- **I6 已解除阻塞**（2026-10-30）：根因是 `ang_bottom` 符号（D11）、`point_lio` 起步撞上
  Gazebo 沉降（D12）、健康时限贴着阈值抖动（D13），与 D9 推测的 executor/回调问题无关。
- **环境依赖提醒**：软件渲染下点云帧率随宿主机负载从 7 Hz 掉到 4 Hz，D13 的时限是按
  实测最坏帧间隔（p99 1.01 s、最长 1.60 s）留的余量；若换到更快的机器可再收紧。
- **A2 整链门有已知脆弱点**：残留的上一轮 `ign_sim_pointcloud_tool` 进程 + 宿主高负载
  会让它误判成 LOST（D15 有实测）。重跑前先 `ps` 确认容器干净，必要时 `docker restart`。
- **I10（新，阻塞 A3/A6 判定）**：2026-10-30 12:03 起 `diesel_localization` 分支
  `feat/pcl-gicp-aligner` 的提交 `5234023` 把配准后端换成 PCL GICP，容器内镜像也已被
  并行会话重建。实测该后端在本场地**不收敛**：
  - 真值位姿 (6.0, 4.0) 下对 0.25 m 体素先验图的最近邻残差 `mean=0.1069 m`、
    `inlier(<0.10)=0.437`，而 `ok_mean_residual_m=0.10`、`ok_inlier_ratio=0.55`
    ⇒ 健康门先天不满足（阈值与地图粒度不自洽）；
  - 运行时把 `ok_mean_residual_m` 放宽到 0.30、`ok_inlier_ratio` 放宽到 0.05、
    `odom_timeout_sec`/`lidar_timeout_sec` 放宽到 5 s、`align_rate_hz` 降到 2 Hz
    后，`/localization/state` 仍是 `state: 3`（LOST）、`reason: initialization timeout`；
  - 同条件下 `point_lio` 只有 1.3 Hz（`/livox/lidar` 6.7 Hz），GICP 常驻 41% CPU，
    宿主 load 41 / 12 核导致 RTF 塌陷，也会单独触发 `odom_timeout_sec`。
  结论：**这不是本仓能修的问题**（本仓只装配），需 `diesel_localization` 侧把 GICP 的
  质量口径与 0.25 m 体素地图对齐、或恢复可用后端；修好后在本仓执行
  `accept.py ready --deadline 300` + `accept.py a3 --x 2.0 --y 7.4` 即可补上 A3/A6 回执。
- **A1 的 IMU 口径被改动且无留痕（待确认）**：本分支 `README.md` §1 把 A1 里
  「`/livox/imu` 200 Hz 生效」改成「配置 `update_rate: 200`，实测随 RTF 缩放（软件渲染约
  156 Hz）」。`README.md` 是唯一需求源，改口径属需求变更，但 `decision.md` 没有对应条目、
  仓内也找不到 156 Hz 的实测回执，本机（无仿真环境）无法复核。处理方式二选一：
  补一条 decision 条目 + 容器内 `ros2 topic hz /livox/imu` 回执，或恢复原文措辞。
- **开发副本路径（2026-11-11 更正）**：日常开发副本是 **`~/Projects/diesel_simulation`**
  （不是此前写的 `~/Projects/RoboMaster/diesel_simulation`），`origin` 为 SSH
  `git@github.com:ZQU-Foray/diesel_simulation.git`；宿主未装 `gh`，PR 需在网页发起。
  `diesel_localization/local/staging/` 下的旧副本不再使用。
- **I14（相机 / 图像链路）是新增对外接口，需先立需求**：`model.sdf` 目前只有
  `gpu_lidar` + `imu`，`config/bridge.yaml` 只桥 5 条话题。加相机就会多出
  `/camera/image_raw`、`/camera/camera_info` 这类对外话题，`README.md` 的 A0–A7
  没有对应条目——按「`README.md` 是唯一需求源」，得先由 `diesel_interfaces` 定契约
  （话题名 / 编码 / `camera_info` 口径），再回 `README.md` 立需求，然后才动 `model.sdf`
  与 `bridge.yaml`。在此之前 I11–I13 只用现有话题即可完成。
- **可视化窗口本机开不出来（取证限制）**：宿主没有 `docker` / `rviz2` / `rqt` / `gz`，
  I11–I13、I16 的「窗口真的开出来、显示项确实有数据」这类回执只能在
  `diesel_sim:humble-fortress` 容器里、把 X11 递进去补；本轮只做到配置文件与
  `--show-args` 一级的核对。同理 I15 的频率/延迟数据也要在容器内才有意义。

## 复现与验收入口（当前）

以 [`README.md`](README.md) §5 的装配/整链命令和 §1 的 A2/A12/A13 判据为准；
故障注入、回放及同起点单变量 A/B 的可重演设置见 [`decision.md`](decision.md)
D36–D38。当前 Livox 插件不能沿用上方旧规则网格链的 `timestamp_unit: 2`
或其 `pio verdict=PASS`：A12 在线仍 FAIL，先隔离单一 DDS 域、核对二进制指纹
和物理真值采样时刻，再运行原门禁，不放宽阈值。M5 历史调车窗口/跨仓接口
在相关需求和资源具备前另行验收，不将旧注释命令作为现行运行指南。

```bash
# 单元级（不需要仿真环境，宿主即可跑）
colcon build --packages-select diesel_rmul_2027_field diesel_simulation_bringup
colcon test  --packages-select diesel_rmul_2027_field diesel_simulation_bringup
colcon test-result --all      # 期望 0 errors 0 failures

# 仓级门禁（纯标准库）
# 注意：`selftest.py` 的三门以 `git ls-files` 为准。仓库根若残留未提交的第三方解包目录
# （如 `ignition-gazebo6-6.18.0/` 与它的 .orig.tar.bz2），干净副本基线必然红——那是噪声，
# 不是本次改动的问题。清干净或临时移出后再跑。
python3 scripts/ci/check_style.py && python3 scripts/ci/check_tree_doc.py \
    && python3 scripts/ci/check_layer.py && python3 scripts/ci/selftest.py

# 仿真（需要派生镜像；宿主缺 docker / nav2 / ros_gz / point_lio 时只能跳过这两步）
docker build -t diesel_sim:humble-fortress docker/
ros2 launch diesel_simulation_bringup simulation.launch.py headless:=true

# 调车窗口：最小集（rviz/sim.rviz）
ros2 launch diesel_simulation_bringup navigation_sim.launch.py gui:=true rviz:=true

# /map 发布者取证（D60）：期望「1 个发布者 /map_server」且生命周期 active
ros2 topic info /map -v
ros2 lifecycle get /map_server
# 两个都不该出现：/diesel/sentry/map_server（修前错位）、根上没有 map_server（修前 manager 找错）
ros2 node list | grep -F map_server

# 里程计漂移量具（D31）：起点必须落在 y≈2.0 的干净走廊，y=4 那条走 1.35 m 就撞墙
ros2 launch diesel_simulation_bringup simulation.launch.py headless:=true x:=1.0 y:=2.0
# 另开终端：转换工具 + point_lio（参数见 config/point_lio_sim.yaml），然后
python3 src/diesel_simulation_bringup/scripts/accept.py pio --settle 8 --stop 4
# 期望 move_max_xy_err≈0.03 m、verdict=PASS；把 point_lio 的 preprocess.timestamp_unit
# 改成 0 再跑，应当变成 0.10 m / FAIL —— 那是被证伪的"修复"，量具会拦住它
# 与 a3 同跑、分清里程计漂移与配准漂移：
python3 src/diesel_simulation_bringup/scripts/accept.py pio --passive --duration 180

# 调车窗口：全量视图（I11，已实现；开窗回执待容器）
ros2 launch diesel_simulation_bringup navigation_sim.launch.py rviz:=true rviz_config:=tune.rviz
src/diesel_simulation_bringup/scripts/sim_up.sh --gui --tune   # 等价简写

# 调车窗口：其余入口要等 M5 后续阶段，下面几条现在跑会报参数/文件不存在
# ros2 launch diesel_simulation_bringup navigation_sim.launch.py rqt:=true                          # I13
# python3 scripts/tune_report.py                                                                   # I15
# ros2 run foxglove_bridge foxglove_bridge   # I16，浏览器开 https://studio.foxglove.dev 连接
```

窗口只能在 `diesel_sim:humble-fortress` 容器里开（宿主无 `rviz2` / `rqt` / `gz`），
需要把 X11 递进容器（`-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`）。
