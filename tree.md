# tree.md — 目录结构与职责

仓根即 colcon 空间根，包一律在 `src/` 下。

> 本文件与仓库**双向一致**，由 `scripts/ci/check_tree_doc.py` 在 CI 的 `doc-sync` 作业里强制校验：
> 这里列出的每个文件必须真实存在，每个被跟踪文件也必须在这里出现。
> 新增 / 删除 / 重命名文件的提交，必须在同一次提交内更新本文件。

```
diesel_simulation/
├── README.md                                  # 本仓唯一需求来源（A0–A15 验收表、当前复现入口）
├── AGENTS.md                                  # AI / 协作者规范（组织统一版）
├── THIRD_PARTY_NOTICES.md                     # 三方来源与许可证归属链
├── LICENSE                                    # Apache-2.0 全文（本仓自有代码与文档）
├── tree.md                                    # 本文件：目录结构与职责
├── plan.md                                    # 顶部当前断点、旧阶段索引与历史档案
├── decision.md                                # 按 D 编号索引的关键取舍与原始取证
├── CODEOWNERS                                 # Review 自动分派（§7.3 要求每仓自带）
├── .diesel-layer                               # 层级声明（META）
├── .clang-format                              # C/C++ 风格，与 platform/interfaces 同一份
├── .gitignore                                 # 构建产物、运行期产物、.dsh 状态
├── pyproject.toml                             # ruff 目标版本 3.10（与 humble 对齐）
├── .github/
│   └── workflows/
│       └── ci.yml                             # 组织 CI 模板裁剪版：8 个作业
├── docker/
│   └── Dockerfile                             # 全链镜像：humble + Fortress + 上游 pin
├── scripts/
│   └── ci/
│       ├── check_style.py                     # 文件卫生门禁：LF / UTF-8 / 末尾单空行
│       ├── check_tree_doc.py                  # tree.md 与 git ls-files 双向一致
│       ├── check_layer.py                     # .diesel-layer 层级声明自洽（§6.5）
│       ├── selftest.py                        # 门禁自检：注入缺陷断言三门禁会红
│       └── tests/
│           └── test_gate_selftest.py          #   把 selftest.py 挂到 pytest 下（可追溯用例）
└── src/
    ├── diesel_rmul_2027_field/                 # 场地资源包（纯资产，无运行时节点）
    │   ├── package.xml                        #   ament_cmake，exec_depend ros_ign_gazebo
    │   ├── CMakeLists.txt                     #   安装 models/worlds/maps/docs/previews
    │   ├── docs/
    │   │   ├── RMUL_2027.md                   #   场地来源、标称尺寸、STEP 现况与旧源机回执
    │   │   └── validation/
    │   │       └── source_machine.json        #   STEP 复核与源机测量回执（旧环境）
    │   ├── maps/
    │   │   └── rmul_2027/
    │   │       ├── rmul_2027.pgm              #   官方场地栅格（占据图母本）
    │   │       ├── rmul_2027.yaml             #   栅格元数据：分辨率 / 原点
    │   │       ├── parameters.json            #   STEP 复核参数
    │   │       ├── scenario.json              #   STEP 复核场景
    │   │       ├── step_import.json           #   STEP 导入记录
    │   │       ├── step_measurements.json     #   STEP 实测尺寸
    │   │       ├── step_geometry.json.gz      #   复核中间几何（压缩，二进制）
    │   │       └── geometry_overlay.png       #   栅格与几何叠合校验图
    │   ├── models/
    │   │   └── rmul_2027/
    │   │       ├── model.config               #   gz 模型元数据
    │   │       ├── model.sdf                  #   场地模型：网格引用 + 材质
    │   │       ├── materials/
    │   │       │   └── textures/
    │   │       │       └── official_top.png   #   官方顶视图贴图
    │   │       └── meshes/
    │   │           ├── blue_highland_control_extra_pvc.dae
    │   │           ├── blue_highland_pvc_2mm.dae
    │   │           ├── blue_highland_wood.dae
    │   │           ├── blue_metal_transition.dae
    │   │           ├── blue_parapet.dae
    │   │           ├── blue_supply_extra_pvc.dae
    │   │           ├── blue_tunnel_far_support.dae
    │   │           ├── blue_tunnel_gain_extra_pvc.dae
    │   │           ├── blue_tunnel_metal_roof.dae
    │   │           ├── blue_workbench.dae
    │   │           ├── center_control_extra_pvc.dae
    │   │           ├── floor_pvc_2mm.dae
    │   │           ├── floor_wood.dae
    │   │           ├── perimeter_east.dae
    │   │           ├── perimeter_north.dae
    │   │           ├── perimeter_south.dae
    │   │           ├── perimeter_west.dae
    │   │           ├── red_highland_control_extra_pvc.dae
    │   │           ├── red_highland_pvc_2mm.dae
    │   │           ├── red_highland_wood.dae
    │   │           ├── red_metal_transition.dae
    │   │           ├── red_parapet.dae
    │   │           ├── red_supply_extra_pvc.dae
    │   │           ├── red_tunnel_far_support.dae
    │   │           ├── red_tunnel_gain_extra_pvc.dae
    │   │           ├── red_tunnel_metal_roof.dae
    │   │           ├── red_workbench.dae
    │   │           ├── step_native.dae
    │   │           └── step_textured.dae
    │   ├── previews/
    │   │   ├── overview_source_machine.png    #   源机渲染预览
    │   │   ├── overview_step_native.png       #   STEP 原生几何预览
    │   │   ├── top_source_machine.png         #   源机顶视
    │   │   └── top_step_native.png            #   STEP 顶视
    │   ├── tools/                             #   上游生成/审计脚本（只读参考，不安装）
    │   │   ├── audit_rmul_step.py             #   STEP 几何审计（OCP 可选）
    │   │   ├── check_rmul_runtime.py          #   运行时抽查：点云 / 相机 / 插件
    │   │   ├── rmul_field.py                  #   场地几何 → SDF/DAE 生成器
    │   │   ├── step_field.py                  #   STEP → 简化几何
    │   │   ├── test_rmul_field.py             #   生成器自测
    │   │   └── test_step_field.py             #   STEP 简化自测
    │   ├── worlds/
    │   │   └── rmul_2027.sdf                  #   唯一交付的世界（Fortress 口径）
    │   └── test/
    │       └── test_field_assets.py           #   资源断言：插件前缀、地图几何、网格可解析
    ├── diesel_sim_tools/                       # 装配库：引擎调用 / 桥接契约 / profile（D29）
    │   ├── package.xml                        #   ament_cmake + ament_python_install_package
    │   ├── CMakeLists.txt                     #   安装 Python 包 + A15 同戳校验单测
    │   ├── diesel_sim_tools/
    │   │   ├── __init__.py                    #   导出 AssemblyError
    │   │   ├── errors.py                      #   统一异常：装配输入不合法即启动失败
    │   │   ├── engine_gz.py                   #   gz 启动参数：资源路径 / 世界 / spawn / 真值
    │   │   ├── bridge.py                      #   桥接契约：加载、模板渲染、参数与重映射
    │   │   ├── profile.py                     #   场地与机器人规格读取 + 桥接占位符上下文
    │   │   ├── map_geometry.py                #   PGM 读取与红蓝隧道开放段坐标
    │   │   ├── experiment_eval.py             #   A15：物理真值同戳核验及可信采样时刻/base 外参换算
    │   │   └── lio_eval.py                    #   里程计漂移口径：真值插值 + 刚体对齐（D31）
    │   └── test/
    │       ├── test_engine_gz.py              #   世界/spawn 参数与缺失世界报错
    │       ├── test_bridge.py                 #   占位符缺失/残留、方向符号、契约字段校验
    │       ├── test_profile.py                #   路径解析、视场一致性、ang_bottom 口径
    │       ├── test_experiment_eval.py        #   A15：物理真值零戳/错帧/乱序/坏姿态拒绝与外参验证
    │       └── test_lio_eval.py               #   插值边界、刚体对齐、延迟不算漂移、真漂移
    ├── diesel_sim_mcu/                        # 过渡桥：上位机侧 RoboLink 会话 ↔ gz 车体（D30）
    │   ├── package.xml                        #   ament_cmake，depend diesel_platform_core
    │   ├── CMakeLists.txt                     #   找不到 diesel_platform_core 时跳过该包
    │   ├── launch/
    │   │   └── mcu_bridge.launch.py           #   单独起桥（port / cmd_vel_topic / gz_topic）
    │   ├── src/
    │   │   └── sim_mcu_bridge.cpp             #   发控制快照；固件确认后写 gz，失联归零
    │   └── test/
    │       └── test_sim_mcu_bridge.py         #   A10：失联兜底与桥接契约的静态断言
    ├── diesel_sim_livox/                       # Livox Mid-360 非重复扫描 gz sensor 插件（D32）
    │   ├── package.xml                        #   ament_cmake，livox_ros_driver2/point_lio QUIET 缺则跳过
    │   ├── CMakeLists.txt                     #   ignition-gazebo6 先于 rclcpp/livox 查找（jsoncpp 目标冲突）
    │   ├── scan_mode/
    │   │   ├── README.md                      #   官方角度表来源与快照采样时序限制
    │   │   └── mid360.csv.gz                  #   官方角度表 800000 点 = 40 帧 × 20000（line=i%4）
    │   ├── include/diesel_sim_livox/
    │   │   └── pattern.hpp                    #   PatternTable / RangeGrid / SampleFrame 纯核心 API
    │   ├── src/
    │   │   ├── pattern.cpp                    #   角度表加载 + 反深度双线性采样（不连续比 1.25）
    │   │   └── livox_mid360_system.cpp        #   GpuRays 同帧发两路点云 + Gazebo ECM 独立位姿真值
    │   └── test/
    │       ├── fixtures/
    │       │   └── mini_pattern.csv           #   小型角度表夹具（单测用）
    │       ├── pattern_test.cpp               #   34 断言：角度表 / 采样 / 帧生成
    │       ├── test_pattern.py                #   纯核心 pytest
    │       └── test_package.py                #   包断言
    ├── diesel_simulation_web/                 # 浏览器仿真测试（A14）
    │   ├── package.xml                        #   网页服务的运行依赖
    │   ├── CMakeLists.txt                      #   安装 Python 包、入口、静态网页和注册定向测试
    │   ├── diesel_simulation_web/
    │   │   ├── __init__.py                     #   浏览器仿真测试包
    │   │   ├── browser_nav.py                  #   地图、定位、真值与 Nav2 就绪快照
    │   │   ├── browser_nav_http.py             #   回环 HTTP、静态资源和命令队列
    │   │   ├── browser_nav_actions.py          #   Nav2 预览、执行、取消与结果
    │   │   ├── browser_scene.py                #   Gazebo 网格俯视投影和高度剖面
    │   │   └── browser_nav_tests.py            #   固定的验收用例与进程结果
    │   ├── scripts/
    │   │   └── browser_nav.py                  #   网页 ROS 节点可执行入口
    │   ├── web/
    │   │   ├── index.html                      #   浏览器仿真测试页
    │   │   ├── app.js                          #   地图绘制与 ROS 快照轮询
    │   │   └── style.css                       #   测试页布局和状态样式
    │   └── test/
    │       └── test_browser_nav.py             #   TF、导航任务和独立验收脚本入口
    └── diesel_simulation_bringup/              # 启动层：把仿真器接到本仓算法上
        ├── package.xml                        #   ament_cmake，exec_depend 上游与自研包
        ├── CMakeLists.txt                     #   安装 launch/config/rviz/models/map + scripts
        ├── launch/
        │   ├── simulation.launch.py           #   世界 + spawn + gz 桥；A15 零噪声仅实验临时 SDF
        │   ├── localization_sim.launch.py     #   点云 + point_lio + 定位；A15 replay_only 隔离仿真
        │   └── navigation_sim.launch.py       #   定位 + Nav2；透传 A15 实验零噪声开关（默认带噪）
        ├── config/
        │   ├── bridge.yaml                    #   桥接契约：gz 话题模板 + ROS 话题 + expect
        │   ├── fields/
        │   │   └── rmul_2027.yaml             #   场地规格：世界 / 地图 / nav2 参数 / A3 目标点
        │   ├── robots/
        │   │   └── sentry.yaml                #   机器人规格：SDF / 帧名 / 雷达装位与视场
        │   ├── gui.config                     #   gz GUI 布局（3D 视图 + 调车四面板）
        │   ├── point_lio_sim.yaml             #   point_lio 仿真参数（上游默认值）
        │   └── nav2_params_sim.yaml           #   Nav2 仿真参数（按 0.8 m 通道重标）
        ├── rviz/
        │   ├── sim.rviz                       #   验收最小集视图（TF / 原始点云 / 先验图）
        │   └── tune.rviz                      #   调车全量视图（代价图 / 规划 / 工具位）
        ├── map/
        │   ├── rmul_2027/
        │   │   ├── rmul_2027.pcd              #   定位先验点云（由网格采样）
        │   │   ├── rmul_2027.pgm              #   定位用栅格（与官方一致）
        │   │   ├── rmul_2027.yaml             #   栅格元数据
        │   │   └── manifest.yaml              #   清单契约：文件 + sha256
        │   └── nav2/                          #   派生导航图（隧道顶按底盘高度打开）
        │       ├── rmul_2027_nav.pgm          #   512x352，仅隧道开放段与官方图不同
        │       └── rmul_2027_nav.yaml         #   与官方 yaml 同分辨率/原点/阈值
        ├── models/
        │   └── diesel_sim_robot/
        │       └── model.sdf                  #   仿真机器人（底盘 + mid360 + IMU）
        ├── scripts/
        │   ├── make_pcd.py                    #   场地网格 → 先验点云（格点采样 + D33 可见性裁剪）
        │   ├── make_manifest.py               #   地图目录 → manifest.yaml（含 sha256）
        │   ├── set_initial_pose.py            #   摆位 + 调定位 Relocalize
        │   ├── make_nav_map.py                #   官方栅格 → 导航栅格（校正红蓝开放段的顶板投影）
        │   ├── accept.py                      #   A2/A3/A6/A11/A12 在线验收（雷达同戳物理真值、base 外参）
        │   ├── imu_experiment.py              #   A15 /clock 轨迹、故障注入、独立真值回放报告
        │   ├── tf_relay.py                    #   D28：全局 TF 中继进 /diesel/<robot>
        │   ├── virtual_cdc.py                 #   A10：一对 PTY 顶替 USB CDC（双向中继）
        │   ├── sim_up.sh                      #   一键起整链（--tune 调车视图；--web 浏览器）
        │   ├── tune_rqt.sh                    #   调车 rqt 面板组（缺哪个少哪个）
        │   ├── tune_report.py                 #   话题/TF/定位健康快照（--json 可脚本化）
        │   └── browser_nav.py                 #   兼容入口：用启动包配置附着网页节点
        └── test/
            ├── test_browser_scene.py          #   A14：实景剖面与派生导航地图集成回归
            ├── conftest.py                    #   pytest 收集期补 ROS 环境（缺则整进程重跑一次）
            ├── test_pcd_align.py              #   A5：点云投影 vs 官方地图 IoU
            ├── test_manifest.py               #   A4：清单契约 + 篡改检测
            ├── test_nav_map.py                #   A3：派生图差异有界 + 通道宽度断言
            ├── test_localization_sim_launch.py  #   D40：定位链不得重复发 base_footprint -> body
            ├── test_simulation_sim_launch.py  #   D40/D41：仿真链只补 body 帧，几何链由 SDF 推出
            ├── test_doc_trace.py              #   decision.md / plan.md 投影门禁本体（可单独跑）
            ├── test_doc_trace_pytest.py       #   同一份 check() 的 pytest 外壳 + 反例
            ├── test_navigation_sim_launch.py  #   D60/D61：/map 与生命周期、静态层订阅
            ├── test_navigation_sim_tf_remap.py  #   M12：Nav2 进 namespace 后 tf 话题须拉回绝对名
            ├── test_navigation_sim_zero_noise.py  #   A15：导航→定位→仿真零噪声开关透传回归
            ├── test_tune_configs.py           #   调车视图话题白名单 + gz GUI 插件名
            ├── test_tune_rqt.py               #   调车 rqt 启动器行为（语法 / 缺包 / 透传）
            ├── test_tune_report.py            #   调车快照：频率/失联判定 + --json 契约
            ├── test_imu_experiment.py         #   A15：录包合同、回放冲突与独立真值外参回归
            ├── test_mcu_link_launch.py        #   A10：mcu_link 逐层转发 + 桥接契约独占
            └── test_virtual_cdc.py            #   A10：虚拟 CDC 双向字节原样、退出不留链接
```

## 职责边界

| 目录 | 职责 | 不做什么 |
|---|---|---|
| `diesel_rmul_2027_field` | 场地几何、材质、地图基准、场地规格文档 | 不放 launch、不写节点 |
| `diesel_simulation_bringup` | 世界组装、机器人 spawn、桥接、参数、一键脚本 | 不实现定位/导航算法（那是 `diesel_localization` / `diesel_navigation`） |
| `diesel_simulation_web` | 网页资源、观测服务、Nav2 操作与验收回执 | 场地、机器人与验收工具路径由启动方提供 |
| `diesel_sim_mcu` | 过渡桥：上位机侧 RoboLink 会话 ↔ gz 车体速度（D30） | 不实现协议编解码（用 `diesel_platform::link`）；不驱动云台/发射机构 |
| `diesel_sim_livox` | Livox Mid-360 非重复扫描：官方角度表 + GpuRays 进程内采样，同帧发 CustomMsg + PointCloud2（D32） | 不做帧内运动畸变的物理仿真（单帧瞬时快照采样）；不实现定位算法 |
| `map/rmul_2027` | 定位侧先验（点云 + 栅格 + 清单） | 不做运行时修改；重新生成靠脚本 |
| `map/nav2` | 导航侧栅格（官方图的派生副本 + 差异断言） | 不改官方图；差异必须落在隧道开放段内 |
| `tools/`（field 包内） | 上游资产生成与审计脚本，供追溯 | 不被安装、不被运行时依赖 |
| `scripts/ci/` | 仓级门禁脚本，只用标准库 | 不做业务逻辑、不依赖 ROS 环境 |

## 仓级规范文件

本仓纳入组织规范（`foray_docs/repository_structure.md`）的文件与作业：

| 项 | 位置 | 强制来源 |
|---|---|---|
| CODEOWNERS | 仓根 | §7.3（必须在本仓，组织 `.github` 里那份不生效） |
| CI | `.github/workflows/ci.yml` | §6.4（复制组织模板并按技术栈裁剪） |
| 层级声明 | `.diesel-layer` | §6.5（CI `layer-check` 校验） |
| C/C++ 风格 | `.clang-format` | §6.6 |
| Python 风格 | `pyproject.toml`（ruff + black） | §6.6 |
