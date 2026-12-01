#!/usr/bin/env python3
"""仿真启动：场地世界 + 机器人 + ros_gz 桥。

本文件只做「起仿真」这一件事：世界、机器人、桥接。定位（point_lio +
diesel_localization）与寻路（Nav2）分别在 localization_sim.launch.py /
navigation_sim.launch.py 里，这样单独调点云时不必拖起整链。

装配输入只有三份规格（decision.md D29）：`config/fields/<field>.yaml`（场地）、
`config/robots/<robot>.yaml`（机器人）、`config/bridge.yaml`（桥接契约）。
这里不书写世界路径、机器人路径或 gz 话题——它们全部来自规格，`field:=` / `robot:=`
只在目录里有多份规格时才需要显式给出。

用法：
    ros2 launch diesel_simulation_bringup simulation.launch.py
    ros2 launch diesel_simulation_bringup simulation.launch.py gui:=true rviz:=true
    ros2 launch diesel_simulation_bringup simulation.launch.py headless:=true

`mcu_link:=true` 时额外起虚拟 USB CDC（`virtual_cdc.py`），把「上位机 ↔ 下位机」
这段链路接进仿真（README §3.2、decision.md D30）。下位机固件不在这里起：它属于
`foray_mcu` 仓，用 `mcu_firmware:=<firmware_sim 的绝对路径>` 才代起。
"""

import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from diesel_sim_tools.experiment_eval import zero_noise_sdf
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from diesel_sim_tools import bridge as bridge_contract
from diesel_sim_tools import engine_gz
from diesel_sim_tools import profile as sim_profile


def gz_bridge_arguments(share_dir, context_values, skip_ids=()):
    """从 config/bridge.yaml 生成 parameter_bridge 的参数与重映射。

    解析与渲染都在 `diesel_sim_tools.bridge`：契约里的 gz 话题是模板，用场地与机器人
    规格的占位符展开；渲染后残留占位符会抛错并指出条目 `id`，而不是生成一条
    「桥建起来了但数据全断」的参数（D20）。

    `skip_ids` 用来让出某条契约：`mcu_link:=true` 时 `cmd_vel` 归过渡桥独占
    （README §3.2 的独占约束），如果还留着这条例，两个发布者会同时写
    gz 的 `/model/<robot>/cmd_vel`，指令来源就说不清了。
    """
    entries = bridge_contract.load(bridge_contract.default_path(share_dir))
    if skip_ids:
        entries = [entry for entry in entries if entry.id not in skip_ids]
    return bridge_contract.render_entries(entries, context_values)


def cmd_vel_entry(share_dir, context_values):
    """取 `id: cmd_vel` 这条契约渲染后的 (gz_topic, ros_topic)。

    过渡桥要写的是与桥接契约**同一个** gz 话题、读的是同一个 ROS 话题；把这条契约
    当成唯一来源，就不必在这里再写一遍 `/model/{robot}/cmd_vel`（D29 的同一套口径）。
    """
    entries = bridge_contract.load(bridge_contract.default_path(share_dir))
    for entry in entries:
        if entry.id == "cmd_vel":
            gz_topic = bridge_contract.render(
                entry.gz_topic, context_values, entry_id=entry.id
            )
            ros_topic = bridge_contract.render(
                entry.ros_topic, context_values, entry_id=entry.id
            )
            return gz_topic, ros_topic
    raise bridge_contract.AssemblyError(
        "桥接契约里没有 id: cmd_vel，过渡桥无处可写（README §3.2）"
    )


def resolve_rviz_config(share_dir, value):
    """把 `rviz_config` 解析成 RViz 能直接加载的绝对路径。

    允许两种写法：`share/rviz/` 下的文件名（`sim.rviz` / `tune.rviz`），或绝对路径
    （临时改视图时不必往包里塞文件）。找不到就抛错并列出现有候选——RViz 用不存在的
    配置启动时只会开一片空窗，那比启动失败更难排查。
    """
    path = value if os.path.isabs(value) else os.path.join(share_dir, "rviz", value)
    if not os.path.isfile(path):
        rviz_dir = os.path.join(share_dir, "rviz")
        available = sorted(
            name
            for name in os.listdir(rviz_dir)
            if name.endswith(".rviz") and os.path.isfile(os.path.join(rviz_dir, name))
        )
        raise RuntimeError(
            f"rviz_config 指向的配置不存在：{path}；可用配置：{', '.join(available)}"
        )
    return path


def _static_tf(name, parent, child, xyz_rpy):
    """起一条 `parent -> child` 的静态 TF。

    外参一律按字符串吃（`static_transform_publisher` 的参数是字符串），
    数值来自 `config/robots/<robot>.yaml`，本文件不写字面量（D29）。
    """
    pose = [str(value) for value in xyz_rpy]
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "--frame-id",
            parent,
            "--child-frame-id",
            child,
            "--x",
            pose[0],
            "--y",
            pose[1],
            "--z",
            pose[2],
            "--roll",
            pose[3],
            "--pitch",
            pose[4],
            "--yaw",
            pose[5],
        ],
        parameters=[{"use_sim_time": True}],
    )


def _body_frame_actions(context, robot):
    """`base_footprint -> body`：point_lio 硬编码的机体帧（D25 / D40）。

    六分量给 0 是实测口径（D25），不是几何推导；`body_tf:=false` 用来复现 L1
    （缺这条时定位节点一帧都吃不到、状态冻在 INITIALIZING）。
    """
    if LaunchConfiguration("body_tf").perform(context) != "true":
        return []
    return [_static_tf("body_static_tf", robot.base_frame, robot.body_frame, [0.0] * 6)]


def _mcu_link_actions(context, share_dir, context_values):
    """`mcu_link:=true` 时起虚拟 CDC（以及可选的固件宿主进程）。

    虚拟 CDC 是纯 Python 脚本，装在 `lib/diesel_simulation_bringup/` 下，用
    `ExecuteProcess` 起而不是 `Node`：它不是 ROS 节点，没有参数、没有话题，
    只是把两个 PTY 端接起来。两端路径由参数给出，每轮仿真可以换名而不互相干扰。
    """
    if LaunchConfiguration("mcu_link").perform(context) != "true":
        return []
    script = os.path.join(share_dir, "..", "..", "lib", "diesel_simulation_bringup")
    script = os.path.normpath(os.path.join(script, "virtual_cdc.py"))
    actions = [
        ExecuteProcess(
            cmd=[
                script,
                "--host-link",
                LaunchConfiguration("mcu_link_host_port"),
                "--mcu-link",
                LaunchConfiguration("mcu_link_port"),
            ],
            output="screen",
        )
    ]
    gz_topic, ros_topic = cmd_vel_entry(share_dir, context_values)
    actions.append(
        Node(
            package="diesel_sim_mcu",
            executable="sim_mcu_bridge",
            parameters=[
                {
                    "port": LaunchConfiguration("mcu_link_host_port"),
                    "cmd_vel_topic": ros_topic,
                    "gz_topic": gz_topic,
                }
            ],
            output="screen",
        )
    )
    firmware = LaunchConfiguration("mcu_firmware").perform(context)
    if firmware:
        # 固件要等虚拟 CDC 把符号链接建出来：固件侧自己会按 100 ms 重试打开，
        # 所以这里不必延时等待。
        actions.append(
            ExecuteProcess(
                cmd=[firmware],
                additional_env={
                    "DIESEL_SIM_USB_CDC": LaunchConfiguration("mcu_link_port")
                },
                output="screen",
            )
        )
    return actions


def _rviz_node(context, share_dir):
    """按 `rviz` / `rviz_config` 参数决定是否起 RViz 以及加载哪份视图。"""
    if LaunchConfiguration("rviz").perform(context) != "true":
        return []
    config_path = resolve_rviz_config(
        share_dir, LaunchConfiguration("rviz_config").perform(context)
    )
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", config_path],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
    ]


def _assemble(context, share_dir):
    """按规格拼出「资源路径 + 世界 + 机器人 + 桥 + RViz」这一串动作。

    放在 OpaqueFunction 里是因为 `field:=` / `robot:=` 的取值只能在启动时确定，
    而节点参数必须在描述构建时给出最终字符串。
    """
    field = sim_profile.load_field_named(
        share_dir, LaunchConfiguration("field").perform(context)
    )
    robot = sim_profile.load_robot_named(
        share_dir, LaunchConfiguration("robot").perform(context)
    )
    gui = LaunchConfiguration("gui").perform(context) == "true"
    headless = LaunchConfiguration("headless").perform(context) == "true"
    zero_noise = LaunchConfiguration("experiment_zero_noise").perform(context) == "true"
    robot_sdf = zero_noise_sdf(robot.sdf) if zero_noise else robot.sdf

    gz_sim_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )

    actions = [
        # 世界 SDF 里的 model:// 只能靠资源路径解析；不给就是
        # `Error Code 13: Unable to find uri[model://<field>]`。
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", field.models_dir),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", field.models_dir),
    ]

    # model.sdf 里的 LivoxMid360System 插件（D32）按 filename 搜索，需把它的安装 lib
    # 目录加进 gz 系统插件搜索路径。找不到包（裸环境未建插件）就跳过——gz 会报插件缺失，
    # 但世界仍能起，便于定位问题而不是 launch 直接崩。
    try:
        livox_plugin_lib = os.path.join(get_package_prefix("diesel_sim_livox"), "lib")
        actions.append(
            AppendEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", livox_plugin_lib)
        )
    # 未装插件时 gz 会报插件缺失，那才是定位依据；launch 本身不该因此中断。
    except PackageNotFoundError:
        pass

    # -r 立刻开跑；headless 时用 -s 只跑服务器（服务器/CI 只跑物理与传感器）
    if gui:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch),
                launch_arguments={
                    "gz_args": engine_gz.world_args(
                        field.world,
                        headless=False,
                        gui_config=os.path.join(share_dir, "config", "gui.config"),
                    ),
                    "on_exit_shutdown": "true",
                }.items(),
            )
        )
    if headless:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch),
                launch_arguments={
                    "gz_args": engine_gz.world_args(field.world, headless=True),
                    "on_exit_shutdown": "true",
                }.items(),
            )
        )

    actions.append(
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=engine_gz.spawn_args(
                field.name,
                robot_sdf,
                robot.model,
                LaunchConfiguration("x"),
                LaunchConfiguration("y"),
                LaunchConfiguration("yaw"),
            ),
            output="screen",
        )
    )

    mcu_link = LaunchConfiguration("mcu_link").perform(context) == "true"
    # lidar_points 恒让出：D32 后 /livox/lidar 由 LivoxMid360System 插件直发 CustomMsg，
    # gz 无对应类型桥不了，条目只留给 A9 自检（bridge.yaml 注释）。
    skip_ids = ["lidar_points"]
    # mcu_link 时把 cmd_vel 这条桥也让给过渡桥（README §3.2 独占约束）
    if mcu_link:
        skip_ids.append("cmd_vel")
    arguments, remappings = gz_bridge_arguments(
        share_dir,
        sim_profile.assembly_context(field, robot),
        skip_ids=tuple(skip_ids),
    )
    actions.append(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=arguments,
            remappings=remappings,
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
    )
    actions.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            arguments=[robot.sdf],
            parameters=[{"use_sim_time": True, "frame_prefix": ""}],
            output="screen",
        )
    )
    # 机体系几何 TF 由上面的 robot_state_publisher 从 SDF 推出（D41）：
    # `base_footprint -> chassis -> front_mid360`。Humble 的 rsp 经 sdformat_urdf 直接吃
    # SDF，实测发布这两条静态变换，所以这里**不能**再补一条
    # `base_footprint -> front_mid360`——同一个 child 两个父会把 tf2 树拆成两棵（D25）。
    #
    # 只有 `body` 是 SDF 里不存在的帧（point_lio 硬编码的机体原点），必须另发一条静态 TF；
    # `body_tf:=false` 用来复现 L1（定位一帧也吃不到）。
    actions.append(
        OpaqueFunction(function=_body_frame_actions, kwargs={"robot": robot})
    )
    actions.append(OpaqueFunction(function=_rviz_node, kwargs={"share_dir": share_dir}))
    actions.append(
        OpaqueFunction(
            function=_mcu_link_actions,
            kwargs={
                "share_dir": share_dir,
                "context_values": sim_profile.assembly_context(field, robot),
            },
        )
    )
    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory("diesel_simulation_bringup")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "field",
                default_value="",
                description=(
                    "config/fields/ 下的场地规格名（不带 .yaml）。留空表示用目录里唯一的"
                    "那份；目录里有多份时必须显式指定"
                ),
            ),
            DeclareLaunchArgument(
                "robot",
                default_value="",
                description="config/robots/ 下的机器人规格名，留空规则同 field",
            ),
            DeclareLaunchArgument(
                "gui", default_value="false", description="开 Gazebo GUI"
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="无界面跑物理与传感器（服务器默认）",
            ),
            DeclareLaunchArgument("rviz", default_value="false", description="开 RViz"),
            DeclareLaunchArgument(
                "experiment_zero_noise",
                default_value="false",
                description="A15 实验：仅当前启动的 SDF 传感器噪声置零，不改 A2 默认模型",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value="sim.rviz",
                description=(
                    "rviz/ 下的视图文件名（sim.rviz 验收最小集 / tune.rviz 调车全量视图），"
                    "或任意绝对路径；文件不存在时启动即报错并列出候选"
                ),
            ),
            # 故障注入开关（审计 L1 / D25）：关掉即不发 `base_footprint -> body`，
            # 用于验证定位侧把缺帧表达成 LOST 而不是无限 INITIALIZING。
            DeclareLaunchArgument(
                "body_tf",
                default_value="true",
                description=(
                    "发 base_footprint -> body（point_lio 硬编码的机体帧）；"
                    "false 用来复现 L1（定位一帧也吃不到）"
                ),
            ),
            DeclareLaunchArgument(
                "x", default_value="0.0", description="初始 x（场地坐标）"
            ),
            DeclareLaunchArgument(
                "y", default_value="0.0", description="初始 y（场地坐标）"
            ),
            DeclareLaunchArgument(
                "yaw", default_value="0.0", description="初始朝向（rad）"
            ),
            DeclareLaunchArgument(
                "mcu_link",
                default_value="false",
                description=(
                    "true 时把 /cmd_vel 走虚拟 USB CDC 交给下位机固件（README §3.2、D30）；"
                    "默认 false，行为与既有验收路径一致"
                ),
            ),
            DeclareLaunchArgument(
                "mcu_link_host_port",
                default_value="/tmp/diesel_host",
                description="虚拟 CDC 的上位机端（过渡桥打开它）",
            ),
            DeclareLaunchArgument(
                "mcu_link_port",
                default_value="/tmp/diesel_mcu",
                description="虚拟 CDC 的下位机端（固件 host_sim 打开它）",
            ),
            DeclareLaunchArgument(
                "mcu_firmware",
                default_value="",
                description=(
                    "foray_mcu 的 firmware_sim 绝对路径；留空表示固件由使用者另起"
                    "（跨仓，不在本包 install）"
                ),
            ),
            # 只跑无界面渲染时才需要软件 GL；有 GPU 时设 LIBGL_ALWAYS_SOFTWARE=0
            SetEnvironmentVariable(
                "LIBGL_ALWAYS_SOFTWARE", os.environ.get("LIBGL_ALWAYS_SOFTWARE", "1")
            ),
            OpaqueFunction(function=_assemble, kwargs={"share_dir": bringup_share}),
        ]
    )
