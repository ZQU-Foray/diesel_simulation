cmake_minimum_required(VERSION 3.8)
project(diesel_simulation_bringup NONE)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY launch config rviz models web
    DESTINATION share/${PROJECT_NAME}
)

install(
    DIRECTORY map
    DESTINATION share/${PROJECT_NAME}
)

install(
    PROGRAMS scripts/make_pcd.py scripts/make_manifest.py scripts/make_nav_map.py
             scripts/set_initial_pose.py scripts/accept.py scripts/tf_relay.py
             scripts/virtual_cdc.py scripts/sim_up.sh scripts/tune_rqt.sh
             scripts/tune_report.py scripts/imu_experiment.py scripts/browser_nav.py
    DESTINATION lib/${PROJECT_NAME}
)

install(
    FILES scripts/browser_nav_http.py scripts/browser_nav_actions.py scripts/browser_nav_tests.py
          scripts/browser_scene.py
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    # 纯 python 断言用原生 ctest（ament_add_test 需要 gtest 风格结果文件）
    enable_testing()

    add_test(NAME browser_nav COMMAND python3 test/test_browser_nav.py
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(browser_nav PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 20)

    add_test(NAME browser_scene COMMAND python3 test/test_browser_scene.py
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(browser_scene PROPERTIES TIMEOUT 20)

    # A4：清单自洽 + 栅格改 1 字节必须被检出
    add_test(
        NAME manifest_consistency
        COMMAND python3 test/test_manifest.py map/rmul_2027
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # A5：由网格采样的点云投影 vs 官方地图，占据 IoU 必须 ≥ 0.90
    add_test(
        NAME pcd_align
        COMMAND python3 test/test_pcd_align.py
                --pcd map/rmul_2027/rmul_2027.pcd
                --grid map/rmul_2027/rmul_2027.pgm
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
    set_tests_properties(pcd_align PROPERTIES TIMEOUT 120)

    # A3 前置：派生导航栅格只许打开隧道开放段，且走廊宽度够规划
    add_test(
        NAME nav_map
        COMMAND python3 test/test_nav_map.py
                --official-pgm ../diesel_rmul_2027_field/maps/rmul_2027/rmul_2027.pgm
                --official-yaml ../diesel_rmul_2027_field/maps/rmul_2027/rmul_2027.yaml
                --parameters ../diesel_rmul_2027_field/maps/rmul_2027/parameters.json
                --nav-pgm map/nav2/rmul_2027_nav.pgm
                --nav-yaml map/nav2/rmul_2027_nav.yaml
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # 调车 rqt 面板组：脚本语法 + 缺包时的行为（宿主没有 rqt 也能跑）
    add_test(
        NAME tune_rqt
        COMMAND python3 test/test_tune_rqt.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # 调车健康快照：频率/失联判定与 --json 契约（纯函数，宿主即可跑）
    add_test(
        NAME tune_report
        COMMAND python3 test/test_tune_report.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # 调车视图：rviz/tune.rviz 的话题白名单、sim.rviz 最小集不许被改、gz GUI 插件名
    add_test(
        NAME tune_configs
        COMMAND python3 test/test_tune_configs.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # L1 / D40：仿真链必须发 `base_footprint -> body` 与 `base_footprint -> front_mid360`
    # （point_lio 硬编码 body；RViz 的 Fixed Frame 取雷达帧，缺任一条都只能靠肉眼发现）
    add_test(
        NAME simulation_sim_tf
        COMMAND python3 test/test_simulation_sim_launch.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # D40：定位链不许再发同一对父子（include 了 simulation.launch.py，两处各发一份即拆树）
    add_test(
        NAME localization_sim_tf
        COMMAND python3 test/test_localization_sim_launch.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # D40：decision.md / plan.md 必须与代码同步（编号连续、本轮决策落点、引用路径存在）
    # 直接跑 test/ 下的文件：ctest 会先在 build/ 目录反射一遍测试名再执行，
    # 相对路径此时不再指向源码树（曾因此让 CI 报 "file or directory not found"）。
    add_test(
        NAME doc_trace
        COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_doc_trace_pytest.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/..
    )

    # M12：Nav2 进 namespace 后 tf/tf_static 必须拉回绝对名（否则代价地图永远等不到 odom）
    add_test(
        NAME navigation_sim_tf_remap
        COMMAND python3 test/test_navigation_sim_tf_remap.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # D60：`/map` 的发布者与它的 lifecycle manager 必须同命名空间
    # （名字对不上时 map_server 永不 configure，/map 静默零发布）
    add_test(
        NAME navigation_sim_map_namespace
        COMMAND python3 test/test_navigation_sim_launch.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # A15：`experiment_zero_noise` 必须从导航经定位一路透到仿真/SDF（漏一层就静默退回带噪）
    add_test(
        NAME navigation_sim_zero_noise
        COMMAND python3 -m pytest test/test_navigation_sim_zero_noise.py -q
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # A10：虚拟 CDC 必须逐字节透传（改写字节会让 RoboLink 的 CRC 以极难定位的姿态失败）
    add_test(
        NAME virtual_cdc
        COMMAND python3 test/test_virtual_cdc.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
    set_tests_properties(virtual_cdc PROPERTIES TIMEOUT 60)

    add_test(
        NAME imu_experiment
        COMMAND python3 -m pytest test/test_imu_experiment.py -q
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )

    # A10：mcu_link 必须从 sim_up.sh 一路透到仿真层（漏转发只会静默退回直连 gz）
    add_test(
        NAME mcu_link_launch
        COMMAND python3 test/test_mcu_link_launch.py
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
endif()

ament_package()
