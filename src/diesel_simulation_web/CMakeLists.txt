cmake_minimum_required(VERSION 3.16)
project(diesel_simulation_web NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/browser_nav.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    enable_testing()
    add_test(NAME browser_nav COMMAND python3 test/test_browser_nav.py
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(browser_nav PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 20)
endif()

ament_package()
