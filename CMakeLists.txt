cmake_minimum_required(VERSION 3.14)
project(carm_tool LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    # 设置为当前构建目录下的 install 文件夹
    set(CMAKE_INSTALL_PREFIX "${CMAKE_BINARY_DIR}/../install" CACHE PATH "Installation directory" FORCE)
endif()

# 工作区中 arm_control/lib 存在同名 libcarm_tool.so 且排在 LD_LIBRARY_PATH 前部。
# 使用 DT_RPATH（--disable-new-dtags）使其优先级高于 LD_LIBRARY_PATH，
# 确保始终加载本包构建/安装的库。
if(UNIX AND NOT APPLE)
    add_link_options(-Wl,--disable-new-dtags)
    set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")
    set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
endif()

find_package(Threads REQUIRED)
find_package(jsoncpp REQUIRED)

# 库
add_library(${PROJECT_NAME} SHARED 
    src/carm_tool.cpp
)
target_link_libraries(${PROJECT_NAME} 
    PUBLIC
        jsoncpp
    PRIVATE
        Threads::Threads
)
target_include_directories(${PROJECT_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>  # 公开自己的头文件
        $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
    PRIVATE
        ${jsoncpp_INCLUDE_DIRS}
)

# 齿轮齿条夹爪库（独立库，避免 damiao.h 中非内联全局符号与 carm_tool 冲突）
add_library(carm_rack_pinion SHARED 
    src/rack_pinion_gripper.cpp
)
target_link_libraries(carm_rack_pinion
    PUBLIC
        jsoncpp
    PRIVATE
        Threads::Threads
)
target_include_directories(carm_rack_pinion
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${jsoncpp_INCLUDE_DIRS}
)

# 鳄式夹爪库
add_library(carm_crocodile SHARED
    src/crocodile_gripper.cpp
)
target_link_libraries(carm_crocodile
    PUBLIC
        jsoncpp
    PRIVATE
        Threads::Threads
)
target_include_directories(carm_crocodile
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${jsoncpp_INCLUDE_DIRS}
)

# 运行文件
add_executable(gripper_demo_node src/gripper_demo.cpp)
target_link_libraries(gripper_demo_node 
    PRIVATE 
        ${PROJECT_NAME}
        Threads::Threads
)
target_include_directories(gripper_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(handle_demo_node src/handle_demo.cpp)
target_link_libraries(handle_demo_node
    PRIVATE
        ${PROJECT_NAME}
        Threads::Threads
)
target_include_directories(handle_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(screwdriver_demo_node src/screwdriver_demo.cpp)
target_link_libraries(screwdriver_demo_node 
    PRIVATE 
        ${PROJECT_NAME}
        Threads::Threads
)
target_include_directories(screwdriver_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(rack_pinion_demo_node src/rack_pinion_demo.cpp)
target_link_libraries(rack_pinion_demo_node 
    PRIVATE 
        carm_rack_pinion
        Threads::Threads
)
target_include_directories(rack_pinion_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(crocodile_demo_node src/crocodile_demo.cpp)
target_link_libraries(crocodile_demo_node
    PRIVATE
        carm_crocodile
        Threads::Threads
)
target_include_directories(crocodile_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(dual_crocodile_demo_node src/crocodile_demo.cpp)
target_compile_definitions(dual_crocodile_demo_node
    PRIVATE
        DEFAULT_KINEMATICS_NAME="dual_crocodile_kinematics"
)
target_link_libraries(dual_crocodile_demo_node
    PRIVATE
        carm_crocodile
        Threads::Threads
)
target_include_directories(dual_crocodile_demo_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)


install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION lib          # .so 文件
    ARCHIVE DESTINATION lib          # .a 文件
    RUNTIME DESTINATION bin          # Windows .dll 文件
    INCLUDES DESTINATION include     # 公共头文件
)

install(TARGETS carm_rack_pinion
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(TARGETS carm_crocodile
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/. DESTINATION include
    FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
    PATTERN "*.hxx"
)

install(TARGETS 
    gripper_demo_node 
    handle_demo_node
    screwdriver_demo_node
    rack_pinion_demo_node
    crocodile_demo_node
    dual_crocodile_demo_node
    RUNTIME DESTINATION bin
)
