cmake_minimum_required(VERSION 3.10)
project(ctrl_ros2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Parse package.xml for ament
ament_package_xml()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TorqueState.msg"
)
set(dirEigen "third_party/eigen3")
set(dirGlfw "third_party/glfw")
set(dirPino "third_party/pinocchio")
set(dirJson "third_party/jsoncpp")
set(dirQuill "third_party/quill")

set(libURDF "third_party/urdfdom")

set(incFmt "third_party/quill/quill/bundled")
set(incBoost "third_party/boost")
set(incMujoco "third_party/mujoco")
set(incQP "third_party/qpOASES")

set(allDir ${dirEigen} ${dirGlfw} ${dirPino} ${dirJson} ${dirQuill})
set(allLib ${allDir} ${libURDF})
set(allInc ${allDir} ${incFmt} ${incBoost} ${incMujoco} ${incQP})

include_directories(${allInc})
include_directories("algorithm")
include_directories("common")
include_directories("include")
include_directories("math")
include_directories("sim_interface")

message(${CMAKE_SYSTEM_PROCESSOR})
if(${CMAKE_CXX_COMPILER} MATCHES "aarch64" OR ${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
	list(APPEND allLib "third_party/mujoco/lin_arm64")
	list(APPEND allLib "third_party/qpOASES/lin_arm64")
else()
	list(APPEND allLib "third_party/mujoco/lin_x64")
	list(APPEND allLib "third_party/qpOASES/lin_x64")
endif()
link_directories(${allLib})

# Ensure MuJoCo shared library is found at runtime
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
if(${CMAKE_CXX_COMPILER} MATCHES "aarch64" OR ${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
  list(APPEND CMAKE_INSTALL_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/lin_arm64")
else()
  list(APPEND CMAKE_INSTALL_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/lin_x64")
endif()
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_BUILD_RPATH "${CMAKE_INSTALL_RPATH}")

file(GLOB C_SOURCES *.c)
file(GLOB CPP_SOURCES *.cpp algorithm/*.cpp common/*.cpp math/*.cpp sim_interface/*.cpp)
file(GLOB HEADER_FILES *.h algorithm/*.h common/*.h math/*.h sim_interface/*.h)
set(SOURCES ${C_SOURCES} ${CPP_SOURCES} ${HEADER_FILES})
set(corLibs pinocchio urdfdom_model tinyxml console_bridge jsoncpp quill)
set(simLibs glfw3)#mujoco区分x86/arm的方式不一样，在上面按link目录区分

#根据架构，处理连接库
set(sysCoreLibs)
set(sysSimLibs)
if(${CMAKE_CXX_COMPILER} MATCHES "aarch64" OR ${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
	message("linux arm64架构")
	foreach(lib ${corLibs})
		list(APPEND sysCoreLibs ${lib}_lin_arm64)
	endforeach()
	foreach(lib ${simLibs})
		list(APPEND sysSimLibs ${lib}_lin_arm64)
	endforeach()
	list(APPEND sysSimLibs dl)#arm 需要 -ldl
else()
	message("linux x64架构")
	foreach(lib ${corLibs})
		list(APPEND sysCoreLibs ${lib}_lin_x64)
	endforeach()
	foreach(lib ${simLibs})
		list(APPEND sysSimLibs ${lib}_lin_x64)
	endforeach()
endif()


#生成控制核心库
add_library(core ${SOURCES})
target_link_libraries(core ${sysCoreLibs} pthread mujoco qpOASES ${sysSimLibs})

install(TARGETS core
	LIBRARY DESTINATION lib
)

add_executable(sim_node src/main_node.cpp src/mujoco_node.cpp)
ament_target_dependencies(sim_node rclcpp rclcpp_components sensor_msgs)
target_link_libraries(sim_node core mujoco qpOASES ${sysSimLibs} dl)
rosidl_target_interfaces(sim_node ${PROJECT_NAME} rosidl_typesupport_cpp)

# Ensure the runtime linker can find libcore.so next to the sim_node binary.
# This adds $ORIGIN (the binary directory) to the RUNPATH so libcore.so
# located in build/ctrl_ros2 is found when running the executable.
if(${CMAKE_CXX_COMPILER} MATCHES "aarch64" OR ${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
	set(MUJOCO_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/lin_arm64")
else()
	set(MUJOCO_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/lin_x64")
endif()

# Ensure the runtime linker can find libcore.so next to the sim_node binary
# and also the MuJoCo shared library in the third_party directory.
set_target_properties(sim_node PROPERTIES
	BUILD_WITH_INSTALL_RPATH TRUE
	INSTALL_RPATH "$ORIGIN:$ORIGIN/..:${MUJOCO_RPATH}"
	INSTALL_RPATH_USE_LINK_PATH TRUE
)

install(TARGETS sim_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/torque_plotter.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/run_sim_node.sh
	DESTINATION lib/${PROJECT_NAME}
)

ament_package()
