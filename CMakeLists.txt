# Copyright(c) 2020 eaibot limited.
cmake_minimum_required(VERSION 3.5)
option(YDLIDAR_ROS2_DRIVER_SUPERBUILD "Build project with it's dependencies" ON)
if(YDLIDAR_ROS2_DRIVER_SUPERBUILD)
    project(ydlidar_ros2_driver_superbuild NONE)
    include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/SuperBuild.cmake")
    return()
endif()
project(ydlidar_ros2_driver C CXX)

##################ros2#############################################
# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

####################find package#####################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rmw REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

############## YDLIDAR SDK START#####################################
#find ydlidar_sdk package
find_package(ydlidar_sdk REQUIRED)
############## YDLIDAR SDK END#####################################

# Compatibility fallback for environments where
# ament_cmake_target_dependencies is installed without defining
# ament_target_dependencies().
if(NOT COMMAND ament_target_dependencies)
  function(ament_target_dependencies target)
    foreach(dependency IN LISTS ARGN)
      if(TARGET "${dependency}::${dependency}")
        target_link_libraries("${target}" "${dependency}::${dependency}")
      else()
        if(DEFINED ${dependency}_INCLUDE_DIRS)
          target_include_directories("${target}" PUBLIC ${${dependency}_INCLUDE_DIRS})
        endif()
        if(DEFINED ${dependency}_LIBRARIES)
          target_link_libraries("${target}" ${${dependency}_LIBRARIES})
        endif()
        if(DEFINED ${dependency}_DEFINITIONS)
          target_compile_options("${target}" PUBLIC ${${dependency}_DEFINITIONS})
        endif()
      endif()
    endforeach()
  endfunction()
endif()

#Include directories
include_directories(
  ${PROJECT_SOURCE_DIR}
  ${PROJECT_SOURCE_DIR}/src
  ${YDLIDAR_SDK_INCLUDE_DIRS})

#link library directories
link_directories(${YDLIDAR_SDK_LIBRARY_DIRS})
link_directories(${PROJECT_BINARY_DIR}/install/lib)

#---------------------------------------------------------------------------------------
# generate component library and standalone executable
#---------------------------------------------------------------------------------------
add_library(${PROJECT_NAME}_component SHARED
    src/${PROJECT_NAME}_node.cpp)
#---------------------------------------------------------------------------------------
# link libraries
#--------------------------------------------------------------------------------------
ament_target_dependencies(${PROJECT_NAME}_component
    "rclcpp"
    "rclcpp_components"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

target_link_libraries(${PROJECT_NAME}_component
    ${YDLIDAR_SDK_LIBRARIES})

rclcpp_components_register_node(${PROJECT_NAME}_component
    PLUGIN "ydlidar_ros2_driver::YdlidarDriverNode"
    EXECUTABLE ${PROJECT_NAME}_node
)

#---------------------------------------------------------------------------------------
# generate excutable and add libraries
#---------------------------------------------------------------------------------------
add_executable(${PROJECT_NAME}_client
    src/${PROJECT_NAME}_client.cpp)
#---------------------------------------------------------------------------------------
# link libraries
#--------------------------------------------------------------------------------------
ament_target_dependencies(${PROJECT_NAME}_client
    "rclcpp"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

#---------------------------------------------------------------------------------------
# Install
#---------------------------------------------------------------------------------------
install(TARGETS
    ${PROJECT_NAME}_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)

install(TARGETS
    ${PROJECT_NAME}_client
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch params startup config
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()

