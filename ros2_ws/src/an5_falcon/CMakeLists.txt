cmake_minimum_required(VERSION 3.8)
project(an5_falcon)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# libnifalcon (https://github.com/libnifalcon/libnifalcon) compilada localmente.
# Por defecto ~/drivers/libnifalcon (con build/lib); se puede cambiar con
#   colcon build --cmake-args -DNIFALCON_ROOT=/ruta/a/libnifalcon
set(NIFALCON_ROOT "$ENV{HOME}/drivers/libnifalcon" CACHE PATH "Raiz de libnifalcon")
find_path(NIFALCON_INCLUDE_DIR falcon/core/FalconDevice.h
  HINTS ${NIFALCON_ROOT}/include /usr/local/include /usr/include)
find_library(NIFALCON_LIBRARY NAMES nifalcon
  HINTS ${NIFALCON_ROOT}/build/lib ${NIFALCON_ROOT}/lib /usr/local/lib)
if(NOT NIFALCON_INCLUDE_DIR OR NOT NIFALCON_LIBRARY)
  message(FATAL_ERROR "No se encontro libnifalcon. Indica -DNIFALCON_ROOT=... (actual: ${NIFALCON_ROOT})")
endif()
message(STATUS "libnifalcon: ${NIFALCON_LIBRARY}")

add_executable(falcon_node src/falcon_node.cpp src/falcon_bridge.cpp)
target_include_directories(falcon_node PRIVATE include ${NIFALCON_INCLUDE_DIR})
target_link_libraries(falcon_node ${NIFALCON_LIBRARY} pthread)
ament_target_dependencies(falcon_node rclcpp std_msgs std_srvs geometry_msgs sensor_msgs)
# La libnifalcon se instala junto al paquete (lib/), asi el nodo no depende de
# LD_LIBRARY_PATH ni de la ruta de compilacion.
set_target_properties(falcon_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")

install(TARGETS falcon_node DESTINATION lib/${PROJECT_NAME})
get_filename_component(NIFALCON_LIB_DIR ${NIFALCON_LIBRARY} DIRECTORY)
file(GLOB NIFALCON_SO "${NIFALCON_LIB_DIR}/libnifalcon.so*")
install(FILES ${NIFALCON_SO} DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
