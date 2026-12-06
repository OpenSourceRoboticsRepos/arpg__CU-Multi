# Headless driver for the upstream cu_multi_vis_toolkit library (built separately
# from the untouched upstream CMakeLists.txt into $TOOLKIT_DIR/build).
cmake_minimum_required(VERSION 3.5)
project(cu_multi_vis_demo)
set(CMAKE_CXX_STANDARD 14)
set(TOOLKIT_DIR "/root/CU-Multi/cu_multi_vis_toolkit" CACHE PATH "upstream toolkit")
find_package(PCL REQUIRED COMPONENTS common io visualization filters)
find_package(VTK REQUIRED COMPONENTS CommonCore CommonDataModel RenderingCore RenderingOpenGL2 CommonMath)
include_directories(${PCL_INCLUDE_DIRS} ${TOOLKIT_DIR}/include)
add_definitions(${PCL_DEFINITIONS})
add_executable(vis_demo vis_demo.cpp)
target_link_libraries(vis_demo ${TOOLKIT_DIR}/build/libcu_multi_vis_toolkit.a ${PCL_LIBRARIES} ${VTK_LIBRARIES})
