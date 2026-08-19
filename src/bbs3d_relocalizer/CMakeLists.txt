cmake_minimum_required(VERSION 3.18)   # 3.18 起才有 CMAKE_CUDA_ARCHITECTURES
project(bbs3d_relocalizer)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ★ 3D-BBS 后端选择。
#   CPU 版在房间尺度(15x14 m)的先验图上做全 2pi 偏航搜索,实测单次几分钟都跑不完;
#   3D-BBS 本来就是 GPU 方法(上游 BUILD_CUDA 默认 ON)。真机请开 GPU:
#     colcon build --cmake-args -DUSE_GPU_BBS3D=ON
#   前提:thirdparty/3d_bbs 也要用 -DBUILD_CUDA=ON 编过(产出 libgpu_bbs3d.so)。
option(USE_GPU_BBS3D "Use CUDA build of 3D-BBS" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(OpenMP)
# libcpu_bbs3d.so / libgpu_bbs3d.so 内部用了 boost::filesystem(体素图的读写)。
# 以前靠 ${PCL_LIBRARIES} 顺带带进来,现在后端被拆成独立 target,必须显式链。
find_package(Boost REQUIRED COMPONENTS filesystem system)

if(USE_GPU_BBS3D)
  enable_language(CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    # 75 = RTX 20xx(Turing), 86 = RTX 30xx(Ampere, 含 3090)
    set(CMAKE_CUDA_ARCHITECTURES 75 86)
  endif()
  add_library(bbs_backend STATIC src/bbs_backend_gpu.cu)
  # ⚠️ **不要**开 CUDA_SEPARABLE_COMPILATION。本文件自己没有任何 device 代码 ——
  #   kernel 全在 libgpu_bbs3d.so 里,它内部已经做过设备链接。开了之后 CMake 会给
  #   可执行文件加一步 cmake_device_link,把**宿主**静态库也喂给 nvlink,直接报:
  #       nvlink fatal : Could not open input file '/usr/lib/.../libpthread.a'
  #   RESOLVE_DEVICE_SYMBOLS OFF 一并关掉,免得下游 target 又把它打开。
  set_target_properties(bbs_backend PROPERTIES
    CUDA_SEPARABLE_COMPILATION OFF
    CUDA_RESOLVE_DEVICE_SYMBOLS OFF
    POSITION_INDEPENDENT_CODE ON)
  set(BBS3D_LIB /usr/local/lib/libgpu_bbs3d.so)
  target_link_libraries(bbs_backend ${BBS3D_LIB} Boost::filesystem Boost::system)
  message(STATUS "bbs3d_relocalizer: 使用 **GPU** 后端")
else()
  add_library(bbs_backend STATIC src/bbs_backend_cpu.cpp)
  set_target_properties(bbs_backend PROPERTIES POSITION_INDEPENDENT_CODE ON)
  set(BBS3D_LIB /usr/local/lib/libcpu_bbs3d.so)
  target_link_libraries(bbs_backend ${BBS3D_LIB} Boost::filesystem Boost::system)
  message(STATUS "bbs3d_relocalizer: 使用 CPU 后端(房间尺度会很慢,见本文件顶部说明)")
endif()
target_include_directories(bbs_backend PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src /usr/local/include ${EIGEN3_INCLUDE_DIR})

add_executable(relocalizer_node src/relocalizer_node.cpp)
set_target_properties(relocalizer_node PROPERTIES CUDA_RESOLVE_DEVICE_SYMBOLS OFF)
target_include_directories(relocalizer_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src /usr/local/include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(relocalizer_node
  rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_eigen pcl_conversions)
target_link_libraries(relocalizer_node ${BBS3D_LIB} bbs_backend ${PCL_LIBRARIES})

# ★ 关掉 --as-needed,否则链不上 libcpu_bbs3d.so 里的 boost 符号:
#     undefined reference to `boost::filesystem::path::stem() const'
#   Ubuntu 默认 --as-needed,而它只认**目标文件**发出的未定义符号 ——
#   boost 是被 ${BBS3D_LIB} 这个 .so 需要的,不是被我们自己的 .o 需要的,
#   于是 ld 认定"没人要 boost"把它整个丢掉,轮到那个 .so 时符号已经没了。
#   注意这跟顺序无关:把 boost 调到 .so 后面照样不行(实测),因为判定依据是
#   "谁需要它",不是"谁排在前面"。
#   (容器构建碰巧没触发;宿主上照 setup_focal.sh --with-bbs 装完再编则必现)
#
#   三个走不通的写法,都实测过,别再走一遍:
#     · 再写一次 Boost::filesystem —— CMake 按目标名去重且保留**首次**出现的位置
#     · ${Boost_FILESYSTEM_LIBRARY} —— 现代 BoostConfig 设的是带 _RELEASE 后缀的
#       变量,不带后缀的是空值,展开后等于什么都没加
#     · -lboost_filesystem —— 原始 -l 标志被 CMake 提到库列表**前面**
target_link_options(relocalizer_node PRIVATE "-Wl,--no-as-needed")
if(OpenMP_CXX_FOUND)
  target_link_libraries(relocalizer_node OpenMP::OpenMP_CXX)
endif()

install(TARGETS relocalizer_node DESTINATION lib/${PROJECT_NAME})
ament_package()
