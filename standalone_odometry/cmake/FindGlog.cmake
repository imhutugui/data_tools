# FindGlog.cmake — fallback for platforms without glog's CMake config
# (e.g. Ubuntu 20.04 ships libgoogle-glog-dev with pkgconfig only).
# Defines Glog_FOUND, Glog_INCLUDE_DIRS, Glog_LIBRARIES.
#
# 注意：不要在这里创建 glog::glog target —— Ceres 2.2 自带的 FindGlog.cmake
# 会无保护地 add_library(glog::glog)，先建过 target 会导致重复定义错误。

find_path(Glog_INCLUDE_DIR NAMES glog/logging.h)
find_library(Glog_LIBRARY NAMES glog)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(Glog REQUIRED_VARS Glog_LIBRARY Glog_INCLUDE_DIR)

if(Glog_FOUND)
    set(Glog_INCLUDE_DIRS ${Glog_INCLUDE_DIR})
    set(Glog_LIBRARIES ${Glog_LIBRARY})
    # CMakeLists 混用两种大小写（${Glog_INCLUDE_DIRS} / ${GLOG_LIBRARIES}），都导出
    set(GLOG_INCLUDE_DIRS ${Glog_INCLUDE_DIR})
    set(GLOG_LIBRARIES ${Glog_LIBRARY})
endif()

mark_as_advanced(Glog_INCLUDE_DIR Glog_LIBRARY)
