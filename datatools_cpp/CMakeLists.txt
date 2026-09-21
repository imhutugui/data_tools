cmake_minimum_required(VERSION 3.16)
project(datatools_cpp VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ------------------------------------------------------------------
# 路径配置
# ------------------------------------------------------------------
# proto_gen 生成的 C++ 头文件路径（可外部覆盖）
set(DATATOOLS_CPP_PROTO_GEN_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../standalone_odometry/proto_gen/cpp/ros2_std/gen
    CACHE PATH "Path to pre-generated proto C++ headers")

# .proto 源文件根目录（自动重新生成时使用）
set(DATATOOLS_CPP_PROTO_SRC_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../standalone_odometry/proto_gen/cpp/ros2_std
    CACHE PATH "Root directory of .proto sources used for local regeneration")

# ------------------------------------------------------------------
# 可选组件
# ------------------------------------------------------------------
option(DATATOOLS_CPP_ENABLE_ZMQ "Enable ZMQ backend" ON)
option(DATATOOLS_CPP_ENABLE_ECAL "Enable eCAL backend (Linux/Windows)" OFF)
option(DATATOOLS_CPP_ENABLE_WS "Enable WebSocket (Foxglove v1) backend" OFF)
option(DATATOOLS_CPP_PROTO_AUTOGEN
    "Regenerate C++ proto with the local protoc when pre-generated code is missing or incompatible"
    ON)

if(NOT DATATOOLS_CPP_ENABLE_ZMQ AND NOT DATATOOLS_CPP_ENABLE_ECAL
        AND NOT DATATOOLS_CPP_ENABLE_WS)
    message(FATAL_ERROR "Enable at least one backend: ZMQ and/or eCAL and/or WS")
endif()

find_package(Threads REQUIRED)

# ------------------------------------------------------------------
# proto 代码来源解析
# ------------------------------------------------------------------
# 仓库中的预生成 proto 代码可能是用比本机更新的 protobuf 生成的
# （例如带 `google/protobuf/runtime_version.h` 硬校验的 gencode），
# 与本机 protobuf runtime 不兼容。此时自动用本机 protoc 重新生成。
find_package(Protobuf QUIET)

set(_datatools_proto_include_dir "${DATATOOLS_CPP_PROTO_GEN_DIR}")
set(_datatools_proto_sources "")

file(GLOB_RECURSE DATATOOLS_CPP_PREGEN_PROTO_CC
    "${DATATOOLS_CPP_PROTO_GEN_DIR}/*.pb.cc")

set(DATATOOLS_CPP_PREGEN_PROTO_COMPATIBLE FALSE)
if(Protobuf_FOUND AND DATATOOLS_CPP_PREGEN_PROTO_CC)
    # 用一次 try_compile 探测预生成代码能否被本机 protobuf 编译
    file(GLOB_RECURSE _datatools_pregen_pb_h
        "${DATATOOLS_CPP_PROTO_GEN_DIR}/*.pb.h")
    if(_datatools_pregen_pb_h)
        list(GET _datatools_pregen_pb_h 0 _datatools_probe_header)
        file(RELATIVE_PATH _datatools_probe_header_rel
            "${DATATOOLS_CPP_PROTO_GEN_DIR}" "${_datatools_probe_header}")

        set(_datatools_probe_src
            "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/datatools_proto_probe.cpp")
        file(WRITE "${_datatools_probe_src}"
            "#include \"${_datatools_probe_header_rel}\"\n"
            "int main() { return 0; }\n")

        set(_datatools_probe_includes "${Protobuf_INCLUDE_DIRS}")
        list(APPEND _datatools_probe_includes "${DATATOOLS_CPP_PROTO_GEN_DIR}")

        try_compile(DATATOOLS_CPP_PREGEN_PROTO_COMPATIBLE
            "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/datatools_proto_probe"
            "${_datatools_probe_src}"
            CMAKE_FLAGS
                "-DCMAKE_CXX_STANDARD=17"
                "-DCMAKE_CXX_STANDARD_REQUIRED=ON"
                "-DINCLUDE_DIRECTORIES=${_datatools_probe_includes}"
            OUTPUT_VARIABLE _datatools_probe_log)

        if(DATATOOLS_CPP_PREGEN_PROTO_COMPATIBLE)
            message(STATUS
                "datatools_cpp: using pre-generated proto in ${DATATOOLS_CPP_PROTO_GEN_DIR}")
        else()
            message(STATUS
                "datatools_cpp: pre-generated proto is incompatible with local "
                "protobuf ${Protobuf_VERSION}")
        endif()
    endif()
endif()

if(NOT DATATOOLS_CPP_PREGEN_PROTO_COMPATIBLE AND DATATOOLS_CPP_PROTO_AUTOGEN)
    if(NOT Protobuf_FOUND OR NOT Protobuf_PROTOC_EXECUTABLE)
        message(WARNING
            "datatools_cpp: pre-generated proto is missing/incompatible and no local "
            "protoc was found; proto parsing helpers may not compile. "
            "Install protobuf-compiler (protoc) or set DATATOOLS_CPP_PROTO_GEN_DIR.")
    else()
        file(GLOB_RECURSE _datatools_proto_files
            "${DATATOOLS_CPP_PROTO_SRC_DIR}/*.proto")

        if(NOT _datatools_proto_files)
            message(FATAL_ERROR
                "datatools_cpp: cannot regenerate proto — no .proto files found under "
                "${DATATOOLS_CPP_PROTO_SRC_DIR}. Set DATATOOLS_CPP_PROTO_SRC_DIR.")
        endif()

        set(_datatools_autogen_dir "${CMAKE_CURRENT_BINARY_DIR}/proto_gen")
        set(_datatools_autogen_outputs "")
        set(_datatools_autogen_cc "")
        foreach(_proto IN LISTS _datatools_proto_files)
            file(RELATIVE_PATH _rel "${DATATOOLS_CPP_PROTO_SRC_DIR}" "${_proto}")
            string(REGEX REPLACE "\\.proto$" ".pb.cc" _rel_cc "${_rel}")
            string(REGEX REPLACE "\\.proto$" ".pb.h" _rel_h "${_rel}")
            list(APPEND _datatools_autogen_cc "${_datatools_autogen_dir}/${_rel_cc}")
            list(APPEND _datatools_autogen_outputs
                "${_datatools_autogen_dir}/${_rel_cc}"
                "${_datatools_autogen_dir}/${_rel_h}")
        endforeach()

        add_custom_command(
            OUTPUT ${_datatools_autogen_outputs}
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${_datatools_autogen_dir}"
            COMMAND "${Protobuf_PROTOC_EXECUTABLE}" --cpp_out "${_datatools_autogen_dir}"
                    -I "${DATATOOLS_CPP_PROTO_SRC_DIR}"
                    ${_datatools_proto_files}
            DEPENDS ${_datatools_proto_files}
            COMMENT "datatools_cpp: regenerating C++ proto with local protoc"
            VERBATIM)

        add_custom_target(datatools_cpp_proto DEPENDS ${_datatools_autogen_outputs})

        list(LENGTH _datatools_autogen_cc _autogen_count)
        message(STATUS
            "datatools_cpp: will regenerate ${_autogen_count} proto sources with "
            "${Protobuf_PROTOC_EXECUTABLE} (${Protobuf_VERSION}) into ${_datatools_autogen_dir}")

        set(_datatools_proto_include_dir "${_datatools_autogen_dir}")
        set(_datatools_proto_sources "${_datatools_autogen_cc}")
    endif()
endif()

# ------------------------------------------------------------------
# 库 target
# ------------------------------------------------------------------
add_library(datatools_cpp)

target_include_directories(datatools_cpp
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PUBLIC  ${_datatools_proto_include_dir}
)

target_link_libraries(datatools_cpp
    PUBLIC Threads::Threads
)

# proto 源码（自动生成优先，否则用仓库预生成）
set(_datatools_proto_cc "${_datatools_proto_sources}")
if(NOT _datatools_proto_cc)
    set(_datatools_proto_cc "${DATATOOLS_CPP_PREGEN_PROTO_CC}")
endif()
if(_datatools_proto_cc)
    list(LENGTH _datatools_proto_cc _proto_cc_count)
    target_sources(datatools_cpp PRIVATE ${_datatools_proto_cc})
    if(TARGET datatools_cpp_proto)
        add_dependencies(datatools_cpp datatools_cpp_proto)
    endif()
    message(STATUS "datatools_cpp: compiling ${_proto_cc_count} proto .cc files")
endif()

# protobuf（proto 解析必需）
if(Protobuf_FOUND)
    target_link_libraries(datatools_cpp
        PUBLIC protobuf::libprotobuf)
    target_compile_definitions(datatools_cpp PUBLIC DATATOOLS_CPP_HAS_PROTOBUF=1)
else()
    message(WARNING "protobuf not found: proto parsing helpers will not be usable")
endif()

# --- ZMQ 后端 ---
if(DATATOOLS_CPP_ENABLE_ZMQ)
    find_package(ZMQ QUIET)
    if(NOT ZMQ_FOUND)
        # 部分发行版不提供 ZMQConfig.cmake，退化为手动查找
        find_path(DATATOOLS_ZMQ_INCLUDE_DIR zmq.h)
        find_library(DATATOOLS_ZMQ_LIBRARY NAMES zmq libzmq)
        if(DATATOOLS_ZMQ_INCLUDE_DIR AND DATATOOLS_ZMQ_LIBRARY)
            add_library(ZMQ::ZMQ UNKNOWN IMPORTED)
            set_target_properties(ZMQ::ZMQ PROPERTIES
                IMPORTED_LOCATION "${DATATOOLS_ZMQ_LIBRARY}"
                INTERFACE_INCLUDE_DIRECTORIES "${DATATOOLS_ZMQ_INCLUDE_DIR}")
            set(ZMQ_FOUND TRUE)
        endif()
    endif()
    if(NOT ZMQ_FOUND)
        message(FATAL_ERROR
            "DATATOOLS_CPP_ENABLE_ZMQ=ON but libzmq was not found. "
            "Install libzmq3-dev / zeromq, or configure with "
            "-DDATATOOLS_CPP_ENABLE_ZMQ=OFF")
    endif()
    target_sources(datatools_cpp PRIVATE
        src/message_consumer.cpp
        src/message_publisher.cpp
    )
    target_link_libraries(datatools_cpp PUBLIC ZMQ::ZMQ)
    target_compile_definitions(datatools_cpp PUBLIC DATATOOLS_CPP_HAS_ZMQ=1)
    message(STATUS "datatools_cpp: ZMQ backend enabled")
endif()

# --- eCAL 后端 ---
if(DATATOOLS_CPP_ENABLE_ECAL)
    find_package(eCAL QUIET)
    if(NOT eCAL_FOUND)
        message(FATAL_ERROR
            "DATATOOLS_CPP_ENABLE_ECAL=ON but eCAL was not found. "
            "Install eCAL 5.x (https://github.com/eclipse-ecal/ecal) or "
            "pass -DeCAL_DIR=/path/to/eCAL/lib/cmake/eCAL")
    endif()
    target_sources(datatools_cpp PRIVATE
        src/ecal_runtime.cpp
        src/ecal_publisher.cpp
        src/ecal_consumer.cpp
    )
    target_link_libraries(datatools_cpp PUBLIC eCAL::core)
    target_compile_definitions(datatools_cpp PUBLIC DATATOOLS_CPP_HAS_ECAL=1)
    message(STATUS "datatools_cpp: eCAL backend enabled (${eCAL_VERSION_STRING})")
endif()

# --- WebSocket (Foxglove v1) 后端 ---
if(DATATOOLS_CPP_ENABLE_WS)
    # Boost.Beast（头文件）+ Boost.System。
    # 注意：CMake 4.x 已移除 FindBoost 模块，这里依赖 Boost 自身的
    # BoostConfig.cmake（config 模式），Boost 1.70+ 均提供。
    find_package(Boost QUIET COMPONENTS system)
    if(NOT Boost_FOUND)
        message(FATAL_ERROR
            "DATATOOLS_CPP_ENABLE_WS=ON but Boost.Beast/Asio was not found. "
            "Install libboost-dev libboost-system-dev (>= 1.70), or configure "
            "with -DDATATOOLS_CPP_ENABLE_WS=OFF")
    endif()
    target_sources(datatools_cpp PRIVATE
        src/ws_protocol.cpp
        src/ws_session.cpp
        src/ws_publisher.cpp
        src/ws_subscriber_protocol.cpp
        src/ws_subscriber_session.cpp
        src/ws_subscriber.cpp
    )
    target_link_libraries(datatools_cpp PUBLIC Boost::system)
    target_compile_definitions(datatools_cpp PUBLIC DATATOOLS_CPP_HAS_WS=1)

    # 可选：OpenSSL → WsSubscriber 支持 wss://（TLS）。
    # 找不到时只关闭 wss://（ws:// 仍可用）。
    find_package(OpenSSL QUIET)
    if(OpenSSL_FOUND)
        target_link_libraries(datatools_cpp PUBLIC OpenSSL::SSL OpenSSL::Crypto)
        target_compile_definitions(datatools_cpp PUBLIC DATATOOLS_CPP_HAS_TLS=1)
        message(STATUS
            "datatools_cpp: TLS (wss://) enabled (OpenSSL ${OPENSSL_VERSION})")
    else()
        message(STATUS
            "datatools_cpp: OpenSSL not found — wss:// disabled (ws:// only)")
    endif()
    message(STATUS
        "datatools_cpp: WebSocket backend enabled (Boost ${Boost_VERSION}, Beast)")
endif()

# ------------------------------------------------------------------
# 示例可执行文件
# ------------------------------------------------------------------
# 示例会 include 生成的 proto 头文件；若走了自动生成，确保它们先于示例编译。
function(datatools_cpp_add_example target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE datatools_cpp)
    if(TARGET datatools_cpp_proto)
        add_dependencies(${target} datatools_cpp_proto)
    endif()
endfunction()

# 单元自检合集（json_lite + proto schema 合并为一个可执行文件，子命令选择）：
#   datatools_cpp_unit_test json | schema | (无参=全部)
# CTest 名称保持 proto_schema / json_lite 不变。proto schema 部分仅依赖
# protobuf + 生成的 proto，不需要 ZMQ / eCAL / WS；json 部分仅依赖库头文件。
# 注意：json 部分不需要 WS 依赖（json_lite.hpp 无第三方依赖），因此统一放在
# Protobuf_FOUND 下注册，与原先两个测试的可注册条件一致。
if(Protobuf_FOUND)
    datatools_cpp_add_example(datatools_cpp_unit_test
        tests/test_unit.cpp)
endif()

if(DATATOOLS_CPP_ENABLE_ZMQ)
    datatools_cpp_add_example(daatools_consumer_example
        examples/consumer_example.cpp)
    datatools_cpp_add_example(daatools_producer_example
        examples/producer_example.cpp)
endif()

if(DATATOOLS_CPP_ENABLE_ECAL)
    datatools_cpp_add_example(datatools_ecal_producer_example
        examples/ecal_producer_example.cpp)
    datatools_cpp_add_example(datatools_ecal_consumer_example
        examples/ecal_consumer_example.cpp)
endif()

if(DATATOOLS_CPP_ENABLE_WS)
    datatools_cpp_add_example(datatools_ws_publisher_example
        examples/ws_publisher_example.cpp)
    datatools_cpp_add_example(datatools_ws_subscriber_example
        examples/ws_subscriber_example.cpp)
    datatools_cpp_add_example(datatools_ws_consumer_example
        examples/ws_consumer_example.cpp)
    # 快速灌帧工具（验证慢客户端丢帧路径与监控指标）
    datatools_cpp_add_example(datatools_cpp_flood_example
        examples/flood_example.cpp)

    # WsSubscriber 功能测试（订阅端 + 内嵌 1B 前缀流服务端）
    datatools_cpp_add_example(datatools_cpp_ws_subscriber_test
        tests/test_ws_subscriber.cpp)
endif()

# ------------------------------------------------------------------
# 安装（可选）
# ------------------------------------------------------------------
install(TARGETS datatools_cpp
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    INCLUDES DESTINATION include
)

# ------------------------------------------------------------------
# CTest 集成（v0.9）
# ------------------------------------------------------------------
# 一键全跑：
#   cmake -B build -DDATATOOLS_CPP_ENABLE_ECAL=ON -DDATATOOLS_CPP_ENABLE_WS=ON
#   cmake --build build
#   ctest --test-dir build --output-on-failure
#
# 设计：
#   - 每个 shell 测试脚本用**独立构建目录**（tests/*.sh 内部调用 cmake 配置/编译
#     被测组件），与当前 build 目录互不干扰；同名 target 不会冲突。
#   - 脚本缺依赖时以退出码 77 跳过 → CTest 显示为 Skipped（不计算为失败）。
#   - RUN_SERIAL：脚本间共用端口基址/系统资源，并行跑可能互相干扰，故串行。
#   - 环境变量透传：FRAMES / SKIP_* / DATATOOLS_CPP_*_BUILD_DIR 等。
option(DATATOOLS_CPP_ENABLE_TESTS "Register integration tests with CTest" ON)
if(DATATOOLS_CPP_ENABLE_TESTS)
    enable_testing()

    set(DATATOOLS_TEST_RUNNER bash)
    set(_dt_test_labels datatools_cpp)

    # --- 不依赖任何后端的单进程自检（当前 build 里的可执行文件）---
    # 单元自检合集（tests/test_unit.cpp）：CTest 名称保持不变，子命令选择部分。
    if(TARGET datatools_cpp_unit_test)
        add_test(NAME proto_schema
            COMMAND datatools_cpp_unit_test schema)
        set_tests_properties(proto_schema PROPERTIES LABELS "datatools_cpp;fast")

        add_test(NAME json_lite
            COMMAND datatools_cpp_unit_test json)
        set_tests_properties(json_lite PROPERTIES LABELS "datatools_cpp;fast")
    endif()

    # --- 跨进程集成测试（脚本自带独立构建目录）---
    # 通用参数：脚本内部自行 cmake 配置 + 编译，因此需要源码目录与构建目录变量。
    # 退出码 77 = SKIP（缺依赖）。
    if(DATATOOLS_CPP_ENABLE_ECAL)
        add_test(NAME ecal_roundtrip
            COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ecal_roundtrip.sh)
        set_tests_properties(ecal_roundtrip PROPERTIES
            TIMEOUT 600
            RUN_SERIAL TRUE
            ENVIRONMENT "FRAMES=60;SKIP_BIG=1;SKIP_OFFLINE=1"
            LABELS "datatools_cpp;ecal")
    endif()

    if(DATATOOLS_CPP_ENABLE_WS)
        add_test(NAME proto_autogen
            COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_proto_autogen.sh)
        set_tests_properties(proto_autogen PROPERTIES
            TIMEOUT 600
            RUN_SERIAL TRUE
            LABELS "datatools_cpp;cmake")

        add_test(NAME ws_roundtrip
            COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ws_roundtrip.sh)
        set_tests_properties(ws_roundtrip PROPERTIES
            TIMEOUT 600
            RUN_SERIAL TRUE
            ENVIRONMENT "FRAMES=60"
            LABELS "datatools_cpp;ws")

        add_test(NAME ws_subscriber
            COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ws_subscriber.sh)
        set_tests_properties(ws_subscriber PROPERTIES
            TIMEOUT 600
            RUN_SERIAL TRUE
            ENVIRONMENT "FRAMES=40"
            LABELS "datatools_cpp;ws")

        # 跨语言互验（C++ ↔ Python datatools，WS raw/foxglove × pub/sub + eCAL × pub/sub）。
        # 缺 python3/websockets/protobuf 时脚本退出 77 → Skipped；
        # eCAL 场景由脚本内部探测，缺依赖时仅跳过这两个场景。
        add_test(NAME xlang_interop
            COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_xlang_interop.sh)
        set_tests_properties(xlang_interop PROPERTIES
            TIMEOUT 900
            RUN_SERIAL TRUE
            ENVIRONMENT "FRAMES=40"
            LABELS "datatools_cpp;ws;xlang")
    endif()

    # --- Python 侧（datatools 包）测试套件 ---
    # 跑 datatools/tests/test_e2e.py 的 e2e/node/cross/ws 四套件；
    # 缺 Python 依赖时脚本退出 77 → Skipped。与 C++ 后端开关无关，始终注册。
    add_test(NAME datatools_py
        COMMAND ${DATATOOLS_TEST_RUNNER} ${CMAKE_CURRENT_SOURCE_DIR}/../datatools/tests/run_ctest.sh)
    set_tests_properties(datatools_py PROPERTIES
        TIMEOUT 600
        RUN_SERIAL TRUE
        LABELS "datatools_cpp;python")
endif()
