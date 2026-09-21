-- ============================================================================
-- tf2_zmq — 跨平台构建脚本（xmake）
--
-- 支持平台: Ubuntu / macOS / Windows
--
-- 常用命令:
--   xmake f -m release                     # 配置
--   xmake                                  # 构建库与示例
--   xmake build tf2_basic_test && xmake run tf2_basic_test
--
-- 说明: 原构建脚本为 CMakeLists.txt（含 examples/CMakeLists.txt）。
-- ============================================================================

set_project("tf2_zmq")
set_version("1.0.0")
set_xmakever("3.0.0")
set_languages("c++17")
set_encodings("utf-8")

-- ============================================================================
-- 选项
-- ============================================================================

option("shared",   {default = false, showmenu = true,
                    description = "Build tf2_zmq as a shared library instead of static"})
option("examples", {default = true,  showmenu = true,
                    description = "Build the examples/ targets"})
option("proto_autogen", {default = true, showmenu = true,
                    description = "Regenerate proto C++ with the local protoc instead of using pre-generated code"})
option("proto_src_dir", {default = "", showmenu = true,
                    description = "Root directory of .proto sources (default: ../proto/interfaces/proto_from_ros2)"})
option("proto_dir", {default = "", showmenu = true,
                     description = "Directory holding pre-generated proto C++ code (default: ../proto/cpp_ros2)"})

-- ============================================================================
-- 路径
-- ============================================================================
-- proto 代码来源有两条路：
--   proto_autogen=y（默认）用本机 protoc 从 .proto 重新生成；
--   proto_autogen=n 直接编译仓库里预生成的 .pb.cc。
--
-- 默认值取自动生成的原因：仓库预生成代码（proto/cpp_ros2）由某个特定版本的
-- protoc 产出，其头文件带 gencode 版本硬校验
--   #error "Protobuf C++ gencode is built with an incompatible version of ..."
-- 与本机 protobuf runtime 不匹配时直接编译失败（MSVC 报 C1189）——这在
-- xrepo 装的 protobuf 36.0 上必然发生。重新生成可彻底消除该耦合。
--
-- .proto 源位于 proto/interfaces/proto_from_ros2（cpp_ros2 就是它的生成产物）。
local _proto_src_opt = get_config("proto_src_dir")
local PROTO_SRC_DIR = (_proto_src_opt and _proto_src_opt ~= "") and _proto_src_opt
    or path.join(os.projectdir(), "../proto/interfaces/proto_from_ros2")

local _proto_opt = get_config("proto_dir")
local PROTO_GEN_DIR = (_proto_opt and _proto_opt ~= "") and _proto_opt
    or path.join(os.projectdir(), "../proto/cpp_ros2")

-- 见 datatools_cpp/xmake.lua 同名变量的注释：内置 protobuf.cpp rule 生成 .pb.cc
-- 的路径来自「源文件目录」并做 ..→__ 消毒（core/project/target.lua:1684），
-- 而 --cpp_out 用的是 path.join(rootdir, proto_rootdir)（proto.lua:115）纯拼接。
-- 两者要落到同一目录，proto_rootdir 必须是「同样消毒后」的相对路径。
local PROTO_SRC_REL = path.relative(PROTO_SRC_DIR, os.projectdir()) or PROTO_SRC_DIR
local PROTO_ROOT_FOR_RULE = PROTO_SRC_REL:gsub("%.%.", "__")

-- 本库实际使用的 proto 接口（相对 proto 根、不含扩展名）。
-- 与 CMake 版逐一对齐，避免引入无关的生成代码造成编译量膨胀。
local TF2_PROTO_STEMS = {
    "geometry_msgs/msg/TransformStamped",
    "geometry_msgs/msg/Transform",
    "geometry_msgs/msg/Vector3",
    "geometry_msgs/msg/Quaternion",
    "geometry_msgs/msg/Point",
    "geometry_msgs/msg/Point32",
    "geometry_msgs/msg/Pose",
    "geometry_msgs/msg/Twist",
    "std_msgs/msg/Header",
    "builtin_interfaces/msg/Time",
    "builtin_interfaces/msg/Duration",
    "tf2_msgs/msg/TFMessage",
    "tf2_msgs/msg/TF2Error",
}

-- ============================================================================
-- 依赖
-- ============================================================================

-- ⚠️ 每个 add_requires 都带 {system = false}：只允许从 xrepo 源码安装，
-- 禁止回退到 vcpkg/conan/系统包管理器（xmake 只要看到环境里的 VCPKG_ROOT
-- 就会把 vcpkg 当可用后端：detect/sdks/find_vcpkgdir.lua:45；
-- 候选顺序见 package/manager/find_package.lua:44-82）。
-- 加这个是为了把"纯 xrepo"**锁死**：拿不到就明确报错，不会静默换源
-- 换成版本不同的另一套库。详见 datatools_cpp/xmake.lua 里同段注释。
add_requires("protobuf-cpp", {system = false})
add_requires("protoc",       {system = false})
add_requires("zeromq",       {system = false})
add_requires("cppzmq",       {system = false})

-- ============================================================================
-- 库 target
-- ============================================================================

target("tf2_zmq")
    set_kind(has_config("shared") and "shared" or "static")

    -- 源码
    add_files("src/*.cpp")

    -- proto 代码：默认用本机 protoc 从 .proto 重新生成（见文件头路径段说明），
    -- 可选回退到仓库预生成代码。
    if has_config("proto_autogen") then
        add_rules("protobuf.cpp")
        for _, stem in ipairs(TF2_PROTO_STEMS) do
            add_files(path.join(PROTO_SRC_DIR, stem .. ".proto"), {
                proto_rootdir = PROTO_ROOT_FOR_RULE,
                proto_flags = {"-I" .. PROTO_SRC_REL},
                proto_public = true
            })
        end
        add_packages("protoc")
    else
        for _, stem in ipairs(TF2_PROTO_STEMS) do
            add_files(path.join(PROTO_GEN_DIR, stem .. ".pb.cc"))
        end
        -- 预生成的 .pb.h 位于 PROTO_GEN_DIR 下（如 geometry_msgs/msg/Transform.pb.h），
        -- 需要公开给下游与示例，否则示例 include 不到。
        add_includedirs(PROTO_GEN_DIR, {public = true})
    end

    -- 头文件路径
    add_includedirs("include", {public = true})

    -- public: 公开头与生成的 .pb.h 都要 include <google/protobuf/...>，
    -- 下游（examples / 使用方）必须能拿到 protobuf 的头文件路径，
    -- 否则会 C1083 找不到 google/protobuf/*.h。
    add_packages("protobuf-cpp", {public = true})
    add_packages("zeromq", "cppzmq")

    -- ----------------------------------------------------------------
    -- 符号导出
    -- visibility_control.h 的三态设计：STATIC / BUILDING_DLL / 默认(import)
    -- ----------------------------------------------------------------
    if has_config("shared") then
        add_defines("TF2_ZMQ_BUILDING_DLL")             -- 库自身 → dllexport
    else
        add_defines("TF2_ZMQ_STATIC", {public = true})  -- 静态库 → 无 __declspec
    end

    -- ----------------------------------------------------------------
    -- 平台差异
    -- ----------------------------------------------------------------
    if is_plat("windows") then
        add_defines("WIN32_LEAN_AND_MEAN", "NOMINMAX", "_WIN32_WINNT=0x0601",
                    {public = true})
        add_syslinks("ws2_32", "mswsock")
        add_cxflags("/bigobj", {force = true})
        add_cxflags("/wd4267", "/wd4244", "/wd4996", {force = true})
    end

    -- 编译告警（与 CMake 版保持一致）
    if is_plat("windows") then
        add_cxflags("/W3", {force = true})
    else
        add_cxflags("-Wall", "-Wextra", "-Wno-unused-parameter",
                    "-Wno-deprecated-declarations", {force = true})
    end

-- ============================================================================
-- 示例与测试
-- ============================================================================
-- 全部链接 tf2_zmq；proto 的 include 路径由库的 public includedirs 传递。
if has_config("examples") then
    local tf2_examples = {
        "tf2_broadcaster_example",
        "tf2_listener_example",
        "tf2_basic_test",
        "static_broadcaster_example",
        "static_transform_test",
        "transform_operations_test",
        -- ZMQ 集成测试：两个进程通过 ZMQ 传输 TF 数据
        "zmq_integration_test",
        -- 子进程集成测试：以独立 OS 进程启动上述示例
        "subprocess_integration_test",
    }

    for _, name in ipairs(tf2_examples) do
        target(name)
            set_kind("binary")
            add_files("examples/" .. name .. ".cpp")
            add_deps("tf2_zmq")
            add_packages("protobuf-cpp", "zeromq", "cppzmq")
            set_group("examples")
            if is_plat("windows") then
                add_cxflags("/bigobj", {force = true})
            end
    end
end
