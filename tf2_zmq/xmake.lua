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

-- /Zc:preprocessor: MSVC 一致性预处理器（**全局**，所有 target；理由见
-- datatools_cpp/xmake.lua 同段注释）。
if is_plat("windows") then
    add_cxflags("/Zc:preprocessor", {force = true})
end

-- ============================================================================
-- 选项
-- ============================================================================

option("shared",   {default = true,  showmenu = true,
                    description = "Build tf2_zmq as a shared library (default); --shared=n falls back to static"})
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

-- 统一日志 lpp (Log++, ETHZ ASL, BSD-3, header-only) 位于仓库根 thirdparty/lpp，
-- 与 datatools_cpp 共用同一份副本（单一事实来源）。
local LPP_DIR = path.join(os.projectdir(), "../thirdparty/lpp")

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

-- ⚠️ Windows/macOS 每个 add_requires 都带 {system = false}：只允许从 xrepo 源码安装，
-- 禁止回退到 vcpkg/conan/系统包管理器（xmake 只要看到环境里的 VCPKG_ROOT
-- 就会把 vcpkg 当可用后端：detect/sdks/find_vcpkgdir.lua:45；
-- 候选顺序见 package/manager/find_package.lua:44-82）。
-- 加这个是为了把"纯 xrepo"**锁死**：拿不到就明确报错，不会静默换源
-- 换成版本不同的另一套库。详见 datatools_cpp/xmake.lua 里同段注释。
--
-- R9/Linux（2026-09-26）：Linux 上一律改用**系统包**——
--   protobuf: libprotobuf-dev + protobuf-compiler（Ubuntu 22.04 = 3.12.4，
--     与 eCAL deb 构建所用版本同源），绕开 xrepo protobuf-cpp 22+ 拖带的
--     abseil 静态库循环依赖（GNU ld 单向扫描链不过，verify_linux §8 缺陷 A）。
--   zeromq: libzmq3-dev（cppzmq 只是 zmq.hpp 头文件，系统包自带）。
-- Linux 上不引入任何 xrepo 包。
if not is_plat("linux") then
    -- ⚠️ shared = true 与 datatools_cpp 同理由：进程里必须只有一份 protobuf
    --    运行时（描述符池是 libprotobuf 的进程级单例，静态链 = 每个模块一份）。
    --    详见 datatools_cpp/xmake.lua 依赖段注释。
    add_requires("protobuf-cpp", {system = false, configs = {shared = true}})
    -- abseil 保持静态，理由同 datatools_cpp（共享 abseil 会让 protoc.exe
    -- 找不到另一个包 bin 目录里的 absl_*.dll）。
    add_requires("protoc",       {system = false})
    add_requires("zeromq",       {system = false})
    add_requires("cppzmq",       {system = false})
end

-- ============================================================================
-- 库 target
-- ============================================================================

target("tf2_zmq")
    set_kind(has_config("shared") and "shared" or "static")
    -- 符号导出（2026-10-24）：Windows 下由 xmake 扫全部 .obj 自动生成
    -- export_all.def → 链接器产出 .dll + 导入库，源码不需要 __declspec。
    -- export_classes=true 连 C++ 类（vtable / RTTI / 成员函数）一起导出。
    -- ⚠️ 规则内部 assert(is_shared())，只能挂在动态库形态上；非 Windows 平台
    --    规则直接 return（ELF/Mach-O 默认全可见）。
    if has_config("shared") then
        add_rules("utils.symbols.export_all", {export_classes = true})
        -- 运行期定位同目录的 libtf2_zmq.so / .dylib。
        add_rpathdirs(is_plat("macosx", "iphoneos") and "@loader_path" or "$ORIGIN")
    end

    -- 源码
    add_files("src/*.cpp")

    -- Linux: /usr/bin/protoc 交给内置 rule（见文件头依赖段说明）。
    if is_plat("linux") then
        on_load(function (target)
            if not os.isfile("/usr/include/google/protobuf/message.h") then
                raise("system protobuf not found: sudo apt install libprotobuf-dev protobuf-compiler")
            end
            if os.isfile("/usr/bin/protoc") then
                target:data_set("protobuf.protoc", "/usr/bin/protoc")
            end
        end)
    end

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
        -- protoc 空壳包只在非 Linux 引入（Linux 用 /usr/bin/protoc，见上 on_load）。
        if not is_plat("linux") then
            add_packages("protoc")
        end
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

    -- 统一日志: lpp (Log++, ETHZ ASL, BSD-3, header-only)
    --   头文件: <仓库根>/thirdparty/lpp/{log++.h, datatools_logging.hpp}
    --   用法  : #include "datatools_logging.hpp"; LOG(W, "TF 超时")
    --   MODE_LPP 必须由编译器命令行给出（早于任何 include），否则 log++.h 会
    --   退化成 MODE_DEFAULT 并 #warning。
    --   public: examples/ 用同一套日志，靠 add_deps 传播过去。
    add_includedirs(LPP_DIR, {public = true})
    add_defines("MODE_LPP", {public = true})

    -- public: 公开头与生成的 .pb.h 都要 include <google/protobuf/...>，
    -- 下游（examples / 使用方）必须能拿到 protobuf 的头文件路径，
    -- 否则会 C1083 找不到 google/protobuf/*.h。
    -- Linux: 系统 libprotobuf.so，链接挂在静态库的 syslinks 上，随 add_deps
    -- 传播到最终可执行文件的链接行（生成码在 .a 里引用 protobuf 符号，
    -- syslinks 位于其后，GNU ld 单向扫描成立）。
    if is_plat("linux") then
        add_syslinks("protobuf", "zmq")
    else
        add_packages("protobuf-cpp", {public = true})
        add_packages("zeromq", "cppzmq")
    end

    -- ----------------------------------------------------------------
    -- 符号导出
    -- visibility_control.h 的三态设计：STATIC / BUILDING_DLL / 默认(import)
    -- ⚠️ 2026-10-24：BUILDING_DLL 分支对应的 TF2_ZMQ_EXPORT 已在头文件里
    --    置空（导出交给 utils.symbols.export_all 生成的 .def），这里只管开关。
    --    消费方仍然走 dllimport —— MSVC 对数据符号（vtable/RTTI/静态成员）
    --    只在声明 dllimport 时才取导入地址表，不声明会 LNK2001。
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
            -- 运行期定位同目录的 libtf2_zmq.so / .dylib（Linux 不搜 exe 所在目录）。
            if has_config("shared") and not is_plat("windows") then
                add_rpathdirs(is_plat("macosx", "iphoneos") and "@loader_path" or "$ORIGIN")
            end
            -- protobuf/zmq 在 Linux 走系统库，链接由 tf2_zmq 的 syslinks 传播。
            if not is_plat("linux") then
                add_packages("protobuf-cpp", "zeromq", "cppzmq")
            end
            set_group("examples")
            if is_plat("windows") then
                add_cxflags("/bigobj", {force = true})
            end
    end
end

-- ============================================================================
-- e2e 任务
-- ============================================================================
-- 注意: 任务名不能叫 "test" —— 那会覆盖 xmake 内置的 `xmake test`。
-- 注意: task() 作用域只暴露 set_category / set_menu / on_run 三个 API，
--       没有 set_description —— 描述文字必须写进 set_menu{ description = ... }
--       （详见 datatools_cpp/xmake.lua 里同段注释）。
--
-- ⚠️ 本 task 用到的 API 已用最小项目逐个验证过（try/catch 可用、os.iorunv 在
-- 子进程非零退出时会 raise 且可被 catch、process.openv():wait() 能拿到真实
-- 退出码、cprint 颜色可用），但**完整 e2e 尚未在本机跑通**：本机沙箱无外网，
-- `xmake f` 会静默卡在下载包（实测 15 分钟零文件活动）。有网环境首次运行
-- `xmake e2e` 时请留意这一步。
task("e2e")
    set_menu {
        usage = "xmake e2e",
        description = "Build and run the tf2_zmq test binaries (examples/*_test)"
    }
    on_run(function ()
        -- 测试二进制定义在 examples 分组里（见上文 tf2_examples），
        -- examples=n 时这些 target 根本不存在。
        -- ⚠️ 不能用 get_config("examples") 判断：xmake 3.x 实测在 task 域 /
        -- 纯内省命令下，对「未显式写入过配置」的选项一律返回 false（默认 true
        -- 也读不到），会误报。改成直接探测 target 是否存在。
        local has_tests = false
        try {
            function ()
                os.iorunv("xmake", {"show", "-t", "tf2_basic_test"})
                has_tests = true
            end,
            catch {
                function (errors)
                    has_tests = false
                end
            }
        }
        if not has_tests then
            raise("e2e needs --examples=y: the *_test targets live in the examples group")
        end

        import("core.base.process")

        os.runv("xmake", {"build", "-y"})

        local tests = {
            "tf2_basic_test",
            "static_transform_test",
            "transform_operations_test",
            -- ZMQ 集成测试：同进程内用线程跑 broadcaster/listener
            "zmq_integration_test",
            -- 子进程集成测试：fork/exec 真实 OS 进程，Windows 上返回 77（SKIP）
            "subprocess_integration_test",
        }

        local passed, failed, skipped = {}, {}, {}
        for _, name in ipairs(tests) do
            cprint("${bright}===== tf2_zmq e2e: %s =====${clear}", name)
            -- ⚠️ 必须用 process.openv + wait() 取退出码，不能用 os.runv：
            --    os.runv 在子进程退出码非 0 时直接 raise，而
            --    subprocess_integration_test 在 Windows 上按约定返回 77（SKIP），
            --    77 同样是非 0，会被误判成失败。
            local proc = process.openv("xmake", {"run", name})
            local _, code = proc:wait(-1)
            if code == 0 then
                table.insert(passed, name)
            elseif code == 77 then
                -- 77 = SKIP，与 datatools_cpp/tests/run_tests.py 的约定一致
                table.insert(skipped, name)
                cprint("${yellow}  SKIP${clear} %s (exit 77)", name)
            else
                table.insert(failed, name)
                cprint("${red}  FAIL${clear} %s (exit %s)", name, tostring(code))
            end
        end

        cprint("")
        cprint("${bright}tf2_zmq e2e summary${clear}: %d passed, %d failed, %d skipped",
               #passed, #failed, #skipped)
        if #skipped > 0 then
            cprint("  skipped: %s", table.concat(skipped, ", "))
        end
        if #failed > 0 then
            raise("tf2_zmq e2e FAILED: " .. table.concat(failed, ", "))
        end
        cprint("${green}tf2_zmq e2e PASS${clear}")
    end)
task_end()
