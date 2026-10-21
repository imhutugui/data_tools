-- ============================================================================
-- datatools_cpp — 跨平台构建脚本（xmake）
--
-- 支持平台: Ubuntu / macOS / Windows
--
-- 常用命令:
--   xmake f -m release                 # 默认: ZMQ 后端 + 静态库 + 单元自检
--   xmake f -m release --ws=y --ecal=y # 三后端全开
--   xmake f -m release --shared=y      # 构建共享库（Windows 下即 DLL）
--   xmake build                        # 编译
--   xmake e2e                          # 跑测试（Python 驱动，见 tests/run_tests.py）
--
-- Windows（在 Git Bash / MSYS2 里调用时必须加 --host=windows，否则 host 被判成
-- msys 而解析 [host] 包失败；在 PowerShell / cmd 下不需要这个参数）:
--   xmake f -m release --host=windows --toolchain=msvc --zmq=y --ws=y --tls=n
--   xmake
--
-- 首次配置会把依赖源码下载并现场编译（protobuf / protoc / zeromq / cppzmq /
-- boost / openssl），是一次性成本，之后走 ~/.xmake 缓存。
--
-- 说明: 历史上本文件是 CMakeLists.txt。迁移到 xmake 的主要原因之一是
-- CMake 的 FindBoost 在 CMake 4.x 被移除、且 Windows 上需要额外处理
-- 符号导出与 SDK 探测；xmake 对这三件事都有内置支持（见下方注释）。
-- ============================================================================

set_project("datatools_cpp")
set_version("1.1.0")
set_xmakever("3.0.0")
set_languages("c++17")
-- Windows/MSVC 下同时指定源码字符集与执行字符集为 UTF-8，
-- 否则源码里的中文注释/字符串会按 GBK 解析而告警或乱码。
set_encodings("utf-8")

-- /Zc:preprocessor: MSVC 一致性预处理器（**全局**，所有 target 都要——
-- 写在单个 target 里不会随 add_deps 传播，examples/tests 依旧用旧行为）。
-- lpp 的变参宏套变参宏（LOGF→LOG→LPP_VA_SELECT）在传统预处理器下计数错误、
-- 误派发到 LOG_1 报 C4002/C2838/C2086（MSVC 2026 实测）；GCC/Clang 不受影响。
if is_plat("windows") then
    add_cxflags("/Zc:preprocessor", {force = true})
end

-- ============================================================================
-- 选项
-- ============================================================================

option("zmq",     {default = true,  showmenu = true,
                   description = "Enable ZMQ backend (libzmq + cppzmq)"})
option("ecal",    {default = false, showmenu = true,
                   description = "Enable eCAL backend (Linux/Windows only)"})
option("ws",      {default = false, showmenu = true,
                   description = "Enable WebSocket (Foxglove v1) backend via Boost.Beast"})
option("tls",     {default = true,  showmenu = true,
                   description = "Enable wss:// (TLS) for WsSubscriber when --ws=y (needs OpenSSL)"})
option("shared",  {default = false, showmenu = true,
                   description = "Build datatools_cpp as a shared library instead of static"})
option("source",   {default = true,  showmenu = true,
                   description = "Enable data source layer (ROS1 bag / MCAP readers + converters)"})
option("proto_autogen", {default = true, showmenu = true,
                   description = "Generate C++ proto code with protoc at build time"})
option("proto_src_dir", {default = "", showmenu = true,
                   description = "Root directory containing .proto sources (overrides the default)"})
option("proto_prebuilt_dir", {default = "", showmenu = true,
                   description = "Directory holding pre-generated .pb.cc/.pb.h (used when --proto_autogen=n)"})
option("zstd",    {default = false, showmenu = true,
                   description = "Enable zstd-compressed MCAP chunks (needs xrepo package zstd)"})
option("ecal_version", {default = "auto", showmenu = true,
                   description = "eCAL version to build against (e.g. 5.12.7); auto = do not define version macros"})
option("examples", {default = true, showmenu = true,
                   description = "Build the examples/ targets"})
option("tests",    {default = true, showmenu = true,
                   description = "Build the tests/ targets and register xmake tests"})

-- 注意: xmake 的 Lua 沙箱在 xmake.lua 顶层不提供 error()/raise()/assert()，
-- 因此「至少启用一个后端」的校验放在 target 的 on_load 里（那里 raise() 可用）。

-- ============================================================================
-- 路径
-- ============================================================================
-- proto 单一事实来源在本仓库 proto/ros2_std/（R1 迁移：原先借用
-- ../standalone_odometry/proto_gen/cpp/ros2_std，该目录是测试脚手架、已计划删除）。
-- 可用 --proto_src_dir=... 覆盖。
-- 注意: 用 os.scriptdir() 而不是 os.projectdir()（均配置期求值，不能用
-- $(projectdir) 构建期变量）。本文件会被 slam_common 批次 C3 用 includes()
-- 拉进它的构建图（DATATOOLS_INTEGRATION_DESIGN.md §4.1 模式 A），那时
-- projectdir 是对方的仓库根，按它推本仓路径会全部指错地方；scriptdir 恒为
-- 本文件所在目录，独立构建时两者相同，行为不变。
local _proto_opt = get_config("proto_src_dir")
-- path.normalize 消除中间 ..（scriptdir/../proto → 干净绝对路径）。
-- ⚠️ 独立构建时 proto 目录在 projectdir（本仓 datatools_cpp/）之外，若路径
-- 含未归一化的 ..，xmake 会报 unknown source file: ..\proto\...（2026-10-01
-- eCAL 独立构建实测）；干净绝对路径则无此问题（zmq + --proto_src_dir 已验证）。
local PROTO_SRC_DIR = path.normalize(((_proto_opt and _proto_opt ~= "") and _proto_opt
    or path.join(os.scriptdir(), "../proto/ros2_std")))

-- 仓库自带的预生成代码（历史路径: <proto_root>/gen）
local _prebuilt_opt = get_config("proto_prebuilt_dir")
local PROTO_PREBUILT_DIR = (_prebuilt_opt and _prebuilt_opt ~= "") and _prebuilt_opt
    or path.join(PROTO_SRC_DIR, "gen")

-- 传给内置 protobuf.cpp rule 的 proto_rootdir（见下方 add_files 处注释）。
-- xmake 用「源文件目录」算生成路径，并在 core/project/target.lua:1684 做
--     relativedir = relativedir:gsub("%.%.", "__")
-- 把 .. 消毒成 __（防止生成路径越出 build 目录）；而 --cpp_out 用的是
-- proto.lua:115 的 path.join(rootdir, proto_rootdir) 纯字符串拼接，不做消毒。
-- 两者必须落到同一个目录，所以这里传的值也得是「同样消毒后」的形式。
local PROTO_SRC_REL = path.relative(PROTO_SRC_DIR, os.projectdir()) or PROTO_SRC_DIR
local PROTO_ROOT_FOR_RULE = PROTO_SRC_REL:gsub("%.%.", "__")

-- 统一日志 lpp (Log++, ETHZ ASL, BSD-3, header-only) 位于仓库根 thirdparty/lpp，
-- 与 standalone_odometry / tf2_zmq 共用同一份副本（单一事实来源）。
-- 同样用 os.scriptdir()（理由见上方 PROTO_SRC_DIR 注释）：被 slam_common
-- includes() 拉进对方构建图时，要拿到的仍是**本仓**那份 lpp，而不是对方的。
local LPP_DIR = path.join(os.scriptdir(), "../thirdparty/lpp")

-- ============================================================================
-- 依赖
-- ============================================================================
-- 依赖策略: 全部走 xmake-repo（xrepo），不依赖系统包管理器，也不走 vcpkg。
-- 三平台同一份清单：Ubuntu / macOS / Windows 都是
--   xmake f -m release && xmake
-- 首次配置会把包源码拉下来本地编译，之后走 ~/.xmake 缓存（一次性成本）。
--
-- 注意: 若全局配置里存在 `pkg_searchdirs`（`xmake g` 可查），xmake 会优先去
-- 那棵树里找同名库，从而绕过 xrepo。要保持"纯 xrepo"，应确保它为空：
--   xmake g --pkg_searchdirs=
-- （清 `--vcpkg=` 是**不够的**，见下面 {system = false} 的说明。）
--
-- 包名注意: xmake-repo 中 protobuf 的 C++ 运行时包名是 "protobuf-cpp"
-- （不是 "protobuf"，那是 protobuf-c 的别名），编译器是独立的 "protoc" 包。
--
-- ⚠️ 每个 add_requires 都带 {system = false}：只允许从 xrepo 源码安装，
-- 禁止回退到 vcpkg/conan/系统包管理器。理由：xmake 只要看到环境里的
-- VCPKG_ROOT 就把 vcpkg 当可用后端（detect/sdks/find_vcpkgdir.lua:45），
-- 包查找顺序是 xmake(xrepo) → vcpkg → conan → …（package/manager/find_package.lua:44-82），
-- 而 {system = false} 会把候选管理器砍到只剩 xrepo —— 拿不到就明确报错，
-- 不会静默换成另一套（版本不同的）库。
-- 本项目当前没有被 vcpkg 接管，加这个是为了**锁死**，避免以后某次 xrepo
-- 解析失败时悄悄换源。
-- protobuf 运行时的选择：
--   默认（无 eCAL）→ xrepo 的 protobuf-cpp + protoc；
--   --ecal=y      → 必须用 eCAL 自带的那一份（eCAL 安装树内含 google/protobuf
--                    头文件 + libprotobuf.lib + protoc.exe，ecal 包已通过
--                    sysincludedirs/linkdirs/PATH 导出）。两套 protobuf 混链会出
--                    LNK2019/2001（pb.cc 用 A 版头文件编译、链到 B 版运行时，
--                    internal 符号全对不上），所以 eCAL 开启时不引入 xrepo 版。
if not has_config("ecal") then
    -- ⚠️ 这里**故意不** add_requires("protoc")。
    --
    -- 背景：protobuf-cpp 从 22.0 起依赖 abseil
    --   （packages/p/protobuf-cpp/xmake.lua:108-112），装机上已成功装好
    --   abseil 20260107.1（两个 installdir，被 protobuf-cpp 36.0 的两个实例复用）。
    --   但 `protoc` 包是 set_kind("binary") 的**空壳包**（on_install 为空），
    --   它靠 `add_deps("protobuf-cpp")` 拿 protoc 可执行文件 —— 这会另起
    --   **第三个** protobuf-cpp 实例，连带要装第三个 abseil（实例名 abseil#1），
    --   而该实例的 CMake configure 在本机失败：
    --       CMake Error at CMakeLists.txt:26 (project): CMAKE_CXX_COMPILER not found
    --   失败发生在 configure 阶段，是 `--ws=y` 套件**唯一的阻塞点**。
    --   （此前误记为"websockets API 变更 / 沙箱无网"——实测与 Python 侧无关，
    --    tarball 也是已缓存的，根因就是这个多余实例。）
    --
    -- 解法：protoc 直接从已装好的 protobuf-cpp 的 installdir/bin 取
    --   （tools 配置默认 ON，36.0 的 installdir 里确实有 protoc.exe），
    --   在库 target 的 on_load 里用 target:data_set("protobuf.protoc", <path>) 传给
    --   内置 rule（rules/protobuf/proto.lua:34 优先读这个 data key）。
    --   好处：不新增包实例、不需要网络、protoc 与 runtime 版本天然一致。
    --
    -- R9/Linux（2026-09-26）：Linux 上一律改用**系统 protobuf**（libprotobuf-dev +
    -- protobuf-compiler，Ubuntu 22.04 = 3.12.4，正是 eCAL deb 构建所用版本），
    -- 不引入 xrepo protobuf-cpp —— 22+ 版本拖着 abseil（60+ 相互引用的静态库），
    -- GNU ld 单向扫描链不过（verify_linux 实测 19 个 undefined reference，
    -- 手动 -Wl,--start-group 重链可过，即 §8 缺陷 A）。系统 protobuf 是 .so，
    -- 无静态库序问题；protoc 与 runtime 同源，版本天然一致。Windows/macOS 维持 xrepo。
    if not is_plat("linux") then
        add_requires("protobuf-cpp", {system = false})
    end
end

if has_config("zmq") then
    -- cppzmq 是 zmq.hpp 头文件封装，依赖 zeromq 本体。
    add_requires("zeromq", {system = false})
    add_requires("cppzmq", {system = false})
end

if has_config("ecal") and not is_plat("linux") then
    -- eCAL 是本机预装（xrepo 包只做探测/链接，见 xmake-repo packages/e/ecal），
    -- system = true 走包里的 on_fetch。安装根取 ECAL_HOME（未设时包内回退 D:/Programs/eCAL）。
    -- Linux 走系统 deb（Ubuntu 22.04: ecal 6.1.1，头/库都在系统默认路径），
    -- 直接 add_syslinks，见 target 内 eCAL 分支；不引入 xrepo ecal 包。
    local ecal_opts = {system = true}
    local ecal_home = os.getenv("ECAL_HOME")
    if ecal_home and ecal_home ~= "" then
        ecal_opts.configs = {installdir = ecal_home}
    end
    add_requires("ecal", ecal_opts)
end

if has_config("source") then
    -- 数据源层：MCAP / ROS1 bag 的 chunk 可能用 LZ4 Frame 压缩（两种容器都是）。
    -- add_packages("lz4") 只在 target 里用，这里必须有对应的 add_requires，
    -- 否则 xmake 不会把该包 fetch/link 进 datatools_cpp target（include 都不加）。
    add_requires("lz4", {system = false})
    -- rosbag2 (.db3) 读取器用 sqlite3。Linux 走系统包（libsqlite3-dev，
    -- 与 protobuf 3.12.4 同理避免源码编译 abseil 循环依赖；Windows 无系统包
    -- 概念，xmake 会自动落回 xrepo 源码编译）。
    add_requires("sqlite3", {system = is_plat("linux")})
    -- zstd 是可选依赖，默认关闭：离线环境（xrepo 拉不到包）也能照常构建，
    -- 只是遇到 zstd 压缩的 MCAP chunk 会抛一条带指引的错误。
    -- 需要时：xmake f --zstd=y（会现场编译 zstd 源码）。
    -- ⚠️ 必须在 source 块里：用 zstd 的是 mcap_reader.cpp（source 层），
    -- 挂在 ws 块下时 ws=false 的常规构建里 add_packages("zstd") 会静默拿到
    -- 空包 → 宏开了、头文件没进来 → C1083。
    if has_config("zstd") then
        add_requires("zstd", {system = false})
    end
end

if has_config("ws") then
    -- Boost.Beast / Asio 全部 header-only，不需要链接任何 Boost 库。
    --
    -- 为什么这里走 b2（cmake = false）：
    --   xmake-repo 的 boost 包在 CMake 路径下会把"未显式启用的库"写进
    --   BOOST_EXCLUDE_LIBRARIES（packages/b/boost/cmake/install.lua:93-107），
    --   而被排除的库**头文件不会安装**。唯一豁免是 header_only_buildable 白名单
    --   （libs.lua:174），**asio 不在其中**；beast 根本不在库名单里。
    --   于是默认配置下 #include <boost/asio.hpp> 必然 C1083。
    --   而 b2 路径会先跑 `b2 headers`，把**全部**头文件装进 install 树，
    --   与启用了哪些库无关 —— 最省事。代价是需要源码包含 bootstrap/Jamroot。
    --
    -- 另一条可行路线（本项目不需要，但换项目时要知道）：留在 CMake 路径 +
    --   {configs = {asio = true}}，asio 头文件会正常安装；但同一配方会给每个
    --   启用的库加一条 links，其中 asio / system 在 Boost 的 CMake 里是 INTERFACE
    --   库、**没有 .lib 产物** → 链接期 LNK1181。那时必须用
    --   add_packages("boost", {links = {...}}) 把 links 覆盖成真实存在的库名。
    --   只有在"要和别的包（如 pcl）共用同一份 boost 变体"时，才值得走这条路。
    add_requires("boost >=1.70", {system = false, configs = {cmake = false}})
    if has_config("tls") then
        add_requires("openssl", {system = false})
    end
end

-- ============================================================================
-- protoc 解析（内置 protobuf.cpp rule 优先读 target:data("protobuf.protoc")，
-- 读不到才 find_tool —— rules/protobuf/proto.lua:34）。抽成 helper 供多个 target 复用。
-- ----------------------------------------------------------------------------
-- ⚠️ 关键约束: protoc 版本必须与链接的 protobuf 运行时**头文件**一致，
-- 否则生成的 gencode 与运行时头不匹配 → 编译失败。最典型的坑：protobuf
-- ≥3.12 的 protoc 生成的 .pb.h 会 `#include "google/protobuf/runtime_version.h"`，
-- 而 eCAL 自带的 3.11.4 头里**没有**该文件 → C1083。
--   eCAL 模式  → eCAL 自带 protoc（3.11.4，与 eCAL 的 protobuf 头/lib 同源）
--   Linux      → 系统 /usr/bin/protoc
--   非 eCAL WM → xrepo protobuf-cpp 的 protoc
local function setup_protoc(target)
    if is_plat("linux") then
        if not os.isfile("/usr/include/google/protobuf/message.h") then
            raise("system protobuf not found: sudo apt install libprotobuf-dev protobuf-compiler")
        end
        if os.isfile("/usr/bin/protoc") then
            target:data_set("protobuf.protoc", "/usr/bin/protoc")
        end
    elseif has_config("ecal") then
        -- eCAL 自带 protoc（与 eCAL 的 protobuf 头/lib 同为 3.11.4）。
        -- 必须用它生成 gencode（见上方版本匹配约束）。
        -- ⚠️ protoc 是构建期**host** 工具，按 host 系统选后缀；on_load 阶段
        -- is_plat 尚未就绪，is_host 才是可靠的（本机 host=windows）。
        -- 逐个尝试 .exe / 无后缀，避免 is_* 判错导致漏配。
        local pkg = target:pkg("ecal")
        local ecal_home = os.getenv("ECAL_HOME")
        local root = (ecal_home and ecal_home ~= "") and ecal_home
            or (pkg and pkg:installdir()) or nil
        if root then
            local names = is_host("windows") and {"protoc.exe", "protoc"}
                                         or {"protoc", "protoc.exe"}
            local found
            for _, nm in ipairs(names) do
                local p = path.join(root, "bin", nm)
                if os.isfile(p) then found = p; break end
            end
            if found then
                target:data_set("protobuf.protoc", found)
            else
                print("eCAL protoc 未找到（%s/bin/protoc*），将回退到 PATH 查找", root)
            end
        else
            print("无法定位 eCAL 安装根（ECAL_HOME 未设置且 ecal 包未提供 installdir），protoc 将回退 PATH")
        end
    else
        -- 非 eCAL Windows/macOS: protoc 直接取自已装好的 protobuf-cpp installdir，
        -- 不引入 protoc 空壳包（背景见顶部依赖注释）。
        local pkg = target:pkg("protobuf-cpp")
        if pkg then
            local protoc = path.join(pkg:installdir(), "bin",
                                     is_plat("windows") and "protoc.exe" or "protoc")
            if os.isfile(protoc) then
                target:data_set("protobuf.protoc", protoc)
            else
                print("protobuf-cpp 未提供 protoc（%s），将回退到 PATH 查找", protoc)
            end
        end
    end
end

-- ============================================================================
-- protobuf 生成代码（独立静态库）
-- ----------------------------------------------------------------------------
-- 为什么独立成库 + 下游 whole_archive：通用转换器（proto_fill.cpp 的
-- convert_generic）通过 DescriptorPool::generated_pool()->FindMessageTypeByName()
-- 在运行时按字符串名查找任意类型，不做任何链接期符号引用。若 gencode 与后端/数据源
-- 混在同一个静态库里，MSVC/GNU ld 会按"未引用即丢弃"把没被符号引用的 .pb.obj 踢出
-- 最终镜像，其静态描述符注册不执行，FindMessageTypeByName 返回 null。
-- 把 gencode 单独成库、下游用 whole_archive 强制全量链入，所有描述符才都可用
-- （否则只有被手写转换器显式 #include 并引用符号的类型才会被链入）。
-- 注意：任何消费通用转换器的二进制都必须 whole_archive 本库——见 proto_fill.hpp。
target("datatools_protos")
    set_kind("static")

    on_load(function (target)
        setup_protoc(target)
    end)

    add_rules("protobuf.cpp")
    add_files(path.join(PROTO_SRC_DIR, "**.proto"), {
        proto_rootdir = PROTO_ROOT_FOR_RULE,
        proto_flags = {"-I" .. PROTO_SRC_REL},
        -- public: 生成的 .pb.h 路径与 protobuf 运行时头都要传播给下游 target，
        -- 否则 datatools_cpp 的手写转换器 / tests 里 #include "sensor_msgs/msg/Imu.pb.h"
        -- 会 C1083。
        proto_public = true
    })

    -- eCAL: slam_common 的 proto（slam 服务端/客户端用，R7）。
    -- ⚠️ 必须放在本 target：protobuf.cpp rule 只在这里注册；放 datatools_cpp
    -- 会因 .proto 无 filerule 报 "unknown source file"（2026-10-01 实测，
    -- 错误文案极具误导性——它查的是 rule 映射，不是文件存在性/路径逃逸）。
    -- import 根与 ros2_std 不同（"slam_common/..." vs "sensor_msgs/..."），
    -- per-fileconfig 单独给 rootdir/flags（内置 rule 逐文件读 fileconfig）。
    if has_config("ecal") then
        -- path.normalize: 独立构建时 ../proto 在 projectdir 外，未归一化的 ..
        -- 会让相对路径混乱（同 PROTO_SRC_DIR 处注释）。
        local SLAM_PROTO_DIR = path.normalize(path.join(os.scriptdir(), "../proto"))
        local SLAM_PROTO_REL = path.relative(SLAM_PROTO_DIR, os.projectdir())
        add_files(path.join(SLAM_PROTO_DIR, "slam_common/**/*.proto"), {
            proto_rootdir = SLAM_PROTO_REL:gsub("%.%.", "__"),
            proto_flags = {"-I" .. SLAM_PROTO_REL},
            proto_public = true
        })
    end

    -- /bigobj: protobuf 生成代码的段数容易超默认上限（MSVC 报 C1128）。
    if is_plat("windows") then
        add_cxflags("/bigobj", {force = true})
    end

    -- protobuf 运行时：gencode 引用 protobuf 符号，public 让下游一并链接。
    -- eCAL 开启时 protobuf 头/lib 由 eCAL 包提供（与 datatools_cpp 同源，避免混链）；
    -- 非 eCAL 走 xrepo 的 protobuf-cpp，Linux 走系统库。
    if has_config("ecal") then
        add_packages("ecal", {public = true})
    elseif is_plat("linux") then
        add_syslinks("protobuf")
    else
        add_packages("protobuf-cpp", {public = true})
    end

-- ============================================================================
-- 库 target
-- ============================================================================

target("datatools_cpp")
    set_kind(has_config("shared") and "shared" or "static")

    on_load(function (target)
        -- 校验放在这里：xmake.lua 顶层沙箱没有 raise()/assert()。
        --
        -- 判据用 get_config(...) == false 而不是 has_config(...)，原因是实测发现：
        --   xmake f 期间           has_config 正确（默认值生效）；get_config 返回 true/false
        --   xmake show -l targets  has_config 全为 false（该命令**不加载项目配置**）
        --                          get_config 则返回 nil
        -- 若用 has_config，`xmake show` 这类只读命令会被误判成"一个后端都没开"而报错。
        -- 用 == false 只认"用户显式关闭"，nil（未加载/未配置）一律放行。
        local function explicitly_disabled(name)
            return get_config(name) == false
        end

        if explicitly_disabled("zmq") and explicitly_disabled("ecal")
                and explicitly_disabled("ws") then
            raise("Enable at least one backend: --zmq=y and/or --ecal=y and/or --ws=y")
        end
        if get_config("ecal") == true and is_plat("macosx") then
            raise("eCAL has no official macOS build; disable it with --ecal=n")
        end

        -- protoc 解析（抽到 setup_protoc helper，供 datatools_protos / 本 target 复用）。
        -- datatools_cpp 仍自带 slam_common 的 proto（见下方 eCAL 块），所以这里必须设好。
        setup_protoc(target)
    end)

    -- ----------------------------------------------------------------
    -- 公共头文件
    -- ----------------------------------------------------------------
    add_includedirs("include", {public = true})

    -- ----------------------------------------------------------------
    -- 统一日志: lpp (Log++, ETHZ ASL, BSD-3, header-only)
    --   头文件: <仓库根>/thirdparty/lpp/{log++.h, datatools_logging.hpp}
    --   用法  : #include "datatools_logging.hpp"; LOG(I, "[ws] 客户端已连接")
    --   MODE_LPP 必须由编译器命令行给出（早于任何 include），否则 log++.h 会
    --   退化成 MODE_DEFAULT 并 #warning —— 所以写在这里而不是头文件里。
    --   public: examples/ 与 tests/ 用同一套日志，靠 add_deps 传播过去，
    --           避免每个 target 各写一遍。
    -- ----------------------------------------------------------------
    add_includedirs(LPP_DIR, {public = true})
    add_defines("MODE_LPP", {public = true})

    -- ----------------------------------------------------------------
    -- 符号导出（Windows DLL 的硬性要求）
    -- 静态库: 定义 DATATOOLS_CPP_STATIC → export.hpp 里 API 宏展开为空
    -- 共享库: 库自身定义 DATATOOLS_CPP_EXPORTS → dllexport
    --         消费方不定义 → dllimport（这正是 __declspec 的设计意图）
    -- ----------------------------------------------------------------
    if has_config("shared") then
        add_defines("DATATOOLS_CPP_EXPORTS")
    else
        add_defines("DATATOOLS_CPP_STATIC", {public = true})
    end

    -- ----------------------------------------------------------------
    -- 平台差异
    -- ----------------------------------------------------------------
    if is_plat("windows") then
        -- WIN32_LEAN_AND_MEAN: 阻止 windows.h 拉入 winsock.h，
        --   否则与 Boost.Asio 需要先行包含的 winsock2.h 冲突（重定义一片）。
        -- NOMINMAX: 阻止 windows.h 定义 min/max 宏，否则 std::min/std::max 报错。
        -- 这两个宏必须由编译器命令行定义（早于任何 include），不能写在头文件里。
        add_defines("WIN32_LEAN_AND_MEAN", "NOMINMAX", {public = true})
        add_defines("_WIN32_WINNT=0x0601")  -- 目标 Windows 7+

        -- Boost.Asio 在 Windows 上依赖 Winsock。
        add_syslinks("ws2_32", "mswsock")

        -- /bigobj: protobuf 生成代码的段数容易超默认上限（MSVC 报 C1128）。
        add_cxflags("/bigobj", {force = true})

        -- MSVC 对某些第三方头文件告警较多，避免噪音淹没真实问题。
        add_cxflags("/wd4267", "/wd4244", "/wd4996", {force = true})
    end

    -- ----------------------------------------------------------------
    -- protobuf 生成代码
    -- ----------------------------------------------------------------
    -- public: 公开头 proto_utils.hpp / proto_schema.hpp 直接 include
    -- <google/protobuf/message.h> 等，下游必须能拿到 protobuf 的头文件路径。
    -- protoc 只是构建期工具，不需要 public。
    -- eCAL 开启时 protobuf 头/lib/protoc 由 ecal 包提供（见顶部依赖注释）。
    if not has_config("ecal") then
        if is_plat("linux") then
            -- Linux: 系统 libprotobuf.so（默认搜索路径）。链接挂在静态库的
            -- syslinks 上，会随 add_deps 传播到最终可执行文件的链接行。
            -- protoc 解析统一放在本 target 的 on_load 里（一个 target 只能有一个
            -- on_load，不能在这里再挂一个）。
            add_syslinks("protobuf")
        else
            add_packages("protobuf-cpp", {public = true})
            -- 不再 add_packages("protoc")：protoc 是空壳 binary 包，会另起一个
            -- protobuf-cpp + abseil 实例（abseil#1），而该实例的 CMake configure
            -- 在本机必然失败（CMAKE_CXX_COMPILER not found）——详见顶部依赖注释。
        end
    end

    -- gencode 已拆到独立的 datatools_protos 静态库（见上方该 target 注释）。
    -- 本库通过 add_deps 拿到生成的 .pb.h 头（public 传播），链接时只按引用拉取
    -- 被显式 #include 的类型；全量链入由消费通用转换器的 target 用 whole_archive 负责。
    add_deps("datatools_protos")

    -- ----------------------------------------------------------------
    -- 平台宏
    -- ----------------------------------------------------------------
    -- 跨平台代码一律用这三个宏限定平台，不要在 .cpp/.hpp 里裸写
    -- __linux__ / _WIN32 / __APPLE__（各编译器宏名不一致，且容易漏分支）。
    -- 典型场景：eCAL 只在 Windows/Linux 可用且两端版本常不一致，
    -- 凡是要区分平台的代码，先 #ifdef 到对应平台宏里再写。
    if is_plat("windows") then
        add_defines("DATATOOLS_CPP_PLATFORM_WINDOWS=1", {public = true})
    elseif is_plat("macosx") then
        add_defines("DATATOOLS_CPP_PLATFORM_MACOS=1", {public = true})
    else
        add_defines("DATATOOLS_CPP_PLATFORM_LINUX=1", {public = true})
    end

    -- ----------------------------------------------------------------
    -- 数据源层（ROS1 bag / MCAP 容器读取 + ROS1 解码 + 转标准 proto）
    -- ----------------------------------------------------------------
    -- 依赖 lz4：两种容器的 chunk 压缩 "lz4" 都是 LZ4 Frame 格式。
    -- lz4 只在 .cpp 里使用（头文件不 include lz4frame.h），因此按 private 引入。
    if has_config("source") then
        add_files("src/source/*.cpp", "src/transform/*.cpp", "src/transform/generic/*.cpp")
        add_packages("lz4", "sqlite3")
        add_defines("DATATOOLS_CPP_HAS_SOURCE=1", {public = true})
        -- zstd 同样是 private（只在 mcap_reader.cpp 里解压），且可选编译。
        -- 未开启时 src/source/zstd_util.hpp 里整段实现被 #ifdef 掉，
        -- mcap_reader.cpp 遇到 zstd chunk 会抛带指引的错误。
        if has_config("zstd") then
            add_packages("zstd")
            add_defines("DATATOOLS_CPP_HAS_ZSTD=1", {public = true})
        end
    end

    -- ----------------------------------------------------------------
    -- ZMQ 后端
    -- ----------------------------------------------------------------
    if has_config("zmq") then
        add_files("src/message_consumer.cpp", "src/message_publisher.cpp")
        -- R5 背压消费端 ack 客户端（与 Python subscriber/ack_client.py 同协议）。
        -- 归 zmq 块：它本质是一条独立的 ZMQ DEALER 通道，与数据走不走 eCAL 无关
        -- （Python 侧 ecal_backend 同样是"eCAL 数据 + ZMQ ack"的组合）。
        add_files("src/ack_client.cpp")
        -- public: proto_utils.hpp 在 DATATOOLS_CPP_HAS_ZMQ 下会 #include <zmq.hpp>，
        -- 而该宏是公开传播的，所以 zmq/cppzmq 的头文件路径也必须公开，
        -- 否则下游 target（如只测 WS 的 test_ws_subscriber）会 C1083 找不到 zmq.hpp。
        add_packages("zeromq", "cppzmq", {public = true})
        add_defines("DATATOOLS_CPP_HAS_ZMQ=1", {public = true})
    end

    -- ----------------------------------------------------------------
    -- eCAL 后端（仅 Linux / Windows；macOS 无官方 eCAL）
    -- ----------------------------------------------------------------
    if has_config("ecal") then
        add_files("src/ecal_runtime.cpp", "src/ecal_publisher.cpp", "src/ecal_consumer.cpp")
        -- R7: slam 服务端/客户端（eCAL 原生 service + proto/slam_common 生成码）。
        -- 生成的 .pb.cc 由 protobuf rule 从 proto/slam_common/ 产出，同一 protoc。
        -- ⚠️ 独立的 -I 根：slam_common 的 import 路径是 "slam_common/..."
        -- （相对 ../proto），与 ros2_std 的 "sensor_msgs/..."（相对 ../proto/ros2_std）
        -- 根不同，不能共用 PROTO_SRC_REL；include 路径 = slam_common 生成根，
        -- 代码里 #include "slam_common/slam/v0/Xxx.pb.h"。
        add_files("src/service_server.cpp", "src/service_client.cpp")
        -- slam_common 的 proto 已搬进 datatools_protos（rule 只在那里注册）；
        -- 生成根 include 由 datatools_protos 的 proto_public 经 add_deps 传播。
        if is_plat("linux") then
            -- Linux: eCAL 6.1.1 deb，头/库都在系统默认路径（/usr/include、
            -- /usr/lib/x86_64-linux-gnu），无需 linkdirs。库名 = Windows 安装树同名
            -- （lib 前缀 / .so 后缀由 ld 处理）。ecal_protobuf_base 是静态 .a，
            -- 必须排在 protobuf 之前（GNU ld 单向扫描）—— syslinks 保持列出顺序。
            -- eCAL 头文件会拉入 <google/protobuf/...>，系统 protobuf 一并链接。
            add_syslinks("ecal_core", "ecal_core_c", "ecal_core_pb", "ecal_app_pb",
                         "ecal_ecaltime_pb", "ecal_protobuf_base", "protobuf", "pthread")
        else
            -- public: DATATOOLS_CPP_HAS_ECAL 公开传播，下游头文件（proto_utils.hpp 等）
            -- 会条件包含 <ecal/...> 和 eCAL 自带的 protobuf 头，必须一起传播。
            add_packages("ecal", {public = true})
        end
        add_defines("DATATOOLS_CPP_HAS_ECAL=1", {public = true})

        -- eCAL 版本宏：Windows 与 Linux 上的 eCAL 版本常不一致，且 eCAL 与它
        -- 自带的 protobuf 运行时强绑定，版本一变 API/符号都可能变。
        -- 跨平台代码按这三个宏做条件编译，不要写死某一个版本的 eCAL API。
        -- 未显式传 --ecal_version= 时不定义（代码用 #ifdef 判断"版本未知"）。
        local ecal_ver = get_config("ecal_version")
        if ecal_ver and ecal_ver ~= "auto" then
            local maj, min, pat = tostring(ecal_ver):match("^(%d+)%.?(%d*)%.?(%d*)")
            if maj then
                add_defines("DATATOOLS_CPP_ECAL_VERSION_MAJOR=" .. maj, {public = true})
                add_defines("DATATOOLS_CPP_ECAL_VERSION_MINOR=" .. (min ~= "" and min or "0"), {public = true})
                add_defines("DATATOOLS_CPP_ECAL_VERSION_PATCH=" .. (pat ~= "" and pat or "0"), {public = true})
            end
        end
    end

    -- ----------------------------------------------------------------
    -- WebSocket (Foxglove v1) 后端
    -- ----------------------------------------------------------------
    if has_config("ws") then
        add_files(
            "src/ws_protocol.cpp",
            "src/ws_session.cpp",
            "src/ws_publisher.cpp",
            "src/ws_subscriber_protocol.cpp",
            "src/ws_subscriber_session.cpp",
            "src/ws_subscriber.cpp"
        )
        add_packages("boost")
        add_defines("DATATOOLS_CPP_HAS_WS=1", {public = true})

        if has_config("tls") then
            add_packages("openssl")
            add_defines("DATATOOLS_CPP_HAS_TLS=1", {public = true})
        end
    end

    -- ----------------------------------------------------------------
    -- 编译告警（GCC/Clang 与 MSVC 的开关名不同）
    -- ----------------------------------------------------------------
    if is_plat("windows") then
        add_cxflags("/W3", {force = true})
    else
        add_cxflags("-Wall", "-Wextra", "-Wno-unused-parameter",
                    "-Wno-deprecated-declarations", {force = true})
    end

-- ============================================================================
-- 示例与测试
-- ============================================================================

-- 示例/测试统一链接库 + 公共运行时依赖。
-- whole_archive_protos: 消费通用转换器（按字符串名查任意 proto）的 target 必须
-- 全量链入 datatools_protos，否则未被符号引用的 gencode 被链接器丢弃。
-- 注意：不能用 add_deps(..., {whole_archive=true}) —— datatools_cpp 也依赖
-- datatools_protos（仅取 .pb.h 头），形成菱形依赖时 xmake 会把该边合并成
-- 普通的、丢弃 whole_archive 标志。这里改为直接给链接器加 /WHOLEARCHIVE
-- （MSVC）/ --whole-archive（GCC/Clang），datatools_protos.lib 已在链接行上
-- （经 datatools_cpp 的普通依赖带入，/LIBPATH 也含其目录）。
local function datatools_add_target(name, kind, files, extra_packages, whole_archive_protos)
    target(name)
        set_kind(kind)
        add_files(files)
        add_deps("datatools_cpp")
        -- 额外依赖（如 source 测试自己需要压一个 lz4 chunk）
        if extra_packages then
            add_packages(extra_packages)
        end
        -- 通用转换器需要全量 gencode（见 datatools_protos target 注释）。
        if whole_archive_protos then
            if is_plat("windows") then
                add_ldflags("/WHOLEARCHIVE:datatools_protos.lib", {force = true})
            elseif is_plat("macosx", "iphoneos") then
                -- ⚠️ Apple ld64 **不认** GNU 的 --whole-archive：直接
                -- "ld: unknown options: --whole-archive --no-whole-archive"
                -- 链接失败（slam_common 全量构建实测，2026-10-10）。
                -- -force_load 是 ld64 的对应物，但它**不走 -L 也不补 lib
                -- 前缀**，只按真实产物绝对路径加载 —— 所以路径必须自己拼。
                -- 布局与 slam_common 的 add_whole_archive_ros_protos()
                -- 逐字同源（那边 2026-10-08 实测过 -L 形式在本机不生效）。
                -- os.projectdir() 的两种形态都正确：独立构建时是本工程根，
                -- 被 includes() 进别的工程（slam_common）时是那个工程的根，
                -- 而 datatools_protos.a 作为依赖产物落在对应工程自己的
                -- build/ 下，且依赖先于本 target 构建，链接时必然存在。
                local _builddir = get_config("builddir") or "build"
                local _mode = get_config("mode") or "release"
                local _arch = get_config("arch") or os.arch()
                local _plat = is_plat("iphoneos") and "iphoneos" or "macosx"
                local _protos = path.join(os.projectdir(), _builddir, _plat, _arch,
                                          _mode, "libdatatools_protos.a")
                add_ldflags("-Wl,-force_load," .. _protos, {force = true})
            else
                add_ldflags("-Wl,--whole-archive -ldatatools_protos -Wl,--no-whole-archive",
                           {force = true})
            end
        end
        -- 只声明运行时；protoc 由库 target 通过 data 传给内置 rule，这里不需要。
        -- Linux: protobuf 走系统库，链接从 datatools_cpp 的 syslinks 传播，无需包。
        if not has_config("ecal") and not is_plat("linux") then
            add_packages("protobuf-cpp")
        end
        -- 与库保持一致地声明后端依赖（非 public）：这些 target 的源码本身可能
        -- 直接 include 后端头文件，例如 tests/test_ws_subscriber.cpp 用了
        -- <boost/asio.hpp>。库的 boost 属于实现细节不公开传播，所以这里显式声明。
        if has_config("zmq") then
            add_packages("zeromq", "cppzmq")
        end
        if has_config("ws") then
            add_packages("boost")
            if has_config("tls") then
                add_packages("openssl")
            end
        end
        if is_plat("windows") then
            add_cxflags("/bigobj", {force = true})
        end
    target_end()
end

-- 单元自检合集: datatools_cpp_unit_test json | schema | (无参 = 全部)
if has_config("tests") then
    datatools_add_target("datatools_cpp_unit_test", "binary", "tests/test_unit.cpp")
end

-- 统一日志 (lpp) 格式自检: 时间戳+级别+消息、ERROR 走 stderr、LPP_LOG_LEVEL 过滤。
-- 日志是排障依据，格式错了在编译期看不出来，必须有测试兜住；且不依赖任何后端，
-- 所以无条件注册（与 unit 一样）。
if has_config("tests") then
    datatools_add_target("datatools_cpp_logging_test", "binary", "tests/test_logging.cpp")
end

-- 数据源层自检: datatools_cpp_source_test [builtin | bag <f> | mcap <f>]
if has_config("tests") and has_config("source") then
    datatools_add_target("datatools_cpp_source_test", "binary", "tests/test_source.cpp", "lz4")
end

-- 通用转换器自检: rosmsg 类型解析 + 通用 CDR/ROS1 解码（Step 2/3）。
if has_config("tests") and has_config("source") then
    -- whole_archive_protos: 通用转换器按字符串名查任意 proto 类型，必须全量链入 gencode。
    datatools_add_target("datatools_cpp_generic_test", "binary", "tests/test_generic.cpp", nil, true)
end

-- Step 5 验收红线: 与 Python SerializeToString() 逐字节交叉比对（crosscheck_data.tsv）。
if has_config("tests") and has_config("source") then
    datatools_add_target("datatools_cpp_crosscheck_test", "binary", "tests/test_crosscheck.cpp", nil, true)
end

-- 生产链路入口自检: ConverterRegistry 路由 + convert_generic 兜底（§3.4/§9）。
if has_config("tests") and has_config("source") then
    datatools_add_target("datatools_cpp_registry_test", "binary", "tests/test_registry.cpp", nil, true)
end

-- proto → ROS2 CDR 编码器自检: 与 rosbags/Fast-CDR 真值夹具逐字节比对（含
-- NavSatStatus 奇数偏移判别用例），同时回归 cdr_reader 的对齐规则。
if has_config("tests") and has_config("source") then
    datatools_add_target("datatools_cpp_proto_to_cdr_test", "binary", "tests/test_proto_to_cdr.cpp", nil, true)
end

-- R7 期 2: slam service 单测（同进程 server+client roundtrip，eCAL 专用）。
-- 场景对齐 tools/_r7_verify.py（期 1 Python 验收）。
if has_config("tests") and has_config("ecal") then
    datatools_add_target("datatools_cpp_service_test", "binary", "tests/test_service.cpp")
end

if has_config("examples") then
    if has_config("zmq") then
        datatools_add_target("datatools_consumer_example", "binary", "examples/consumer_example.cpp")
        datatools_add_target("datatools_producer_example", "binary", "examples/producer_example.cpp")
    end
    -- play 主循环（对齐 Python context.py run）: mcap/db3 → registry.convert
    -- → publish → zmq/ecal。按名查任意 proto，必须 whole_archive 全量 gencode。
    -- 双后端可用性由源内 DATATOOLS_CPP_HAS_ZMQ/ECAL 宏裁剪，任一后端配置均可编。
    datatools_add_target("datatools_cpp_play", "binary", "examples/play.cpp", nil, true)
    -- 容器话题探查 CLI（D-1 `list --json` 的 C++ 等价物，slam_common 可借此
    -- 脱离 Python 依赖）: datatools_inspect <file> [--filter STR]
    -- → stdout 单个 JSON 对象。只读容器索引/统计，不碰 proto，无需 whole_archive。
    datatools_add_target("datatools_inspect", "binary", "examples/inspect_bag.cpp")
    if has_config("ecal") then
        datatools_add_target("datatools_ecal_producer_example", "binary", "examples/ecal_producer_example.cpp")
        datatools_add_target("datatools_ecal_consumer_example", "binary", "examples/ecal_consumer_example.cpp")
        -- R7 期 3: slam service mock provider + client（跨语言 e2e 用）
        datatools_add_target("datatools_slam_service_server_example", "binary", "examples/slam_service_server_example.cpp")
        datatools_add_target("datatools_slam_service_client_example", "binary", "examples/slam_service_client_example.cpp")
    end
    if has_config("ws") then
        datatools_add_target("datatools_ws_publisher_example", "binary", "examples/ws_publisher_example.cpp")
        datatools_add_target("datatools_ws_subscriber_example", "binary", "examples/ws_subscriber_example.cpp")
        datatools_add_target("datatools_ws_consumer_example", "binary", "examples/ws_consumer_example.cpp")
        datatools_add_target("datatools_cpp_flood_example", "binary", "examples/flood_example.cpp")
    end
end

if has_config("tests") and has_config("ws") then
    datatools_add_target("datatools_cpp_ws_subscriber_test", "binary", "tests/test_ws_subscriber.cpp")
end

-- R5 背压·消费端 ack 客户端自检（协议对拍 + 非阻塞 + EOF 不回）。
-- 只在 zmq 配置下注册：AckClient 头文件对非 zmq 构建直接 #error。
if has_config("tests") and has_config("zmq") then
    datatools_add_target("datatools_cpp_ack_test", "binary", "tests/test_ack_client.cpp")
end

-- ============================================================================
-- 测试入口
-- ============================================================================
-- 跨进程 / 跨语言测试全部由 Python 驱动（tests/run_tests.py），
-- 取代原先的 5 个 bash 脚本 —— Windows 上原生可用。
--
-- 用法:  xmake e2e          （跑当前后端配置下可用的套件）
--        xmake e2e ws unit  （只跑指定套件，需 xmake e2e -- ws unit 形式）
--
-- 注意: 任务名不能叫 "test" —— 那会覆盖 xmake 内置的 `xmake test`
--       （内置 test 配合 target 上的 add_tests() 使用）。
--
-- 注意: task() 作用域在 xmake 3.0.9 只暴露三个 API —— set_category / set_menu / on_run
--       （core/base/task.lua 的 task.apis() 是权威来源）。没有 set_description！
--       在 task() 里调 set_description 会直接抛
--       "description() cannot be called in task()"，导致整个 xmake.lua 加载失败，
--       连带表现为 "Invalid option: --zmq=y"（option 还没注册上就解析命令行）。
--       描述文字必须写进 set_menu{ description = ... }。
--
-- ⚠️ 不要尝试在 on_run 里读配置来过滤套件！三条路都实测过（2026-09-26，
--       xmake 3.0.9）：has_config、全局 get_config、config.load()+config.get，
--       在 on_run 域读到的值与持久化配置不一致（持久化 zmq/ws/ecal 全 true
--       时，on_run 里只有 zmq 可见；同一个 config.load 在 `xmake l` 脚本域
--       却能读全）。task 域的配置读取不可信，所以这里**跑全部套件**，
--       缺依赖的套件由 run_tests.py 自行 SKIP（不判 FAIL）。要挑套件
--       直接调驱动：python tests/run_tests.py ws unit。
task("e2e")
    set_menu {
        usage = "xmake e2e",
        description = "Run all integration test suites (Python-driven; suites with missing deps self-SKIP, see tests/run_tests.py)"
    }
    on_run(function ()
        -- os.scriptdir(): 同上, 本文件可能被 slam_common includes(), 此时 projectdir 是对方仓库根
        local argv = {path.join(os.scriptdir(), "tests", "run_tests.py")}
        -- 套件输出含 ↔ 等字符，管道下 Python 默认 GBK 编码会崩；
        -- run_tests.py 自己也 reconfigure 了，这里再兜底子进程（service_e2e 等）。
        os.setenv("PYTHONIOENCODING", "utf-8")
        -- Python 解释器名跨平台不同：Windows 是 python，类 Unix 是 python3。
        local py = os.host() == "windows" and "python" or "python3"
        os.execv(py, argv)
    end)
task_end()
