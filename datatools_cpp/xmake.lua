-- ============================================================================
-- datatools_cpp — 跨平台构建脚本（xmake）
--
-- 支持平台: Ubuntu / macOS / Windows
--
-- 常用命令:
--   xmake f -m release                 # 默认: ZMQ 后端 + 动态库 + 单元自检
--   xmake f -m release --ws=y --ecal=y # 三后端全开
--   xmake f -m release --shared=n      # 退回静态库（此时 gencode 靠 whole-archive）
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
option("shared",  {default = true,  showmenu = true,
                   description = "Build datatools_cpp as a shared library (default); --shared=n falls back to static"})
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

-- 跨盘符分支（2026-10-21，slam_common 以 includes() 把本文件拉进其构建图时实测）：
-- 下方 PROTO_ROOT_FOR_RULE 的存在理由要求 proto 源文件可相对 projectdir 解析 ——
-- xmake 的 target:autogenfile（core/project/target.lua:1646）算 obj 路径与
-- protobuf.cpp rule 的 --cpp_out（rules/protobuf/proto.lua:126）必须同源。
-- 同盘时 path.relative(proto, projectdir) 给出 "..\proto\ros2_std"，gsub 消毒
-- 成 "__\proto\ros2_std"，两侧自洽；一旦 proto 与 projectdir 跨盘符（本仓 E:、
-- slam_common C:），path.relative 原样返回绝对路径 → PROTO_ROOT_FOR_RULE 带盘符
-- → path.join(build\.gens\...\rules\protobuf\, "E:\...")，mkdir 直接报
--   cannot create directory: ...\protobuf\E:\source\projects\data_tools\proto\ros2_std
-- 解法（描述期沙箱只读——os.mkdir/cp/exec/touch/io 均不可用，镜像拷贝走不通）：
-- 跨盘时令 proto_autogendir = PROTO_SRC_DIR、proto_rootdir 传 "gens"，让
-- protoc 的 --cpp_out 落在 <proto_src_dir>/gens/<包路径>/，-I 用绝对
-- PROTO_SRC_DIR（protoc 接受绝对 -I）。
-- ⚠ 旧注释以为这样能「命中 autogenfile 的 startswith 分支」——实测证伪
-- （2026-11-07）：startswith 比的是 target 的 build/.gens，源码树 .proto
-- 永不命中，编译输入仍被 hash 化成 <proto_src_dir>/<hash>/<base>.pb.cc，
-- 表现为 C1083。正式修法见本文件 _proto_gencode_path()：自写 rule 按 -I
-- 根显式拼包相对路径，与 protoc 的 --cpp_out 同源。
-- 代价：生成码落进源码树 proto/ros2_std/gens/（仓库 .gitignore 已忽略）。
local _proto_rel = path.relative(PROTO_SRC_DIR, os.projectdir())
local _proto_cross_drive = _proto_rel == nil
    or _proto_rel:find(":", 1, true) ~= nil
local PROTO_AUTOGENDIR = _proto_cross_drive and PROTO_SRC_DIR or nil

-- 仓库自带的预生成代码（历史路径: <proto_root>/gen）
local _prebuilt_opt = get_config("proto_prebuilt_dir")
local PROTO_PREBUILT_DIR = (_prebuilt_opt and _prebuilt_opt ~= "") and _prebuilt_opt
    or path.join(PROTO_SRC_DIR, "gen")

-- 传给内置 protobuf.cpp rule 的 proto_rootdir（见下方 add_files 处注释）。
-- xmake 用「源文件目录」算生成路径，并在 core/project/target.lua:1684 做
--     relativedir = relativedir:gsub("%.%.", "__")
-- 把 .. 消毒成 __（防止生成路径越出 build 目录）；而 --cpp_out 用的是
-- proto.lua:126 的 path.join(rootdir, proto_rootdir) 纯字符串拼接，不做消毒。
-- 两者必须落到同一个目录，所以这里传的值也得是「同样消毒后」的形式。
-- 跨盘时改用 proto_autogendir 方案（见上方 _proto_cross_drive 注释）：
-- proto_rootdir = "gens"，protoc 的 -I 用绝对 PROTO_SRC_DIR。
local PROTO_SRC_REL = path.relative(PROTO_SRC_DIR, os.projectdir()) or PROTO_SRC_DIR
local PROTO_ROOT_FOR_RULE, PROTO_I_FLAG
if _proto_cross_drive then
    PROTO_ROOT_FOR_RULE = "gens"
    PROTO_I_FLAG = PROTO_SRC_DIR
else
    PROTO_ROOT_FOR_RULE = PROTO_SRC_REL:gsub("%.%.", "__")
    PROTO_I_FLAG = PROTO_SRC_REL
end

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
-- protobuf 运行时（与 --ecal 无关，2026-10-29）：
--   Windows/macOS → xrepo 的 protobuf-cpp（**共享库**）+ 它自带的 protoc；
--   Linux         → 系统 protobuf（libprotobuf-dev + protobuf-compiler）。
--
-- 为什么 --ecal 不再改变这个选择：eCAL 走本仓的本地 xrepo 包
--   （thirdparty/xrepo/packages/e/ecal，注册见根 xmake.lua），那个包只提供
--   ecal_core/ecal_core_c 与一棵隔离的 ecal/ 头，**不带** eCAL 自带的静态
--   protobuf（libprotobuf.lib，3.11.4）与 ecal_*_pb 静态库。本仓对 eCAL 只用
--   字节接口（CPublisher/CSubscriber/CService*），一个 eCAL protobuf 类型都不
--   跨边界 —— 于是全进程只有一份 protobuf 运行时、一个 DescriptorPool，
--   --ecal 只决定传输后端。
--
-- 反例（历史，2026-10 之前的形态）：让 eCAL 模式改用 eCAL 自带的那一份。
--   两个后果：① 两套 protobuf 混链必炸（LNK2019/2001）；② 静态 protobuf 下
--   每个 .dll/.exe 各有一份描述符池，跨模块反射查不到类型
--   （兜底方案见 src/proto/descriptor_set.cpp 顶部注释）。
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
-- ⚠️ shared = true 是**动态库改造的硬前提**（2026-10-24），不是可选项：
--    protobuf 的描述符池 DescriptorPool::internal_generated_pool() 与
--    MessageFactory::generated_factory() 都是 libprotobuf 里的进程级单例。
--    静态 protobuf 下，每个 DLL / 可执行文件各自链进一份 → 进程里有 N 个
--    互不相通的池。后果之一：datatools_cpp.dll 里 new_message_by_name 造出的
--    Message 交给 .exe 侧代码用（GetReflection / DynamicMessageFactory）时，
--    两侧运行时对同一对象的内部状态理解不一致 → 实测 0xC0000005 崩在
--    fill 套件（generic_test）。改 .so/.dll 后全进程只有一份运行时，问题消失。
--    xmake-repo 的 protobuf-cpp 在 Windows 上会顺带定义 PROTOBUF_USE_DLLS，
--    头文件与生成码自动切到 dllimport，无需手工加宏。
if not is_plat("linux") then
    add_requires("protobuf-cpp", {system = false, configs = {shared = true}})
    -- ⚠️ abseil **故意保持静态**：做成 DLL 后 protoc.exe 会依赖另一个包
    --    bin 目录里的 absl_*.dll，而 xmake 调 protoc 时不带那个目录
    --    （os.setenv 在 on_load 里不可用，见 setup_protoc 注释），
    --    实测 protoc 直接 0xC0000135 起不来。静态链进 libprotobuf.dll /
    --    protoc.exe 则万事大吉（Windows 默认搜索可执行文件所在目录）。
    --    ⚠️ 必须**显式**写 shared = false：只删掉 add_requireconfs 是不够的，
    --       xmake 会把上一次解析到的 abseil 变体留在配置里，protobuf 不会重编。
    add_requireconfs("protobuf-cpp.abseil", {system = false, configs = {shared = false}})
end

if has_config("zmq") then
    -- cppzmq 是 zmq.hpp 头文件封装，依赖 zeromq 本体。
    add_requires("zeromq", {system = false})
    add_requires("cppzmq", {system = false})
end

if has_config("ecal") and not is_plat("linux") then
    -- eCAL 走本仓的本地 xrepo 包（thirdparty/xrepo/packages/e/ecal，注册见根 xmake.lua）：
    -- 只安装 core（ecal_core / ecal_core_c）+ 一棵**隔离**的 ecal/ 头，不带 eCAL
    -- 自带的静态 protobuf 与 ecal_*_pb 静态库 —— 全仓 protobuf 因此统一到
    -- protobuf-cpp 的同一份动态库（见上方注释）。
    -- 安装根是包的 config rootdir，默认 ECAL_HOME，再退 D:/Programs/eCAL。
    -- Linux 走系统 deb（Ubuntu 22.04: ecal 6.1.1，头/库都在系统默认路径），
    -- 直接 add_syslinks，见 target 内 eCAL 分支；不引入这个包。
    -- ⚠️ {system = false} 是必须的（2026-10-29 实测）：默认 system = nil 会先走
    --    find_package("xmake::ecal") 的系统探测，那条路径会把包已经绝对化的
    --    includedirs 再拼一次 installdir → <installdir>\<installdir>\include，
    --    编译直接 C1083。与文件其他 add_requires 同理：只认 xrepo 安装的那一份。
    add_requires("ecal", {system = false})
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
-- 否则生成的 gencode 与运行时头不匹配 → 编译失败（典型报错：
-- "This file was generated by a different version of protoc"）。
--   Linux         → 系统 /usr/bin/protoc（与 libprotobuf.so 同源）
--   Windows/macOS → xrepo protobuf-cpp 自带的 protoc（与运行时同包同版本）
-- 与 --ecal 无关（2026-10-29）：eCAL 不再提供 protobuf，也不再提供 protoc。
local function setup_protoc(target)
    -- ⚠️ protoc.exe 在 protobuf 改成**共享库**后自带 DT_NEEDED
    --    （libprotobuf.dll / libprotoc.dll / abseil 等），直接 runv 就是
    --    0xC0000135 STATUS_DLL_NOT_FOUND（2026-10-24 实测）。
    --    xmake 调 protoc 时不走包的 addenv("PATH")，必须自己把它的 bin
    --    目录加进 PATH。放在取到路径之后统一处理，两条分支都覆盖。
    --    ⚠️ os.setenv 在某些 xmake 作用域里不暴露（实测 on_load 里为 nil，
    --       3.1.2），所以做能力探测：拿不到就跳过，靠"DLL 与 protoc 同目录"
    --       这条 Windows 默认搜索规则兜底（abseil 因此保持静态链接，
    --       否则 protoc 需要 abseil 的 DLL，而它在另一个包的 bin 里，够不着）。
    local _set_protoc = function (p)
        target:data_set("protobuf.protoc", p)
        if os.setenv then
            local dir = path.directory(p)
            local old = os.getenv("PATH") or ""
            if not old:find(dir, 1, true) then
                os.setenv("PATH", dir .. (is_host("windows") and ";" or ":") .. old)
            end
        end
    end
    if is_plat("linux") then
        if not os.isfile("/usr/include/google/protobuf/message.h") then
            raise("system protobuf not found: sudo apt install libprotobuf-dev protobuf-compiler")
        end
        if os.isfile("/usr/bin/protoc") then
            _set_protoc("/usr/bin/protoc")
        end
    else
        -- Windows/macOS: protoc 直接取自已装好的 protobuf-cpp installdir，
        -- 不引入 protoc 空壳包（背景见顶部依赖注释）。
        local pkg = target:pkg("protobuf-cpp")
        if pkg then
            local protoc = path.join(pkg:installdir(), "bin",
                                     is_plat("windows") and "protoc.exe" or "protoc")
            if os.isfile(protoc) then
                _set_protoc(protoc)
            else
                print("protobuf-cpp 未提供 protoc（%s），将回退到 PATH 查找", protoc)
            end
        end
    end
end

-- ============================================================================
-- gencode 的 DLL 边界（Windows + 动态库专用 rule，2026-10-24）
-- ----------------------------------------------------------------------------
-- protoc 生成的类**没有任何导出宏**，而消费方（datatools_cpp.dll 自己也算）
-- 要正确拿到 vtable(`??_7...`) / typeinfo(`??_R0?AV...`) / `_class_data_`
-- 必须带 __declspec(dllimport)：这些全是**数据**符号，MSVC 导入库只给
-- `__imp_xxx`，不写 dllimport 就解析到导入地址表槽位本身 —— 于是构造对象、
-- 虚调用（SerializeAsString → GetMetadata）、dynamic_cast 全读到垃圾指针 → AV。
-- 影响面不止"消费方 dynamic_cast"：datatools_cpp.dll 的 fast path 直接
-- `new PointCloud2()` 一样炸（vtable 同样要从 protos.dll 导入）。
--
-- protoc 唯一的注入点是 --cpp_out 的 `dllexport_decl=` 参数。xmake 内置
-- protobuf.cpp rule 把 `--cpp_out=<dir>` 写死在 rules/protobuf/proto.lua:132，
-- proto_flags 只能在后面追加；追加第二条会踩两个坑：
--   * 同目录 → protoc 报 "Tried to write the same file twice"；
--   * 挂第二条 rule 在 preparecmd 阶段重跑 → 实测**本 rule 的 hook 排在内置
--     之前**，仍会被内置紧接着覆盖回去；
--   * 挪到 buildcmd 阶段重跑 → 与并行编译抢 Imu.pb.h，Permission denied。
-- 所以这里直接**自己实现这条 rule**（照抄内置 proto.lua 的三段逻辑，唯一把
-- dllexport_decl 拼进 --cpp_out）。静态形态仍走内置 rule，行为一字不变。
-- ============================================================================
-- ── 生成码落点：绕开 target:autogenfile() 的 hash 分支（2026-11-07）──────
-- xmake 的 core/project/target.lua:1646 里 autogenfile() 判
--     origindir:startswith(autogendir)
-- 其中 autogendir 是 **target 的 build/.gens**。源码树里的 .proto 永不命中，
-- 于是 origindir（绝对源目录）被 hash.strhash128() 化，编译输入落在
--     <proto_src_dir>/<hash(源目录)>/<basename>.pb.cc      (扁平)
-- 而 protoc 的 --cpp_out=<proto_src_dir>/gens 按 -I 根的包相对路径写：
--     <proto_src_dir>/gens/<包路径>/<basename>.pb.cc        (带目录)
-- 两侧不同源 ⇒ C1083。proto_autogendir 只参与最后 rootdir 拼接，改它、
-- xmake f -c、清 .objs 都不能让 startswith 命中（slam_common 侧实测）。
--
-- 修法：自写 rule 不再委托 autogenfile()，直接按 -I 根算包相对路径，与
-- protoc 的 --cpp_out 同源。仅在显式给了 proto_src_root（跨盘分支）时生效；
-- 同盘沿用内置口径，行为一字不变。
local function _proto_gencode_path(target, sourcefile_proto, fc, rootdir)
    local outdir = (fc.proto_rootdir and fc.proto_rootdir ~= "")
        and path.join(rootdir, fc.proto_rootdir) or rootdir
    local filename = path.basename(sourcefile_proto) .. ".pb.cc"
    local root = fc.proto_src_root
    if root and root ~= "" then
        local rel = path.relative(sourcefile_proto, root)
        if rel and not path.is_absolute(rel) and not rel:startswith("..") then
            local subdir = path.directory(rel)
            if subdir and subdir ~= "." and subdir ~= "" then
                return path.join(outdir, subdir, filename), outdir
            end
            return path.join(outdir, filename), outdir
        end
    end
    return target:autogenfile(sourcefile_proto,
        {rootdir = rootdir, filename = filename}), outdir
end

rule("datatools.proto_cpp")
    add_deps("c++")
    set_extensions(".proto")

    -- 与 rules/protobuf/proto.lua:66-91 的 load() 等价：
    -- 把生成目录挂进 includedirs（public 时传播给下游）+ 注册 objectfile。
    after_load(function (target)
        local sourcebatch = target:sourcebatches()["datatools.proto_cpp"]
        for _, sourcefile_proto in ipairs(sourcebatch and sourcebatch.sourcefiles or {}) do
            local fc = target:fileconfig(sourcefile_proto) or {}
            local rootdir = (fc.proto_autogendir and fc.proto_autogendir ~= "")
                and fc.proto_autogendir
                or path.join(target:autogendir(), "rules", "protobuf")
            local sourcefile_cx, outdir = _proto_gencode_path(
                target, sourcefile_proto, fc, rootdir)
            local sourcefile_dir = fc.proto_rootdir
                and outdir
                or path.directory(sourcefile_cx)
            target:add("includedirs", sourcefile_dir, {public = fc.proto_public})
            table.insert(target:objectfiles(), target:objectfile(sourcefile_cx))
        end
    end)

    -- 与 proto.lua:101-172 的 buildcmd_pfile() 等价，只多一个 dllexport_decl。
    on_preparecmd_file(function (target, batchcmds, sourcefile_proto, opt)
        local protoc = target:data("protobuf.protoc")
        if not protoc then
            raise("datatools.proto_cpp: protoc 未配置（setup_protoc 没跑到？）")
        end
        local fc = target:fileconfig(sourcefile_proto) or {}
        local rootdir = (fc.proto_autogendir and fc.proto_autogendir ~= "")
            and fc.proto_autogendir
            or path.join(target:autogendir(), "rules", "protobuf")
        local outdir = fc.proto_rootdir and path.join(rootdir, fc.proto_rootdir)
            or rootdir
        local args = {
            path(sourcefile_proto),
            "-I" .. (fc.proto_rootdir or path.directory(sourcefile_proto)),
            "--cpp_out=" .. outdir
        }
        if target:data("datatools.proto_dllexport") then
            args[3] = "--cpp_out=dllexport_decl=DATATOOLS_PROTOS_API:" .. outdir
        end
        if fc.proto_flags then table.join2(args, fc.proto_flags) end
        batchcmds:mkdir(outdir)
        batchcmds:show_progress(opt.progress,
            "${color.build.object}compiling.proto.c++ %s", sourcefile_proto)
        batchcmds:vrunv(protoc, args)

        local sourcefile_cx = _proto_gencode_path(
            target, sourcefile_proto, fc, rootdir)
        batchcmds:add_depfiles(sourcefile_proto)
        batchcmds:set_depcache(target:dependfile(sourcefile_cx))
        batchcmds:set_depmtime(os.mtime(sourcefile_cx))
    end)

    -- 与 proto.lua:174-229 的 buildcmd_cxfile() 等价。
    on_buildcmd_file(function (target, batchcmds, sourcefile_proto, opt)
        local fc = target:fileconfig(sourcefile_proto) or {}
        local rootdir = (fc.proto_autogendir and fc.proto_autogendir ~= "")
            and fc.proto_autogendir
            or path.join(target:autogendir(), "rules", "protobuf")
        local sourcefile_cx, outdir = _proto_gencode_path(
            target, sourcefile_proto, fc, rootdir)
        local sourcefile_dir = fc.proto_rootdir
            and outdir
            or path.directory(sourcefile_cx)
        local objectfile = target:objectfile(sourcefile_cx)
        batchcmds:show_progress(opt.progress,
            "${color.build.object}compiling.proto.$(mode) %s", sourcefile_cx)
        batchcmds:compile(sourcefile_cx, objectfile,
            {configs = {includedirs = sourcefile_dir}})
        batchcmds:add_depfiles(sourcefile_proto)
        batchcmds:set_depcache(target:dependfile(objectfile))
        batchcmds:set_depmtime(os.mtime(objectfile))
    end)
rule_end()

-- ============================================================================
-- protobuf 生成代码（独立库；动态库形态下即 libdatatools_protos）
-- ----------------------------------------------------------------------------
-- 为什么独立成库：通用转换器（proto_fill.cpp 的 convert_generic）通过
-- DescriptorPool::generated_pool()->FindMessageTypeByName() 在运行时按字符串名
-- 查找任意类型，不做任何链接期符号引用。若 gencode 与后端/数据源混在同一个
-- **静态**库里，MSVC/GNU ld 会按"未引用即丢弃"把没被符号引用的 .pb.obj 踢出
-- 最终镜像，其静态描述符注册不执行，FindMessageTypeByName 返回 null。
-- 独立成库后两种形态都能保证"全量可见"，但机制不同：
--   * 静态（--shared=n）：下游必须用 whole_archive 强制全量链入
--     （否则只有被手写转换器显式 #include 并引用符号的类型才会被链入），
--     见 datatools_add_target —— 任何消费通用转换器的二进制都得这么做。
--   * 动态（默认）：加载即全量可见，描述符注册天然完整，
--     whole_archive 全都不需要 —— 而且**不能用**（会重复注册，见下）。
-- 注意：--shared=n 时仍适用旧契约，见 proto_fill.hpp。
target("datatools_protos")
    -- 动态 / 静态由 --shared 决定（2026-10-24）。
    --
    -- 为什么现在可以做成 DLL（此前不行）：
    --   protobuf 运行时已改为**共享库**（见依赖段注释）。描述符池
    --   `DescriptorPool::internal_generated_pool()` 是 libprotobuf 里的进程级
    --   单例 —— 全进程只有一份 libprotobuf.dll/.so，就只有一个池，
    --   gencode 放在哪个模块里注册都是同一个池，动态库之间不会"各注册各的"。
    --
    -- 反过来，为什么**必须**做成 DLL 而不是继续静态 + whole-archive：
    --   池唯一之后，同一批 .pb.cc 若在 DLL 与可执行文件里各链一份，
    --   静态注册会执行两次 → 同一文件在池里重复 → protobuf 内部
    --   GOOGLE_CHECK 失败直接中止进程（实测 0xC0000409，2026-10-24）。
    --   所以动态库化之后，gencode 在进程里**只能有一份**，
    --   消费方改为从 DLL 导入符号，whole-archive 全部取消。
    set_kind(has_config("shared") and "shared" or "static")
    -- 符号导出：**不挂** export_all（扫 .obj 生成 .def）。gencode 的导出交给
    -- protoc 的 dllexport_decl（见下方三步走），原因：.def 方案对 protobuf 36.x
    -- 的 inline setter 无解 —— 简单字段的 setter/mutable_ 生成在 .pb.h 里
    -- （inline），.pb.cc 自己不调用就不会生成符号，.def 扫描扫不到；
    -- 而消费方带 dllimport 又会强制引用 `__imp_set_height` 之类 → LNK2019
    -- （22 个，2026-10-24 实测）。dllexport 类则会让 MSVC **无条件生成**全部
    -- inline 成员（含从未调用的），导出链路完整。
    -- 非 Windows 平台无宏注入（rule 只在 Windows 传 dllexport_decl），
    -- ELF/Mach-O 默认全可见，行为不变。
    if has_config("shared") then
        -- 动态库之间不继承可执行文件的 RUNPATH，必须自带搜索路径，否则
        -- datatools_cpp.so 找不到同目录的 libdatatools_protos.so。
        add_rpathdirs(is_plat("macosx", "iphoneos") and "@loader_path" or "$ORIGIN")
    end
    -- Windows + 动态库：protobuf 运行时的 3 个 DLL 必须与产物同目录。
    -- 链接器不搬运行时 DLL，缺了全部 exe 一律 0xC0000135 STATUS_DLL_NOT_FOUND
    -- （2026-10-24 实测）。xmake 没有"自动复制运行时 DLL"的内置行为，这里
    -- after_build 从 protobuf-cpp 包的 bin/ 拷到 targetdir —— 所有 target 共用
    -- 一个输出目录，拷一次全链路（datatools_protos.dll / datatools_cpp.dll /
    -- 各测试与示例 exe）都能直接跑，不必手工 cp 或配 PATH。
    -- 只在 shared + Windows 做：静态形态 protobuf 静态链入、不依赖这些 DLL；
    -- 非 Windows 靠上面的 rpathdirs($ORIGIN) 已解决。
    -- ⚠️ abseil 保持静态链接（共享会让 protoc.exe 起不来，见顶部依赖注释），
    --    所以这里只有 3 个；哪天 abseil 改共享，这个列表要跟着加。
    if has_config("shared") and is_plat("windows") then
        after_build(function (target)
            local pkg = target:pkg("protobuf-cpp")
            local bindir = pkg and path.join(pkg:installdir(), "bin")
            if not bindir or not os.isdir(bindir) then
                return
            end
            for _, dll in ipairs({"libprotobuf.dll", "libutf8_range.dll",
                                  "libutf8_validity.dll"}) do
                local src = path.join(bindir, dll)
                if os.isfile(src) then
                    os.cp(src, path.join(target:targetdir(), dll))
                end
            end
        end)
    end

    -- ----------------------------------------------------------------
    -- gencode 跨 DLL 边界（Windows，2026-10-24 实测，非常容易漏）
    -- ----------------------------------------------------------------
    -- protoc 生成的类**没有导出宏**，而消费方（datatools_cpp.dll 自己也算）
    -- 要正确拿到 vtable(`??_7...`) / typeinfo(`??_R0?AV...`) / `_class_data_`
    -- 必须带 __declspec(dllimport)：这些都是**数据**符号，MSVC 导入库只给
    -- `__imp_xxx`，不写 dllimport 就解析到导入地址表槽位本身 —— 于是
    -- 构造对象、虚调用（SerializeAsString → GetMetadata）、dynamic_cast
    -- 全部读到垃圾指针 → AV（实测 0xC0000005 / 0xC0000409）。
    --   注意影响面不止"消费方做 dynamic_cast"：datatools_cpp.dll 的 fast path
    --   直接 `new PointCloud2()` 一样炸（vtable 也得从 protos.dll 导入）。
    --
    -- 三步走：
    --   1) protoc 加 `--cpp_out=dllexport_decl=DATATOOLS_PROTOS_API:`
    --      → 生成 `class DATATOOLS_PROTOS_API Imu final : ...`。
    --      注入方式见 rule("datatools.proto_cpp")：内置 protobuf.cpp rule
    --      插不进参数，只能自写一条 rule 复刻它的 buildcmd。
    --   2) 本 target（构建 protos.dll）把该宏定义成 **__declspec(dllexport)**：
    --      MSVC 对 dllexport 类会**无条件生成全部 inline 成员**（.pb.h 里的
    --      setter/mutable_ 之类，哪怕 .pb.cc 自己从不调用），导出链路完整。
    --      ⚠️ 这里不能置空 + 靠 export_all 的 .def 兜底：inline 成员在 .pb.cc
    --      里未被调用就不生成符号，.def 扫不到，消费方 dllimport 引用
    --      `__imp_set_height` 直接 LNK2019（22 个，2026-10-24 实测）。
    --      也**不能再挂 export_all**：dllexport 与 .def 重复导出 → LNK4197。
    --   3) 消费方定义成 `__declspec(dllimport)`：由 datatools_cpp 以 public
    --      define 传播（见该 target 同款注释）。
    -- ⚠️ 只在动态库形态下传 dllexport_decl：静态形态所有代码在同一模块，
    --    生成的类不带宏，此时再定义宏反而编不过。
    -- ----------------------------------------------------------------
    if has_config("shared") and is_plat("windows") then
        add_defines("DATATOOLS_PROTOS_API=__declspec(dllexport)")
    end

    on_load(function (target)
        setup_protoc(target)
        -- ⚠️ 同一 target 上写两个 on_load 后者会**覆盖**前者（setup_protoc 就没了），
        --    所以标记只能塞进这一个。供自写 rule 判断是否拼 dllexport_decl
        --    （rule 的 hook 里读不到 target 作用域外的 option）。
        if has_config("shared") and is_plat("windows") then
            target:data_set("datatools.proto_dllexport", true)
        end
    end)

    -- 动态库 + Windows：换用自写 rule 以便给 protoc 传 dllexport_decl
    -- （rule("datatools.proto_cpp") 的注释里有完整来龙去脉）。
    -- 静态形态继续用内置 rule，行为一字不变。
    local _proto_rules = (has_config("shared") and is_plat("windows"))
        and {"datatools.proto_cpp"} or {"protobuf.cpp"}
    add_rules(table.unpack(_proto_rules))
    add_files(path.join(PROTO_SRC_DIR, "**.proto"), {
        proto_rootdir = PROTO_ROOT_FOR_RULE,
        -- 跨盘时指向 proto 源根；生成码落点由 _proto_gencode_path() 解析；
        -- 同盘为 nil，rule 用默认 autogendir，行为与此前完全一致。
        proto_autogendir = PROTO_AUTOGENDIR,
        -- 跨盘时给自写 rule 一个稳定的 -I 根，用于按包相对路径定位生成码。
        proto_src_root = _proto_cross_drive and PROTO_I_FLAG or nil,
        proto_flags = {"-I" .. PROTO_I_FLAG},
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
        -- 跨盘符处理：与上面 ros2_std 那段同一套做法（2026-10-21 实测）。
        -- 原先这里调 `_ensure_local_proto()` 把 proto 镜进 build/.proto_src/ ——
        -- 那个函数从来没存在过（描述期沙箱只读：os.mkdir/cp/exec/touch/io 全不
        -- 可用，拷贝走不通），于是 `has_config("ecal")` 一为真就 raise
        --   unknown interface: _ensure_local_proto()
        -- 跨盘时改用 proto_autogendir = 源根 + proto_rootdir = "gens"：protoc 的
        -- --cpp_out 与 compile 输入落在同一目录，-I 用绝对路径（protoc 接受）。
        -- 代价：生成码落进源码树 proto/gens/（仓库 .gitignore 已忽略）。
        local _slam_rel = path.relative(SLAM_PROTO_DIR, os.projectdir())
        local _slam_cross = _slam_rel == nil
            or _slam_rel:find(":", 1, true) ~= nil
        add_files(path.join(SLAM_PROTO_DIR, "slam_common/**/*.proto"), {
            proto_rootdir = _slam_cross and "gens" or _slam_rel:gsub("%.%.", "__"),
            -- 跨盘时指向 proto 源根；生成码落点由 _proto_gencode_path() 解析；
            -- 同盘为 nil，rule 用默认 autogendir，行为与此前完全一致。
            proto_autogendir = _slam_cross and SLAM_PROTO_DIR or nil,
            proto_src_root = _slam_cross and SLAM_PROTO_DIR or nil,
            proto_flags = {"-I" .. (_slam_cross and SLAM_PROTO_DIR or _slam_rel)},
            proto_public = true
        })
    end

    -- ----------------------------------------------------------------
    -- 反射入口（2026-10-26）：按 protobuf 全名取 FileDescriptorSet
    -- ----------------------------------------------------------------
    -- 必须编进**本 target**：`DescriptorPool::generated_pool()` 是**每模块
    -- 一份**（eCAL 自带的 protobuf 是静态库，没有 .dll），而生成码正是在这里
    -- 注册的。把这个 TU 放到调用方去编，eCAL 构建下查到的就是空池 ——
    -- webots_bridge 的 13 条类型声明全变成"生成码里查不到"（2026-10-26 实测），
    -- 完整推演见 include/datatools_cpp/proto/descriptor_set.hpp 顶部注释。
    -- 静态形态（--shared=n）下本 target 是静态库，符号跟着调用方一起链进去，
    -- 行为不变（那时池本来就是调用方那份）。
    add_files(path.join(os.scriptdir(), "src/proto/descriptor_set.cpp"))
    add_includedirs(path.join(os.scriptdir(), "include"))
    -- /bigobj: protobuf 生成代码的段数容易超默认上限（MSVC 报 C1128）。
    if is_plat("windows") then
        add_cxflags("/bigobj", {force = true})
    end

    -- protobuf 运行时：gencode 引用 protobuf 符号，public 让下游一并链接。
    -- 与 --ecal 无关：Windows/macOS 走 xrepo 的 protobuf-cpp，Linux 走系统库
    -- （eCAL 包不再提供 protobuf，见文件顶部注释）。
    if is_plat("linux") then
        add_syslinks("protobuf")
    else
        add_packages("protobuf-cpp", {public = true})
    end

-- ============================================================================
-- 库 target
-- ============================================================================

target("datatools_cpp")
    set_kind(has_config("shared") and "shared" or "static")
    -- 符号导出（2026-10-24）：Windows 下由 xmake 扫描本 target 的全部 .obj
    -- 自动生成 export_all.def，链接器据此产出 .dll + 导入库 .lib —— 源码里
    -- 不需要任何 __declspec(dllexport)，export_classes=true 连 C++ 类
    -- （构造/析构/成员函数/vtable/RTTI）一起导出。
    -- ⚠️ 该规则内部 assert(target:is_shared())，所以只能挂在动态库形态上；
    --    非 Windows 平台规则内部直接 return（ELF/Mach-O 默认全可见）。
    -- ⚠️ 与 /GL（全程序优化）互斥：/GL 产出的 .obj 不是完整 COFF，
    --    dumpbin 读不出符号表。本项目 release 用 optimize=fastest（/O2），
    --    不含 /GL；若以后改成 smallest（/O1 /GL）必须同时关掉本规则。
    if has_config("shared") then
        add_rules("utils.symbols.export_all", {export_classes = true})
        -- 运行期定位同目录的 libdatatools_protos.so / libdatatools_cpp.so。
        add_rpathdirs(is_plat("macosx", "iphoneos") and "@loader_path" or "$ORIGIN")
    end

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
    -- 与 --ecal 无关（见文件顶部注释）：两种模式都走 protobuf-cpp / 系统 protobuf。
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

    -- gencode 已拆到独立的 datatools_protos 静态库（见上方该 target 注释）。
    -- 本库通过 add_deps 拿到生成的 .pb.h 头（public 传播），链接时只按引用拉取
    -- 被显式 #include 的类型；全量链入由消费通用转换器的 target 用 whole_archive 负责。
    add_deps("datatools_protos")
    -- 消费方（含本库自己，fast path 直接 new PointCloud2）必须带 dllimport：
    -- typeinfo / vtable 是数据符号，导入库只给 __imp_xxx，不声明就解析到
    -- 导入地址表槽位 → 构造/虚调用/dynamic_cast 读到垃圾 → AV。
    -- public 传播给所有下游（tests / examples / slam_common）。
    -- 构建 protos.dll 时该宏为空（见 datatools_protos 里的注释）。
    if has_config("shared") and is_plat("windows") then
        add_defines("DATATOOLS_PROTOS_API=__declspec(dllimport)", {public = true})
    end
    -- gencode 现在是独立的动态库（protos 不再静态链进本库），全量可见、
    -- gencode 现在是独立的动态库（protos 不再静态链进本库），全量可见、
    -- 只注册一次；消费方从它的导入库取符号，无需 /WHOLEARCHIVE。
    -- （--shared=n 时 protos 回到静态形态，whole-archive 由消费方负责，
    --  见 datatools_add_target 里的同款处理。）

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
            -- （lib 前缀 / .so 后缀由 ld 处理）。
            -- ⚠️ 只链 core（2026-10-29）：ecal_core_pb / ecal_app_pb /
            -- ecal_ecaltime_pb / ecal_protobuf_base 不再上链接行 —— 本仓一个 eCAL
            -- protobuf 类型都不用，带上去只是把 eCAL 的静态 protobuf 拖进来
            -- （Linux 上这些 .a 会去啃系统 libprotobuf.so，既冗余又掩盖符号来源）。
            add_syslinks("ecal_core", "ecal_core_c", "protobuf", "pthread")
        else
            -- public: DATATOOLS_CPP_HAS_ECAL 公开传播，下游头文件（proto_utils.hpp 等）
            -- 会条件包含 <ecal/...>，头文件路径必须一起传播；下游 target
            -- （svar_ecal 的 messenger_ecal.cpp、webots_bridge 等）直接调 eCAL API，
            -- 导入库也必须 public。
            -- ecal 包（本仓 thirdparty/xrepo/packages/e/ecal）只带 core：
            --   includedirs = <installdir>/include（只装 ecal/ 一棵，不带 google/）
            --   links       = ecal_core / ecal_core_c（release 或 debug）
            -- 所以链接行里不会再出现 ecal_*_pb / ecal_protobuf_base / libprotobuf。
            -- 💡 eCAL 安装树的 include 根**不能**直接当 include 用：那里面还躺着它自带
            -- 的 google/protobuf 3.11.4 头和 H5*.h，会盖住 protobuf-cpp 的头
            -- （实测 convert.cpp 报 "PROTOBUF_VERSION was previously defined"）。
            -- 包在 on_install 里就把这棵树隔离掉了，这里无需额外处理。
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

-- datatools_protos 是否编成动态库（与 target 里的判据必须逐字一致）：
-- 动态库形态下 gencode 在进程里只有一份（protos.dll/.so），消费方导入即可，
-- 任何 whole-archive 都会让静态注册跑两遍 → protobuf 重复注册直接中止进程。
local function _protos_is_shared()
    return has_config("shared")
end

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
        -- 运行期定位同目录的 libdatatools_cpp.so / libdatatools_protos.so。
        -- Linux 默认不搜索可执行文件所在目录，缺这条就是
        -- "libdatatools_cpp.so: cannot open shared object file"。
        if has_config("shared") then
            if not is_plat("windows") then
                add_rpathdirs(is_plat("macosx", "iphoneos") and "@loader_path" or "$ORIGIN")
            end
            -- protos 是 datatools_cpp 的**非 public** 依赖，链接行不会自动带上；
            -- 而 exe 直接 #include "sensor_msgs/msg/Imu.pb.h" 并构造消息，
            -- 必须显式依赖一次才能拿到它的导入库（Linux 上是
            -- "DSO missing from command line"）。
            add_deps("datatools_protos")
        end
        -- 额外依赖（如 source 测试自己需要压一个 lz4 chunk）。
        -- ⚠️ 库改成动态库后，库 target 上的**私有**包（lz4 / sqlite3 / zstd /
        -- openssl）不再随 add_deps 传播给可执行文件 —— 静态库时代是靠链接行
        -- 直接带过去的。凡是 exe 源码自己直接调这些库符号的，必须在这里显式声明。
        if extra_packages then
            add_packages(table.unpack(table.wrap(extra_packages)))
        end
        -- 通用转换器需要全量 gencode（见 datatools_protos target 注释）。
        -- protos 已是动态库时（非 Windows + --shared）不需要、也不能 whole-archive。
        if whole_archive_protos and not _protos_is_shared() then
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
        if not is_plat("linux") then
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
    -- sqlite3: test_source.cpp 自己调 sqlite3_* 造 db3 夹具；动态库化后库的
    --          私有依赖不再传播到可执行文件，必须显式声明（见 helper 注释）。
    datatools_add_target("datatools_cpp_source_test", "binary", "tests/test_source.cpp",
                         {"lz4", "sqlite3"})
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

-- R5 背压·消费端 ack 客户端自检（协议对拍 + 非阻塞 + 每一条帧各回一条 ack；
-- 2026-10-14 载荷级格式去掉 EOF 控制帧后不再有 EOF 特例，d1aa4ef）。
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
