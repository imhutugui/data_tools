-- ============================================================================
-- standalone_odometry — 跨平台构建脚本（xmake）
--
-- 支持平台: Ubuntu / macOS / Windows
--
-- 常用命令:
--   xmake f -m release                     # 配置（默认 Release）
--   xmake                                  # 构建
--   xmake run standalone_odometry --config_file=config/config_vanjee.yaml
--
-- 说明: 原构建脚本为 CMakeLists.txt + cmake/*.cmake（small_gicp / nanoflann /
-- kiss_matcher 三个模块）。此处统一收敛到一个 xmake.lua。
--
-- 依赖较重（PCL / Ceres / TBB / OpenMP），首次配置会从 xmake-repo 拉源码编译，
-- 耗时较长；若系统已装同版本库，xmake 会优先复用系统库而不重新编译。
--
-- ---------------------------------------------------------------------------
-- Windows/MSVC 验证状态（已实测通过）
-- ---------------------------------------------------------------------------
--   xmake f -y && xmake build -y -r         # EXIT=0，产出 standalone_odometry.exe
--   xmake run standalone_odometry --config_file=config/config_lio.yaml
--
-- 两条必须保持成立的验收标准（用于防止 vcpkg 污染回潮）：
--   1) xmake show -t <target> | grep -i vcpkg   → 必须为 0
--   2) xmake require --list | grep ", system"   → 只应出现 cmake / ninja
--
-- 注意：修改本文件中任何编译标志后，**必须用 `xmake build -y -r` 强制全量重编**。
-- 实测 xmake 不会因标志变更而自动判定目标失效，增量构建会静默沿用旧产物。
--
-- 为让 MSVC 能编译 vendored 第三方代码，本仓库对其做了少量源码级可移植性修改
-- （均为「MSVC 分支替换 / 加编译器守卫」，GCC/Clang 路径不变）：
--   · thirdparty/kiss_matcher  ROBINMatching.hpp   ssize_t 缺失 → SSIZE_T 垫片
--   · thirdparty/kiss_matcher  ROBINMatching.cpp / GncSolver.cpp
--                              OpenMP 循环索引 size_t → Eigen::Index（C3016）
--   · thirdparty/kiss_matcher  KISSMatcher.hpp     __attribute__((aligned)) → alignas
--   · thirdparty/robin         core.hpp 等         OpenMP 循环索引 → std::ptrdiff_t
--   · thirdparty/robin         pkc.cpp             __sync_fetch_and_* → Interlocked 适配层
--   · thirdparty/pmc           pmc_utils.cpp       dirent/sys.time → filesystem/chrono
--   · thirdparty/pmc           pmc_input.h         unistd.h + getopt 用 #if 隔离
--   · thirdparty/pmc           pmc_heu.cpp         omp atomic read/write → std::atomic
--   · src/common/file_io.hpp                       boost::filesystem::copy_option
--                                                  （Boost 1.86 已删除）→ 版本守卫常量
--   · src/common/glog_utils.hpp 等                 google::INFO → google::GLOG_INFO
-- 详见 ~/.workbuddy/skills/xmake-build/SKILL.md 的「删除/POSIX-only API」一节。
-- ============================================================================

set_project("standalone_odometry")
set_version("0.1.0")
set_xmakever("3.0.0")
set_languages("c++17")
set_encodings("utf-8")

-- ============================================================================
-- 可选编译（R1 后续）：本工程是测试脚手架，依赖极重（PCL/Ceres/TBB）。
--   - 独立构建（cd standalone_odometry && xmake）：默认开启，行为不变；
--   - 被其它工程 includes() 引入：默认关闭，只有显式 --odometry=y 才编译，
--     引用方（datatools_cpp 等）不会被动拖入重型依赖。
-- 判据：os.projectdir() 是「主工程的根」。被 includes 时它指向引用方根目录，
--     与本文件所在目录不同；独立构建时两者相同。
--     注意 xmake 无官方 API 区分主/子工程，这个判据依赖该实现细节（实测 OK）。
-- ⚠️ 判断必须用 get_config == nil 而不是 has_config：`xmake show` 等只读命令
--     不加载配置，has_config 对未配置选项一律 false（会让独立构建也拿不到
--     target，实测踩过；同 datatools_cpp/xmake.lua on_load 里的注释）。
local _SELF_DIR = os.scriptdir()
local _IS_STANDALONE = (path.absolute(os.projectdir()) == path.absolute(_SELF_DIR))
            or (path.absolute(os.projectdir()) == path.absolute(path.directory(_SELF_DIR)))
option("odometry", {default = true, showmenu = true,
        description = "Build standalone_odometry targets (test scaffold; default off when included by other projects)"})
local _odometry_opt = get_config("odometry")
local _BUILD_ODOMETRY
if _odometry_opt == nil then
    _BUILD_ODOMETRY = _IS_STANDALONE   -- 未显式配置：独立=开，被引入=关
else
    _BUILD_ODOMETRY = _odometry_opt
end
if not _BUILD_ODOMETRY then
    -- 引用方未显式开启：跳过全部 target 定义，也不注册任何包依赖。
    -- 直接 return：add_requires(pcl/ceres/tbb...) 一行都不会执行。
    return
end

-- ============================================================================
-- 选项
-- ============================================================================

option("small_gicp_header_only", {default = true, showmenu = true,
        description = "Use small_gicp as header-only (no separate static lib)"})
option("viewer", {default = false, showmenu = true,
        description = "Build the Iridescence/ImGuizmo viewer (heavy, off by default)"})
option("openmp", {default = true, showmenu = true,
        description = "Enable OpenMP parallelism"})
option("ceres_suitesparse", {default = false, showmenu = true,
        description = "Let Ceres use SuiteSparse (huge dependency: ~4400 compile units; off = Eigen sparse solver)"})
option("proto_autogen", {default = true, showmenu = true,
        description = "Generate C++ proto with protoc instead of using pre-generated code"})
option("proto_src_dir", {default = "", showmenu = true,
        description = "Root directory of .proto sources"})
option("proto_prebuilt_dir", {default = "", showmenu = true,
        description = "Directory holding pre-generated .pb.cc/.pb.h"})

-- ============================================================================
-- 路径
-- ============================================================================

local _proto_opt = get_config("proto_src_dir")
local PROTO_SRC_DIR = (_proto_opt and _proto_opt ~= "") and _proto_opt
    or path.join(os.projectdir(), "proto_gen/cpp/ros2_std")

local _prebuilt_opt = get_config("proto_prebuilt_dir")
local PROTO_PREBUILT_DIR = (_prebuilt_opt and _prebuilt_opt ~= "") and _prebuilt_opt
    or path.join(PROTO_SRC_DIR, "gen")

-- 见下方 add_files 处注释：内置 protobuf.cpp rule 的生成路径用的是「源文件目录」
-- 并做 ..→__ 消毒（core/project/target.lua:1684），而 --cpp_out 用的是
-- path.join(rootdir, proto_rootdir)（rules/protobuf/proto.lua:115）纯拼接。
-- 两者要落到同一目录，所以这里必须传「同样消毒后」的相对路径。
local PROTO_SRC_REL = path.relative(PROTO_SRC_DIR, os.projectdir()) or PROTO_SRC_DIR
local PROTO_ROOT_FOR_RULE = PROTO_SRC_REL:gsub("%.%.", "__")

local THIRDPARTY = path.join(os.projectdir(), "thirdparty")

-- ============================================================================
-- 依赖
-- ============================================================================
-- 包名以 xmake-repo 为准（注意 eigen 不是 eigen3，ceres 是 ceres-solver）。
--
-- ⚠️ 关于「不引入 vcpkg 的库」：
--    xmake 的包查找顺序是 xmake(xrepo) → vcpkg → conan → pkgconfig/system
--    （modules/package/manager/find_package.lua:44-82），而只有 opt.system == false
--    时才会把 vcpkg/conan 从候选里去掉。xmake 判定"vcpkg 可用"的依据只是
--    环境变量 VCPKG_ROOT（detect/sdks/find_vcpkgdir.lua:45），本机
--    VCPKG_ROOT=E:\vcpkg 且 PATH 含 /e/vcpkg —— 所以**默认情况下 vcpkg 一直在候选里**，
--    一旦 xrepo 没接住就会静默换源。
--
--    本项目的处置（已逐个核对过，结论见文件下方两处 requireconfs/add_requires）：
--      · 直接依赖：pcl / ceres-solver / boost / eigen / glog / yaml-cpp / lz4 /
--        protobuf-cpp 全部走 xrepo，不需要干预；
--      · 需要 {system = false} 的只有 **tbb**（被 vcpkg 接管）；
--      · 传递依赖里被 vcpkg 接管的有 4 个：zlib / libpng / metis / gklib，
--        用 add_requireconfs 在下游依赖链上封死（见下方注释）；
--      · protoc 既不能用系统版（会抓到 eCAL 3.11.4）也不能加 system = false
--        （会连带触发 abseil 重复实例构建失败），改为在 target 里显式钉路径，
--        详见 requires 区那段注释。
--
--    ⚠️ 不要图省事给所有 add_requires 都加 {system = false}：实测这样会让
--    protobuf-cpp 的传递依赖 abseil 被解析成一个**新实例**（缓存目录出现
--    cache/packages/.../abseil_1），而该实例在本机编译期稳定失败
--    （CMake 报找不到 C++ 编译器），整个配置被卡死。
--    即「把开关撒得越广，需要重新构建的包越多、越容易撞上未知坑」。
--    （对已验收的 datatools_cpp / tf2_zmq 同理：只加在需要的地方。）
--
--    最终验收（两条都必须干净）：
--      xmake show -t standalone_odometry_lib | grep -i vcpkg      # 期望 0 行
--      xmake require --list | grep ", system"                     # 只应剩 cmake / ninja

-- eigen 版本冲突的处理，见下方 add_requireconfs。
add_requires("eigen 3.4.1")
-- pcl 只用到 common / io / filters 三个模块，把用不到的重组件关掉：
--   opengl / glew / libusb / qhull 是 pcl_visualization、pcl_io(相机)、pcl_surface
--   才需要的，默认值都是 true，会连带拉一堆图形依赖，且要编译很久。
--   qt 默认 "AUTO"，本机装了 Qt（standalone_odometry/build/.qt）会被自动启用，
--   实测会额外引入整套 Qt 目标，故显式置 "NO"。
add_requires("pcl", {configs = {
    opengl = false,
    glew   = false,
    libusb = false,
    qhull  = false,
    vtk    = false,
    qt     = "NO",
}})
add_requires("yaml-cpp")
add_requires("glog")
-- Boost：显式开启 asio，并让 config 集与 pcl 1.15.1 配方要求的**完全一致**
--   pcl 配方（xmake-repo/packages/p/pcl/xmake.lua:44）写的是
--   add_deps("boost", {configs = {asio = true, filesystem = true, serialization = true,
--                                 date_time = true, iostreams = true, system = true,
--                                 thread = true, graph = true}})
--   xmake 对同一个包的**不同 config 集会各建一份实例**（日志里出现 boost#1），
--   所以本项目只要少要或多要一个 config，就会额外编译一整套 Boost（十几分钟）。
--   对齐后两者共用缓存里的同一份产物。
--
-- 为什么必须显式开 asio（而不能再走 cmake = false 的 b2 路径）：
--   本项目 src 里用了 header-only 的 Boost.Beast / Boost.Asio：
--     #include <boost/beast/websocket.hpp>  #include <boost/asio.hpp> ...
--   xmake-repo 的 boost 配方在 cmake 路径下会把「未启用的库」写进
--   BOOST_EXCLUDE_LIBRARIES（packages/b/boost/cmake/install.lua:93-107），
--   被排除的库**头文件不安装**。可用豁免的只有 header_only_buildable 白名单
--   （libs.lua:174：graph_parallel/system/exception/regex/math/container/config/uuid），
--   **asio 不在其中**，因此默认配置下 boost/asio.hpp 缺失 → 编译 C1083。
--   本地实测：默认 config 的 cmake 变体 boost/asio/*.hpp 计数 0；asio=true 后正常。
add_requires("boost", {configs = {
    asio          = true,
    filesystem    = true,
    serialization = true,
    date_time     = true,
    iostreams     = true,
    system        = true,
    thread        = true,
    graph         = true,
}})
-- ceres-solver 的 suitesparse 默认开启，会连带编译整个 SuiteSparse
-- （AMD/CAMD/COLAMD/CHOLMOD/UMFPACK/SPQR + GraphBLAS，本地实测 4409 个编译单元，
--  MSVC 上是几十分钟量级）。关掉后 Ceres 退化为使用 Eigen 自带的稀疏求解器：
-- 数值结果一致，性能略降。需要时用 `xmake f --ceres_suitesparse=y` 打开。
add_requires("ceres-solver", {
    configs = {suitesparse = get_config("ceres_suitesparse")}})
-- tbb：本机 VCPKG_ROOT=E:\vcpkg 存在时 xmake 会把 vcpkg 放进候选（见文件顶部说明），
-- 而 xrepo 那边解析出的 tbb 变体不被接受，于是静默换源到 vcpkg 的 tbb ——
-- 连带把 vcpkg 的 Boost 头文件目录塞进 -external:I（vcpkg 那份是 1.91，
-- xrepo 那份是 1.92），报 error C2039: "copy_option" 不是 "boost::filesystem" 的成员。
-- 封死后 xmake 只能回退到 xrepo 并现场编译 tbb，来源唯一可控。
add_requires("tbb",          {system = false})
add_requires("lz4")          -- kiss_matcher 依赖（原 CMake 用手工 find_library）
add_requires("protobuf-cpp")
-- flann：**显式 require**，即使 pcl 已经传递带进来了。
--   原因见 kiss_matcher target 里的说明：项目里 vendored 的 thirdparty/flann 是
--   1.9.1，而实际参与链接的是 pcl 依赖的 xrepo flann 1.9.2，头文件/库必须同源。
add_requires("flann")
-- openmp：xmake 3.x 已废弃 `add_rules("c++.openmp")`，官方替代是 add_packages("openmp")。
--   该包只提供编译标志（MSVC: /openmp；GCC/Clang: -fopenmp），不做下载安装。
--   注意它不提供链接标志：MSVC 侧 omp.h 会让编译器自动引入 vcomp.lib，
--   因此最终 exe 仍会（正确地）依赖 VCOMP140.DLL —— 可用该 DLL 是否出现在
--   导入表来验证 OpenMP 未静默退化成单线程。
add_requires("openmp")
-- 不要再 add_requires("protoc") / add_packages("protoc")！
--   原因一（选错工具）：xrepo 的 protoc 是个 kind=binary 的空壳包
--   （packages/p/protoc/xmake.lua：on_install 是空函数，只有 add_deps("protobuf-cpp")），
--   本身不装任何东西。一旦允许 system 解析，xmake 就会顺着 PATH 抓到
--   本机 eCAL 自带的 D:\Programs\eCAL\bin\protoc.exe（v3.11.4），
--   生成的老 gencode（#include <google/protobuf/stubs/common.h>、
--   `#if GOOGLE_PROTOBUF_VERSION < 3006001`）与 xrepo 的 libprotobuf 36.0 不匹配。
--   原因二（强制 xrepo 会炸）：把 system 关掉（{system = false}）虽然能挡住
--   eCAL，但会让 xmake 把 protoc 当成"需要现场构建的包"，进而把 protobuf-cpp
--   的传递依赖 abseil 解析出一个**新实例**（cache/packages/.../abseil_1），
--   该实例在本机 CMake 配置阶段稳定失败（CMAKE_CXX_COMPILER not found），
--   整个 `xmake f` 被卡死。两条路都不通。
--   正解：protobuf-cpp 配方默认 `tools = true`，会装出配套的
--   bin/protoc.exe（本机实测 .../protobuf-cpp/36.0/<hash>/bin/protoc.exe）。
--   直接在 target 的 on_load 里把它钉进 target data（见 lib target 内的说明），
--   绕开 find_tool 的 PATH 猜测。

-- ============================================================================
-- 传递依赖版本改写（Windows/MSVC 上实测踩到，必须保留）
-- ============================================================================
-- 问题：xmake-repo 现在把 eigen 5.0.1 列为最新版，而 pcl 的配方对 eigen 是
-- **无版本约束**的 add_deps("eigen")，于是 pcl 那一支解析到 5.0.1；
-- 同时 ceres-solver 写的是 add_deps("eigen <5.0")，解析到 3.4.1。
-- 两个约束无法合并，xmake 会并存安装两个实例，并把 5.0.1 塞进 pcl 的
-- CMAKE_PREFIX_PATH。而 PCL 1.15.1 的 CMakeLists:302 是
--   find_package(Eigen3 3.3 REQUIRED)
-- CMake 默认 SameMajorVersion 兼容规则会拒掉 major=5，报
--   Could not find a configuration file for package "Eigen3" ...
--     .../eigen/5.0.1/.../Eigen3Config.cmake, version: 5.0.1
--   The version found is not compatible with the version requested.
--
-- 注意：只在项目根写 add_requires("eigen 3.4.1") **不够**——它只约束本项目的
-- 直接依赖，不会改写 pcl 包内部那条无约束的 add_deps("eigen")。
-- 必须用 add_requireconfs 显式改写下游依赖链上的 eigen 版本要求。
add_requireconfs("**.eigen", {version = "3.4.1", override = true})

-- ============================================================================
-- 阻断 vcpkg 接管「传递依赖」—— C2039 的**真正**根因在这儿
-- ============================================================================
-- 直接依赖（pcl / ceres-solver / boost …）本身没问题，全走 xrepo。
-- 但 pcl / ceres-solver 内部还带了一批**传递依赖**，本机 VCPKG_ROOT=E:\vcpkg
-- 存在时它们会被 vcpkg 接走（`xmake require --list` 里标 `, system`）：
--
--   require(zlib):    v1.3.2,   system -> E:\vcpkg\installed\x64-windows-static-md\lib\zs.lib
--   require(libpng):  v1.6.58,  system -> ...\lib\libpng16.lib
--   require(metis):   v5.2.1,   system -> ...\lib\metis.lib      （ceres-solver 无条件依赖）
--   require(gklib):   ...       system -> ...\lib\gklib.lib      （metis 的依赖）
--
-- 危害不只是「混用了 vcpkg 的库」——真正致命的是它把 **vcpkg 的 include 根目录**
-- 塞进了编译命令行，而该目录下**恰好也有一份 Boost**：
--   E:\vcpkg\installed\x64-windows-static-md\include\boost   ← Boost 1.91
--   C:\...\.xmake\packages\b\boost\1.92.0\...\include\boost  ← Boost 1.92（xrepo）
-- 且 `-external:I` 的顺序里 vcpkg 那份**排在 xrepo 之前**（实测编译命令：
--   ... -external:IE:\vcpkg\installed\x64-windows-static-md\include \
--       -external:IC:\...\boost\1.92.0\f40e...\include ...）
-- 于是「头文件是 1.91、链接的库是 1.92」，报出
--   error C2039: "copy_option": 不是 "boost::filesystem" 的成员
-- 这条报错极具误导性（看起来像 Boost 配置问题），实际是 zlib/libpng/metis/gklib
-- 四个传递依赖被 vcpkg 接管导致的。
--
-- 处置：用 add_requireconfs 在**下游依赖链**上关掉 system（同 eigen 的教训：
-- 只写 add_requires 管不到别人配方里的 add_deps）。
-- 验收标准（必须为 0）：`xmake show -t standalone_odometry_lib | grep -i vcpkg`
add_requireconfs("**.zlib",   {system = false})
add_requireconfs("**.libpng", {system = false})
add_requireconfs("**.metis",  {system = false})
add_requireconfs("**.gklib",  {system = false})

-- ============================================================================
-- Boost 链接名（平台前缀不同，别写死）
-- ============================================================================
-- xmake 的 links 值是**直接**交给链接器的，xmake 不会替你补 lib 前缀。
-- xmake-repo 的 boost 配方自己算过这件事（packages/b/boost/cmake/install.lua:5-12
-- 的 _mangle_link_string）：
--   Windows 静态库 → libboost_xxx.lib   （BOOST_INSTALL_LAYOUT=system 的产物名）
--   其他平台       → libboost_xxx.a/.so（-l 时写 boost_xxx）
-- 这里复用同一规则；只列真正有产物的库（依据是本地 install 树 lib/ 的实际内容），
-- 见下方 target 里对 links 覆盖的说明。
local BOOST_LINK_PREFIX = is_plat("windows") and "libboost_" or "boost_"
local BOOST_PACKAGE_LINKS = {}
for _, _name in ipairs({"filesystem", "thread", "date_time",
                         "chrono", "atomic", "container"}) do
    table.insert(BOOST_PACKAGE_LINKS, BOOST_LINK_PREFIX .. _name)
end

-- ============================================================================
-- 第三方库（vendored 源码，位于 thirdparty/）
-- 依赖链: kiss_matcher → robin → pmc；另有 header-only 的 xenium / nanoflann /
-- small_gicp，仅需 include 路径。
-- flann 例外：虽然也是 header-only 用法，但**必须用 xrepo 的包**而不是 vendored
-- 副本（头文件要与 pcl 传递链接进来的 flann 实现同源），见 kiss_matcher target。
-- 保留但不使用的 vendored 副本：thirdparty/flann（1.9.1）、thirdparty/core
-- （与 src/core 逐字节相同的旧快照，两个构建系统都不引用）。
-- ============================================================================

-- pmc：最大团搜索（回环校验）
target("pmc")
    set_kind("static")
    add_files(path.join(THIRDPARTY, "pmc/*.cpp"))
    add_includedirs(path.join(THIRDPARTY, "pmc"),
                    path.join(THIRDPARTY, "pmc/include"), {public = true})
    -- xmake 没有 target 级的 set_pic（"pic" 只是**包**的 config，
    -- 见 add_requires(pkg, {configs = {pic = false}})），目标级 PIC 只能加编译选项。
    -- GCC/Clang 用 -fPIC（对齐 CMake 的 POSITION_INDEPENDENT_CODE ON，
    -- 现代发行版默认 -fPIE，静态库不带 PIC 可能链接失败）；
    -- MSVC 无对应选项（Windows 上 DLL 天然位置无关），故按平台守卫。
    if not is_plat("windows") then
        add_cxflags("-fPIC")
    end
    if has_config("openmp") then
        add_packages("openmp")   -- 官方替代已废弃的 add_rules("c++.openmp")，自动适配 GCC/Clang/MSVC
    end

-- robin：图匹配求解
target("robin")
    set_kind("static")
    if is_plat("windows") then add_defines("_USE_MATH_DEFINES") end
    add_files(path.join(THIRDPARTY, "robin/src/*.cpp"))
    add_includedirs(path.join(THIRDPARTY, "robin"),
                    path.join(THIRDPARTY, "robin/include"),
                    path.join(THIRDPARTY, "xenium"),
                    path.join(THIRDPARTY, "pmc"), {public = true})
    add_packages("eigen")
    add_deps("pmc")
    if not is_plat("windows") then add_cxflags("-fPIC") end
    if has_config("openmp") then
        add_packages("openmp")
    end

-- kiss_matcher：回环匹配
target("kiss_matcher")
    set_kind("static")
    -- ⚠️ MSVC 的 <cmath> 默认**不定义** M_PI 等数学常量，必须显式开
    -- _USE_MATH_DEFINES。这是**每个编译单元自己的命令行**决定的事，主 target 上开了
    -- 不会传播到这里（实测漏掉就报
    --   FasterPFH.hpp(197): error C2065: "M_PI": 未声明的标识符）。
    if is_plat("windows") then add_defines("_USE_MATH_DEFINES") end
    add_files(path.join(THIRDPARTY, "kiss_matcher/core/kiss_matcher/*.cpp"))
    add_includedirs(path.join(THIRDPARTY, "kiss_matcher"),
                    path.join(THIRDPARTY, "kiss_matcher/core"),
                    path.join(THIRDPARTY, "robin"),
                    path.join(THIRDPARTY, "pmc"),
                    -- ⚠️ 这里**故意不加** vendored 的 thirdparty/flann：
                    --   1) 原 CMake 写的是 FLANN_PATH=thirdparty/flann，但真实的
                    --      flann.hpp 在 thirdparty/flann/include/flann/flann.hpp，
                    --      所以那条 include 从来没生效过（是死路径）；
                    --   2) 项目里唯一 include <flann/flann.hpp> 的地方是
                    --      kiss_matcher/core/kiss_matcher/ROBINMatching.hpp:20；
                    --   3) 真正参与链接的 flann 实现来自 pcl → librarydeps(flann)，
                    --      xrepo 版本是 1.9.2，而 vendored 那份是 1.9.1。
                    --   头文件与库不同源 = 又踩一次 Boost 那种坑，所以统一用
                    --   xrepo 的 flann（add_packages("flann")）。
                    path.join(THIRDPARTY, "xenium"), {public = true})
    add_packages("eigen", "tbb", "lz4", "flann")
    add_deps("robin")
    if not is_plat("windows") then add_cxflags("-fPIC") end
    if has_config("openmp") then
        add_packages("openmp")
    end

-- small_gicp：点云配准。默认 header-only，只有显式关闭该选项时才编译为静态库。
if not has_config("small_gicp_header_only") then
    target("small_gicp")
        set_kind("static")
        if is_plat("windows") then add_defines("_USE_MATH_DEFINES") end
        add_files(path.join(THIRDPARTY, "smallgicp/small_gicp/registration/*.cpp"))
        add_includedirs(path.join(THIRDPARTY, "smallgicp"), {public = true})
        add_packages("eigen", "tbb")
        if not is_plat("windows") then add_cxflags("-fPIC") end
        if has_config("openmp") then
            add_packages("openmp")
        end
end

-- ============================================================================
-- 主库
-- ============================================================================

target("standalone_odometry_lib")
    set_kind("static")

    add_files(
        -- core: SLAM 前端 / 后端
        "src/core/slam/frontend/State.cc",
        "src/core/slam/frontend/KILO.cc",
        "src/core/slam/frontend/eskf.cc",
        "src/core/slam/frontend/gaussian_voxel_map.cc",
        "src/core/slam/backend/backend.cc",
        "src/core/slam/backend/submap.cc",
        "src/core/slam/backend/factor_graph/factor_graph.cc",
        "src/core/slam/backend/loop_closure/loop_detector/euclidean_method.cc",
        "src/core/slam/backend/loop_closure/loop_closure.cc",
        "src/core/slam/tool/tiled_map.cc",
        -- interface / preprocess / viewer(stub)
        "src/ws_interface.cc",
        "src/interface/common/options.cc",
        "src/preprocess/lidar_processing.cc",
        "src/preprocess/kinematics.cc",
        "src/viewer/viewer_slam_interface.cc"
    )

    -- ----------------------------------------------------------------
    -- proto 代码
    -- ----------------------------------------------------------------
    -- protobuf-cpp 必须 public：本 target 是静态库，下游（可执行文件）链接时
    -- 需要 protobuf 运行时才能解析 .pb.cc 产生的符号。
    -- 这里**故意不写 add_packages("protoc")**（原因见 requires 区注释）：
    -- 内置 protobuf.cpp rule 找 protoc 的顺序是
    --   target:data("protobuf.protoc") → find_tool("protoc")   （proto.lua:34-38）
    -- 所以把 xrepo 的 protobuf-cpp 自带 protoc 钉进 target data 即可完全绕开
    -- PATH 猜测。target 的 on_load 先于 rule 的 after_load 执行
    -- （core/project/target.lua:130 vs :160），时序上安全。
    add_packages("protobuf-cpp", {public = true})
    on_load(function (target)
        local pkg = target:pkg("protobuf-cpp")
        if not pkg then
            return
        end
        local protoc = path.join(pkg:installdir(), "bin",
                                 is_plat("windows") and "protoc.exe" or "protoc")
        if os.isfile(protoc) then
            target:data_set("protobuf.protoc", protoc)
        else
            -- 兜底：让 rule 走 find_tool（可能抓到系统 protoc，需自行确认版本）
            wprint("protobuf-cpp 未提供 protoc（%s），将回退到 PATH 查找", protoc)
        end
    end)

    if has_config("proto_autogen") then
        -- 从 .proto 生成到 build 目录并自动加入编译；
        -- 生成物的 include 路径会 public 传播给下游。
        -- 内置 rule 有两处路径约定必须同时满足（踩过坑，别改回默认值）：
        --   1) proto_rootdir 会被拼成 --cpp_out（rules/protobuf/proto.lua:115），
        --      而 xmake 期望的 .pb.cc 路径来自「源文件目录」并做 ..→__ 消毒
        --      （core/project/target.lua:1684）。两者不一致就会 C1083 找不到 .pb.cc。
        --   2) -I 默认取 .proto 文件自己的目录（proto.lua:139），包路径式 import
        --      （import "std_msgs/msg/Header.proto"）必然解析失败，必须显式追加包根。
        -- protoc 要求 -I 是输入路径的精确字符串前缀且不做绝对/相对等价判断，
        -- 而 xmake 渲染的输入路径是相对项目目录的形式，所以 -I 用相对路径。
        add_rules("protobuf.cpp")
        add_files(path.join(PROTO_SRC_DIR, "**.proto"), {
            proto_rootdir = PROTO_ROOT_FOR_RULE,
            proto_flags = {"-I" .. PROTO_SRC_REL},
            -- 生成目录作为 include 路径传播给下游 target
            proto_public = true
        })
    else
        -- 回退：直接编译仓库里的预生成代码。
        -- 注意历史坑：预生成代码由更新的 protoc 产出，其 gencode 带
        -- google/protobuf/runtime_version.h 硬校验，与本机 protobuf runtime
        -- 不匹配时会编译失败。此时应改用 proto_autogen。
        add_files(path.join(PROTO_PREBUILT_DIR, "**.pb.cc"))
        add_includedirs(PROTO_PREBUILT_DIR, {public = true})
    end

    -- ----------------------------------------------------------------
    -- 第三方头文件（header-only）
    -- ----------------------------------------------------------------
    if has_config("small_gicp_header_only") then
        -- 默认：small_gicp 仅用头文件（与 CMake 的 SMALL_GICP_ONLY_HEADER=ON 一致）
        add_includedirs(path.join(THIRDPARTY, "smallgicp"), {public = true})
    else
        -- 非 header-only 模式：编译 small_gicp 的两个 .cpp 为独立静态库
        -- （target 定义见文件末尾，那里不能在另一个 target 作用域内嵌套定义）
        add_deps("small_gicp")
    end
    add_includedirs(
        path.join(THIRDPARTY, "nanoflann/include"),
        -- 同 kiss_matcher：不加 vendored thirdparty/flann（死路径 + 版本不同源），
        -- flann 头文件由 add_packages("pcl") 传递带进来。
        path.join(THIRDPARTY, "xenium"),
        {public = true}
    )

    -- ----------------------------------------------------------------
    -- 外部依赖
    -- ----------------------------------------------------------------
    -- 必须 {public = true}。原 CMakeLists.txt:94 用的是全局
    --   include_directories(src ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS}
    --                       ${yaml-cpp_INCLUDE_DIRS} ${Glog_INCLUDE_DIRS}
    --                       ${Ceres_INCLUDE_DIRS} ...)
    -- 即「所有 target 共享」。xmake 是 target 作用域的，非 public 的包只在本
    -- target 内可见，add_deps 不会往下游传播 → 可执行文件单独编译 src/main.cc
    -- （其中 #include <glog/logging.h> / <pcl/console/print.h>）会报
    --   fatal error C1083: 无法打开包括文件: "glog/logging.h"
    -- 头文件目录也一并公开，对齐 CMake 的 include_directories(src)，
    -- 让下游按 "common/xxx.hpp" 这种以 src 为根的写法也能解析。
    add_includedirs("src", {public = true})
    add_packages("eigen", "yaml-cpp", "glog", "ceres-solver", "tbb", "lz4",
                 {public = true})
    -- PCL 只 include 不链接是**不够**的：
    -- xmake-repo 的 pcl 配方没有 add_links，装出来的 manifest.txt 里也**没有
    -- links 字段**（只有 includedirs = "include/pcl-1.15"）。也就是说
    -- add_packages("pcl") 只解决头文件，pcl_common/pcl_io/... 这些库得自己写。
    -- 原 CMakeLists.txt:171-173 链的是 PCL_COMMON/IO/FILTERS_LIBRARIES，
    -- 这三个变量各自展开时都带上自己的模块传递依赖，所以静态库全量是：
    --   filters → search → kdtree → octree → common
    --   io      → io_ply + 上面那一串
    -- （库名不带 lib 前缀：Windows 上是 pcl_common.lib，Linux 上是 libpcl_common.so，
    --   所以 add_links 里两种平台写法一致。）
    add_packages("pcl", {public = true})
    add_links("pcl_io_ply", "pcl_io", "pcl_filters", "pcl_search",
              "pcl_kdtree", "pcl_octree", "pcl_common")
    -- Boost 单独处理，原因见下方 links 覆盖说明。
    add_packages("boost", {public = true,
        -- ⚠️ 必须显式覆盖 links。
        -- xmake-repo 的 boost 配方在 cmake 路径下会**给每个启用的库**加一条
        -- links（packages/b/boost/cmake/install.lua:18-35 的 _add_links），
        -- 其中两类库在 Boost 的 CMake 里是 INTERFACE 库、**不产出 .lib**：
        --   * asio（本项目为拿头文件显式开了 asio = true）
        --   * system（自 Boost 1.69 起 header-only；thread/filesystem/chrono
        --     都会把它连带打开，无法靠 config 关掉）
        -- 本地实测该变体的 lib/ 目录：只有
        --   libboost_{atomic,chrono,container,date_time,filesystem,graph,
        --             iostreams,random,serialization,thread,wserialization}.lib
        -- 没有 libboost_asio.lib / libboost_system.lib。
        -- 若原样使用，链接期会 LNK1181 cannot open input file 'libboost_asio.lib'。
        -- add_packages 的第二参数在这里是**替换**语义而非追加
        -- （core/project/target.lua:374-379：存在同名 config 时直接取该值），
        -- 所以这里列举的就是最终链接的全部 Boost 库。
        links = BOOST_PACKAGE_LINKS})
    add_deps("kiss_matcher")

    if has_config("openmp") then
        add_packages("openmp")
    end

    -- ----------------------------------------------------------------
    -- ROOT_DIR：结果保存根目录（trajectory_saver.hpp / pcd_saver.hpp 使用）
    -- 转成正斜杠，避免 Windows 反斜杠在 C 字符串里被当转义符。
    -- ----------------------------------------------------------------
    add_defines('ROOT_DIR="' .. path.unix(os.projectdir()) .. '/"',
                {public = true})

    -- ----------------------------------------------------------------
    -- 平台差异
    -- ----------------------------------------------------------------
    if is_plat("windows") then
        add_defines("WIN32_LEAN_AND_MEAN", "NOMINMAX", "_WIN32_WINNT=0x0601",
                    {public = true})
        -- MSVC 下 M_PI 等常量需显式开启；public 让可执行文件 target 也拿到。
        -- ⚠️ 但 vendored 第三方 target（robin / kiss_matcher / small_gicp）**不在**
        -- 这条传播链上，各自单独加了同名宏，改这里别忘同步。
        add_defines("_USE_MATH_DEFINES", {public = true})
        add_syslinks("ws2_32", "mswsock")
        add_cxflags("/bigobj", {force = true})
        add_cxflags("/wd4267", "/wd4244", "/wd4996", "/wd4305", {force = true})
    else
        -- PCL / Ceres 在 GCC 下会带较多告警
        add_cxflags("-Wno-unused-parameter", "-Wno-deprecated-declarations",
                    {force = true})
    end

    if is_plat("macosx") then
        -- macOS 上 clang 走 -Xpreprocessor -fopenmp，且 openmp 包会自动
        -- 把 libomp 加为依赖（解决 keg-only 找不到 libomp 的问题）。
        -- 若确实不需要 OpenMP 可 xmake f --openmp=n 关闭。
        add_defines("_GLIBCXX_USE_CXX11_ABI=1")
    end

    add_defines("IRIDESCENCE_VIEWER=" .. (has_config("viewer") and "1" or "0"),
                {public = true})

-- ============================================================================
-- 可执行文件
-- ============================================================================

target("standalone_odometry")
    set_kind("binary")
    add_files("src/main.cc")
    add_deps("standalone_odometry_lib")
    if is_plat("linux") then
        -- xrepo 的 ceres-solver 配方未将 LAPACK/BLAS 纳入 xmake 依赖链
        -- (add_deps 仅 cmake/eigen/glog)，但 cmake 配置时 find_package(LAPACK)
        -- 命中系统 liblapack-dev 后 libceres.a 会引用 dpotrf_/dpotrs_/dgeqrf_
        -- 等 Fortran 符号。链接 standalone_odometry 时若不在命令行补 LAPACK/BLAS
        -- 即报 undefined reference。WSL/Ubuntu 已装 liblapack-dev/libblas-dev，
        -- 直接链系统库即可（Windows 走 vcpkg 自带 lapack，无需此项）。
        add_syslinks("lapack", "blas")
    end
    -- `xmake run` 的默认工作目录是目标输出目录（build/<plat>/<arch>/<mode>），
    -- 而本程序用相对路径读 config/*.yaml。若不固定工作目录，`xmake run` 会因
    -- 找不到 config/config_lio.yaml 而以 0xC0000409（fail-fast）退出。
    -- 固定到工程根目录，使 `xmake run` 等价于在根目录手动执行该 exe。
    set_rundir(os.projectdir())
    if is_plat("windows") then
        add_cxflags("/bigobj", {force = true})
    end

-- ============================================================================
-- 可选：Iridescence viewer
-- ============================================================================
-- 原 CMake 通过 cmake/iridescence.cmake 引入，依赖 GLFW/OpenGL/ImGui，
-- 平台上差异较大且默认关闭，这里保留开关但不自动引入图形依赖。
if has_config("viewer") then
    target("iridescence_viewer")
        set_kind("static")
        add_files(path.join(THIRDPARTY, "iridescence/**/*.cpp"))
        add_includedirs(path.join(THIRDPARTY, "iridescence"), {public = true})
        if not is_plat("windows") then add_cxflags("-fPIC") end
    add_deps("standalone_odometry_lib")
end
