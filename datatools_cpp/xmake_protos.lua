-- 被 slam_common 无条件 includes()：所有构建都要有 proto 生成码（ADR-012）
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
