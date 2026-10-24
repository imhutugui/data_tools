// datatools_cpp — 跨平台符号导出宏。
//
// 背景：Windows 与 ELF/Mach-O 的符号可见性默认值相反。
//   - Linux/macOS：默认全部符号可见，静态库/共享库都能正常链接；
//   - Windows：DLL 默认**不导出**任何符号，必须显式 __declspec(dllexport)，
//     消费方则需 __declspec(dllimport)，否则链接期报 unresolved external symbol。
// 因此只要将来要在 Windows 上以 DLL 形式交付，公开 API 就必须带导出宏。
//
// 由构建系统定义以下宏之一（xmake.lua 已自动处理，见 add_defines）：
//   DATATOOLS_CPP_STATIC  — 构建静态库时定义（--shared=n），宏展开为空
//   DATATOOLS_CPP_EXPORTS — 构建共享库时仅对库自身定义 → **同样展开为空**
//   两者都不定义         — 消费方 → **同样展开为空**（不再 dllimport）
//
// ⚠️ 2026-10-24：改成动态库后，Windows 三态里**只有静态库那一支有内容**，
//    另外两支都是空的。这是本项目最容易看错的一处，理由逐条列在下面：
//
// 1) 为什么"构建 DLL"这一支不能写 dllexport：
//    导出改由 xmake 规则 `utils.symbols.export_all`（export_classes = true）
//    负责 —— 它在链接前扫本库全部 .obj，自动生成 export_all.def，链接器据此
//    产出 .dll + 导入库。源码里再写 dllexport，同一符号会被 dllexport 与
//    .def 各导出一次 → 链接器刷屏 LNK4197（export specified multiple times）。
//
// 2) 为什么"消费方"这一支也不能写 dllimport：
//    dllimport 是**整个类**生效的，连隐式/内联的构造函数与析构函数都会被要求
//    从导入地址表取（`__imp_??0Class@@QEAA@XZ`）。而这些符号是编译器按需在
//    用到它的那个 TU 里现场生成的 COMDAT —— 库内部从没实例化过这个类的话，
//    DLL 里根本没有这一项，.def 自然也导出不了，消费方就 LNK2019。
//    实测踩到的第一个就是 ConverterRegistry（只有消费方构造它）。
//    去掉 dllimport 后，内联/隐式成员由消费方自己生成，外联函数走导入库里的
//    跳转 thunk（`name`，非 `__imp_name`），两者都不需要声明。
//
// 3) 去掉 dllimport 的代价（**将来加代码时必读**）：
//    MSVC 的导入库只对**代码**符号生成 `name` thunk，数据符号（vtable
//    `??_7Foo@@6B@`、RTTI、类静态数据成员）只有 `__imp_name`，
//    不声明 dllimport 就是 LNK2001。本库当前的公开 API 恰好没有这类符号
//    （公开头文件里没有 virtual，也没有类级 static 数据成员，只有 json_lite
//    里两个函数内 static 局部量，不参与导出）—— 所以现在是安全的。
//    将来若给公开类加虚函数或类级静态数据成员，必须把那一支改回 dllimport，
//    并**同时**在库的某个 .cpp 里显式实例化（否则又会回到问题 2）。
//
// 非 Windows（ELF / Mach-O）：共享库默认全可见（xmake 的 mode.release 只对
// 非 shared target 加 -fvisibility=hidden），DATATOOLS_CPP_API 只是语义标记。
//
// 注意：本头文件不定义 WIN32_LEAN_AND_MEAN / NOMINMAX 等全局防御宏，
// 那些必须由编译器命令行在所有 include 之前定义（xmake 的 add_defines 已覆盖）。

#ifndef DATATOOLS_CPP_EXPORT_HPP
#define DATATOOLS_CPP_EXPORT_HPP

#if defined(_WIN32) || defined(__CYGWIN__)
// ---------- Windows ----------
#  if defined(DATATOOLS_CPP_STATIC)
#    define DATATOOLS_CPP_API
#  elif defined(DATATOOLS_CPP_EXPORTS)
// 构建 DLL 本身：不写 dllexport —— 导出交给 utils.symbols.export_all 生成的
// .def 文件（写上去会与 .def 重复导出 → LNK4197）。
#    define DATATOOLS_CPP_API
#  else
// 消费方：不写 dllimport —— 内联/隐式成员由本 TU 现场生成，外联函数走导入库
// 的跳转 thunk。写上反而会让"库内部从未实例化过的类"LNK2019。
// 代价与触发条件见文件头第 3 条（加虚函数 / 类级静态成员时必须回来改）。
#    define DATATOOLS_CPP_API
#  endif
#elif defined(__GNUC__) || defined(__clang__)
// ---------- Linux / macOS ----------
#  if defined(DATATOOLS_CPP_STATIC)
#    define DATATOOLS_CPP_API
#  else
// 配合 -fvisibility=hidden（xmake shared 库默认开启）显式导出公开 API。
#    define DATATOOLS_CPP_API __attribute__((visibility("default")))
#  endif
#else
// ---------- 其他平台：不做处理 ----------
#  define DATATOOLS_CPP_API
#endif

#endif  // DATATOOLS_CPP_EXPORT_HPP
