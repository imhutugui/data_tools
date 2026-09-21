// datatools_cpp — 跨平台符号导出宏。
//
// 背景：Windows 与 ELF/Mach-O 的符号可见性默认值相反。
//   - Linux/macOS：默认全部符号可见，静态库/共享库都能正常链接；
//   - Windows：DLL 默认**不导出**任何符号，必须显式 __declspec(dllexport)，
//     消费方则需 __declspec(dllimport)，否则链接期报 unresolved external symbol。
// 因此只要将来要在 Windows 上以 DLL 形式交付，公开 API 就必须带导出宏。
//
// 由构建系统定义以下宏之一（xmake.lua 已自动处理，见 add_defines）：
//   DATATOOLS_CPP_STATIC  — 构建静态库时定义（默认形态），宏展开为空
//   DATATOOLS_CPP_EXPORTS — 构建共享库时仅对库自身定义（dllexport）
//   两者都不定义         — 消费方包含共享库时（dllimport）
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
#    define DATATOOLS_CPP_API __declspec(dllexport)
#  else
#    define DATATOOLS_CPP_API __declspec(dllimport)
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
