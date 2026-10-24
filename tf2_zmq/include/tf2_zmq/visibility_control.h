#ifndef TF2_ZMQ__VISIBILITY_CONTROL_H_
#define TF2_ZMQ__VISIBILITY_CONTROL_H_

// 静态库构建时不能使用任何 __declspec：
//   - 走 dllimport 会让链接期去找 DLL 导入库 → LNK2019 unresolved external
//   - 走 dllexport 对静态库无意义，却会给使用者带来多余的导入语义
// 因此新增 TF2_ZMQ_STATIC 分支，由构建系统在静态库模式下定义。
#ifdef TF2_ZMQ_STATIC
  #define TF2_ZMQ_EXPORT
  #define TF2_ZMQ_IMPORT
  #define TF2_ZMQ_PUBLIC
  #define TF2_ZMQ_PUBLIC_TYPE
  #define TF2_ZMQ_LOCAL
#elif defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define TF2_ZMQ_EXPORT __attribute__ ((dllexport))
    #define TF2_ZMQ_IMPORT __attribute__ ((dllimport))
  #else
    // 2026-10-24：导出改由 xmake 规则 utils.symbols.export_all 生成的 .def 负责
    // （扫 .obj 自动导出，含 C++ 类）。这里若再写 dllexport，同一符号会被
    // dllexport 与 .def 各导出一次 → 链接期刷屏 LNK4197。
    // IMPORT 必须保留：MSVC 对数据符号（vtable / RTTI / 静态成员）只在声明了
    // dllimport 时才去取导入地址表里的 __imp_ 版本，否则 LNK2001。
    #define TF2_ZMQ_EXPORT
    #define TF2_ZMQ_IMPORT __declspec(dllimport)
  #endif
  #ifdef TF2_ZMQ_BUILDING_DLL
    #define TF2_ZMQ_PUBLIC TF2_ZMQ_EXPORT
  #else
    #define TF2_ZMQ_PUBLIC TF2_ZMQ_IMPORT
  #endif
  #define TF2_ZMQ_PUBLIC_TYPE TF2_ZMQ_PUBLIC
  #define TF2_ZMQ_LOCAL
#else
  #define TF2_ZMQ_EXPORT __attribute__ ((visibility("default")))
  #define TF2_ZMQ_IMPORT
  #if __GNUC__ >= 4
    #define TF2_ZMQ_PUBLIC __attribute__ ((visibility("default")))
    #define TF2_ZMQ_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define TF2_ZMQ_PUBLIC
    #define TF2_ZMQ_LOCAL
  #endif
  #define TF2_ZMQ_PUBLIC_TYPE
#endif

#endif  // TF2_ZMQ__VISIBILITY_CONTROL_H_
