#ifndef TF2_ZMQ__IMPL__CONVERT_HPP_
#define TF2_ZMQ__IMPL__CONVERT_HPP_

// GCC 两阶段名字查找（R9 §8 缺陷 B）：下面 Converter 成员模板里的
// toMsg / fromMsg 是非限定名，而实参类型（std::chrono 时长、protobuf 生成类）
// 的 ADL 关联命名空间里都没有这两个名字，所以必须在**定义点**能看到
// tf2_zmq 域的泛型声明。本文件被 convert.hpp 在其泛型声明**之前**包含，
// MSVC 把查找延迟到实例化期才补上（Windows 一直能编过的原因），
// GCC 则直接报 "'toMsg' was not declared in this scope"。
// 这里前置声明使本文件自包含、不依赖 include 顺序；与 convert.hpp 后面的
// 声明是同一实体的重复声明，兼容。
namespace tf2_zmq
{

template<typename A, typename B>
B toMsg(const A & a);

template<typename A, typename B>
void fromMsg(const A & a, B & b);

}  // namespace tf2_zmq

namespace tf2_zmq
{
namespace impl
{

/**
 * \brief Templated converter that dispatches to toMsg/fromMsg based on
 *        whether types A and B are "message" types.
 *
 * Since we don't have rosidl type traits, we default to:
 * - Both messages: copy assignment (must specialize if needed)
 * - A is message, B is not: fromMsg(A, B)
 * - A is not, B is message: B = toMsg(A)
 * - Neither is: fromMsg(toMsg(A), B)
 *
 * Users can specialize IS_MESSAGE for their custom types.
 */
template<bool IS_MESSAGE_A, bool IS_MESSAGE_B>
class Converter
{
public:
  template<typename A, typename B>
  static void convert(const A & a, B & b);
};

// A is message, B is not -> use fromMsg
template<>
template<typename A, typename B>
inline void Converter<true, false>::convert(const A & a, B & b)
{
  fromMsg(a, b);
}

// A is not message, B is -> use toMsg
template<>
template<typename A, typename B>
inline void Converter<false, true>::convert(const A & a, B & b)
{
  b = toMsg<A, B>(a);
}

// Neither is message -> convert via toMsg then fromMsg
template<>
template<typename A, typename B>
inline void Converter<false, false>::convert(const A & a, B & b)
{
  fromMsg(toMsg<A, B>(a), b);
}

// Both are messages -> use copy assignment (default behavior)
// Specialize if needed for specific types
template<>
template<typename A, typename B>
inline void Converter<true, true>::convert(const A & a, B & b)
{
  b = a;
}

}  // namespace impl
}  // namespace tf2_zmq

#endif  // TF2_ZMQ__IMPL__CONVERT_HPP_
