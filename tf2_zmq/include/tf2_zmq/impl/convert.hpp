#ifndef TF2_ZMQ__IMPL__CONVERT_HPP_
#define TF2_ZMQ__IMPL__CONVERT_HPP_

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
