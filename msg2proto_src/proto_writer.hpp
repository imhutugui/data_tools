// Standalone .msg/.srv/.action -> .proto converter.

#pragma once

#include <string>

#include "msg_parser.hpp"

namespace msg2proto {

// Renders the .proto file exactly like rosidl_adapter_proto's idl.proto.em,
// msg.proto.em, srv.proto.em and action.proto.em templates do.
// `interface_path` is only used in the provenance header.
std::string render_proto(const ProtoFile& file, const std::string& interface_path);

}  // namespace msg2proto
