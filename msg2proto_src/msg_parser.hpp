// Standalone .msg/.srv/.action -> .proto converter.
//
// Parses ROS 2 interface definition files without depending on the ROS
// ecosystem.

#pragma once

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace msg2proto {

class ParseError : public std::runtime_error
{
public:
  explicit ParseError(const std::string& message)
  : std::runtime_error(message) {}
};

struct Field
{
  std::string name;
  // Protobuf type as written to the .proto file, e.g. "double",
  // "repeated int32" or "std_msgs.msg.pb.Header".
  std::string proto_type;
  // Comment text (lines joined with '\n') with the unit annotation removed.
  std::string comment;
  std::optional<std::string> unit;
};

struct Message
{
  std::string name;
  std::string comment;
  std::vector<Field> fields;
};

struct Rpc
{
  std::string name;
  std::string request;
  std::string response;
};

// One generated .proto file. A plain message yields one message, a service two
// messages and one rpc, an action eight messages and two rpcs.
struct ProtoFile
{
  std::string package;
  std::string subdir;  // "msg", "srv" or "action"
  std::vector<Message> messages;
  // Sorted, de-duplicated and without the import of the file itself.
  std::vector<std::string> imports;
  bool cc_generic_services = false;
  std::string service_name;
  std::vector<Rpc> rpcs;
};

// Parses `path` (owned by the ROS package `package`) and converts it to the
// protobuf file model. Throws ParseError on malformed input.
ProtoFile parse_interface_file(const std::string& path, const std::string& package);

}  // namespace msg2proto
