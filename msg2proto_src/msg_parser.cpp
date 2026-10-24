// Standalone .msg/.srv/.action -> .proto converter.
//
// The parsing rules mirror the ones used by ROS 2's rosidl_adapter and
// rosidl_parser (which the original rosidl_adapter_proto generator relied on) so
// that the generated .proto files are interchangeable with the ones produced
// inside a ROS build:
//
//   * a comment block at the top of a message section (up to the first blank
//     line) is the message comment,
//   * unindented comment blocks belong to the declaration that follows them,
//   * a comment on the declaration line and indented comment lines following it
//     belong to that declaration as well,
//   * a single "[unit]" annotation in a comment is extracted and rendered at
//     the end of the protobuf field,
//   * service request/response and action goal/result/feedback messages are
//     synthesized by rosidl_parser without structure annotations, therefore
//     their message comments are not part of the protobuf output.

#include "msg_parser.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace msg2proto {
namespace {

constexpr std::size_t kNpos = std::string::npos;

bool is_hspace(char character)
{
  return character == ' ' || character == '\t';
}

std::string trim(const std::string& value)
{
  std::size_t begin = 0;
  while (begin < value.size() && std::isspace(static_cast<unsigned char>(value[begin]))) {
    ++begin;
  }
  std::size_t end = value.size();
  while (end > begin && std::isspace(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  return value.substr(begin, end - begin);
}

std::string read_file(const std::string& path)
{
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw ParseError(path + ": could not open file");
  }
  return std::string(
    (std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
}

std::vector<std::string> split_lines(const std::string& text)
{
  std::vector<std::string> lines;
  std::string line;
  for (char character : text) {
    if (character == '\n') {
      lines.push_back(line);
      line.clear();
    } else {
      line.push_back(character);
    }
  }
  if (!line.empty()) {
    lines.push_back(line);
  }
  return lines;
}

struct CommentLine
{
  bool is_comment = false;
  bool indented = false;
  std::string text;
};

CommentLine classify_comment(const std::string& raw)
{
  CommentLine result;
  std::size_t index = 0;
  while (index < raw.size() && is_hspace(raw[index])) {
    ++index;
  }
  if (index >= raw.size() || raw[index] != '#') {
    return result;
  }
  result.is_comment = true;
  result.indented = index > 0;
  // Skip the leading '#' characters and at most one following space, then
  // drop trailing whitespace.
  while (index < raw.size() && raw[index] == '#') {
    ++index;
  }
  if (index < raw.size() && raw[index] == ' ') {
    ++index;
  }
  std::size_t end = raw.size();
  while (end > index && std::isspace(static_cast<unsigned char>(raw[end - 1]))) {
    --end;
  }
  result.text = raw.substr(index, end - index);
  return result;
}

struct CommentInfo
{
  std::string text;
  std::optional<std::string> unit;
};

// Joins the stored comment lines, extracts a single "[unit]" annotation if it
// is present and strips leading/trailing empty lines.
CommentInfo finalize_comment(std::vector<std::string> lines)
{
  while (!lines.empty() && lines.front().empty()) {
    lines.erase(lines.begin());
  }
  while (!lines.empty() && lines.back().empty()) {
    lines.pop_back();
  }

  CommentInfo info;
  if (lines.empty()) {
    return info;
  }

  std::string text;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    if (index != 0) {
      text.push_back('\n');
    }
    text += lines[index];
  }

  struct UnitMatch
  {
    std::size_t begin;
    std::size_t end;
    std::string unit;
  };

  // A unit is only recognized when the comment contains exactly one bracketed
  // expression that is not comma separated (e.g. "[0, 255]" is no unit).
  std::vector<UnitMatch> matches;
  for (std::size_t index = 0; index < text.size(); ++index) {
    if (text[index] != '[') {
      continue;
    }
    std::size_t end = index + 1;
    while (end < text.size() && text[end] != ']' && text[end] != '[' && text[end] != ',') {
      ++end;
    }
    if (end < text.size() && text[end] == ']' && end > index + 1) {
      matches.push_back(UnitMatch{index, end + 1, text.substr(index + 1, end - index - 1)});
      index = end;
    }
  }

  if (matches.size() != 1) {
    info.text = text;
    return info;
  }

  info.unit = matches.front().unit;
  const std::size_t bracket_begin = matches.front().begin;
  const std::size_t bracket_end = matches.front().end;
  std::size_t line_begin = text.rfind('\n', bracket_begin);
  const std::size_t line_index =
    static_cast<std::size_t>(std::count(text.begin(), text.begin() + bracket_begin, '\n'));
  line_begin = (line_begin == kNpos) ? 0 : line_begin + 1;
  const std::size_t line_end = std::min(text.find('\n', bracket_end), text.size());

  // rosidl_adapter keeps the annotation as regular comment text when it spans
  // a line break or when it occupies a whole line other than the first one.
  const bool spans_lines = text.find('\n', bracket_begin) < bracket_end;
  const bool starts_line = text.find_first_not_of(" \t", line_begin) == bracket_begin;
  const bool ends_line = text.find_first_not_of(" \t", bracket_end) >= line_end;
  if (spans_lines || (starts_line && ends_line && line_index > 0)) {
    info.text = text;
    return info;
  }

  // Remove the bracketed expression together with the whitespace in front of
  // it. If the annotation starts the line, drop one following space instead.
  std::size_t erase_begin = bracket_begin;
  while (erase_begin > line_begin && is_hspace(text[erase_begin - 1])) {
    --erase_begin;
  }
  std::size_t erase_end = bracket_end;
  if (erase_begin == line_begin && erase_end < text.size() && text[erase_end] == ' ') {
    ++erase_end;
  }
  text.erase(erase_begin, erase_end - erase_begin);
  info.text = text;
  return info;
}

bool is_identifier(const std::string& name)
{
  if (name.empty()) {
    return false;
  }
  const unsigned char first = static_cast<unsigned char>(name.front());
  if (!(std::isalpha(first) || first == '_')) {
    return false;
  }
  for (char character : name) {
    const unsigned char value = static_cast<unsigned char>(character);
    if (!(std::isalnum(value) || value == '_')) {
      return false;
    }
  }
  return true;
}

bool valid_field_name(const std::string& name)
{
  if (name.empty() || name.front() < 'a' || name.front() > 'z') {
    return false;
  }
  for (char character : name) {
    if (!((character >= 'a' && character <= 'z') ||
          (character >= '0' && character <= '9') || character == '_'))
    {
      return false;
    }
  }
  return name.back() != '_' && name.find("__") == kNpos;
}

bool valid_constant_name(const std::string& name)
{
  if (name.empty() || name.front() < 'A' || name.front() > 'Z') {
    return false;
  }
  for (char character : name) {
    if (!((character >= 'A' && character <= 'Z') ||
          (character >= '0' && character <= '9') || character == '_'))
    {
      return false;
    }
  }
  return name.back() != '_' && name.find("__") == kNpos;
}

bool positive_integer(const std::string& value)
{
  if (value.empty()) {
    return false;
  }
  for (char character : value) {
    if (character < '0' || character > '9') {
      return false;
    }
  }
  return value.find_first_not_of('0') != kNpos;
}

struct ProtoType
{
  std::string proto_type;
  std::string import_path;
};

ProtoType resolve_type(
  const std::string& type_token, const std::string& package, const std::string& where)
{
  std::string token = type_token;
  bool is_array = false;

  const std::size_t bracket = token.find('[');
  if (bracket != kNpos) {
    const std::size_t closing = token.find(']');
    if (closing == kNpos || closing != token.size() - 1) {
      throw ParseError(where + "invalid array type '" + type_token + "'");
    }
    const std::string bound = token.substr(bracket + 1, closing - bracket - 1);
    if (bound.find_first_of("[]") != kNpos) {
      throw ParseError(where + "invalid array type '" + type_token + "'");
    }
    if (!bound.empty()) {
      std::string digits = bound;
      if (digits.rfind("<=", 0) == 0) {
        digits = digits.substr(2);
      }
      if (!positive_integer(digits)) {
        throw ParseError(where + "invalid array bound '" + bound + "'");
      }
    }
    token = token.substr(0, bracket);
    is_array = true;
  }

  const std::size_t string_bound = token.find("<=");
  if (string_bound != kNpos) {
    const std::string base = token.substr(0, string_bound);
    if (base != "string" && base != "wstring") {
      throw ParseError(where + "bound annotation is only supported for string types");
    }
    if (!positive_integer(token.substr(string_bound + 2))) {
      throw ParseError(where + "invalid string bound in '" + type_token + "'");
    }
    token = base;
  }

  static const std::set<std::string> kPrimitives = {
    "bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16",
    "int32", "uint32", "int64", "uint64", "string", "wstring"};

  ProtoType result;
  std::string base_proto;
  bool byte_like = false;

  if (kPrimitives.count(token) != 0) {
    if (token == "bool") {
      base_proto = "bool";
    } else if (token == "byte" || token == "char" || token == "uint8") {
      base_proto = "uint32";
      byte_like = true;
    } else if (token == "int8") {
      base_proto = "int32";
      byte_like = true;
    } else if (token == "float32") {
      base_proto = "float";
    } else if (token == "float64") {
      base_proto = "double";
    } else if (token == "int16") {
      base_proto = "int32";
    } else if (token == "uint16") {
      base_proto = "uint32";
    } else if (token == "int32") {
      base_proto = "sfixed32";
    } else if (token == "uint32") {
      base_proto = "fixed32";
    } else if (token == "int64") {
      base_proto = "sfixed64";
    } else if (token == "uint64") {
      base_proto = "fixed64";
    } else if (token == "string") {
      base_proto = "string";
    } else {  // wstring
      base_proto = "bytes";
    }
  } else {
    std::string type_package = package;
    std::string type_name = token;
    const std::size_t slash = token.find('/');
    if (slash != kNpos) {
      if (token.find('/', slash + 1) != kNpos) {
        throw ParseError(
                where + "nested type '" + token + "' must be written as <package>/<Type>");
      }
      type_package = token.substr(0, slash);
      type_name = token.substr(slash + 1);
      if (!is_identifier(type_package)) {
        throw ParseError(where + "invalid package name '" + type_package + "'");
      }
    }
    if (!is_identifier(type_name)) {
      throw ParseError(where + "invalid type name '" + type_name + "'");
    }
    base_proto = type_package + ".msg.pb." + type_name;
    result.import_path = type_package + "/msg/" + type_name + ".proto";
  }

  if (is_array) {
    result.proto_type = byte_like ? "bytes" : ("repeated " + base_proto);
  } else {
    result.proto_type = base_proto;
  }
  return result;
}

// Parses one message body (a whole .msg file or one section of a .srv/.action
// file). `line_offset` is the number of lines preceding `content` in the
// original file and is only used for error locations.
Message parse_message_text(
  const std::string& path, const std::string& package, const std::string& name,
  const std::string& content, std::size_t line_offset, bool keep_message_comment,
  std::set<std::string>& imports)
{
  Message message;
  message.name = name;
  if (message.name.empty()) {
    throw ParseError(path + ": file name does not contain an interface name");
  }

  const std::vector<std::string> lines = split_lines(content);
  std::vector<std::string> header_lines;
  std::vector<std::string> pending_lines;
  std::vector<std::vector<std::string>> field_comments;

  bool in_header = true;
  std::size_t last_field = kNpos;

  auto finish_header = [&]() {
      if (!in_header) {
        return;
      }
      message.comment = finalize_comment(std::move(header_lines)).text;
      header_lines.clear();
      in_header = false;
    };

  for (std::size_t index = 0; index < lines.size(); ++index) {
    const std::string& raw = lines[index];
    const std::string where =
      path + ":" + std::to_string(line_offset + index + 1) + ": ";

    const CommentLine comment = classify_comment(raw);
    if (comment.is_comment) {
      if (comment.indented) {
        if (last_field != kNpos) {
          field_comments[last_field].push_back(comment.text);
        }
      } else if (in_header) {
        header_lines.push_back(comment.text);
      } else {
        pending_lines.push_back(comment.text);
      }
      continue;
    }

    if (trim(raw).empty()) {
      finish_header();
      continue;
    }

    finish_header();

    std::string declaration = raw;
    std::optional<std::string> inline_comment;
    const std::size_t hash = raw.find('#');
    if (hash != kNpos) {
      declaration = raw.substr(0, hash);
      const CommentLine trailing = classify_comment(raw.substr(hash));
      if (!trailing.text.empty()) {
        inline_comment = trailing.text;
      }
    }
    declaration = trim(declaration);
    if (declaration.empty()) {
      continue;
    }

    std::size_t cursor = 0;
    while (cursor < declaration.size() && !is_hspace(declaration[cursor])) {
      ++cursor;
    }
    if (cursor >= declaration.size()) {
      throw ParseError(where + "expected a field or constant declaration");
    }
    const std::string type_token = declaration.substr(0, cursor);
    while (cursor < declaration.size() && is_hspace(declaration[cursor])) {
      ++cursor;
    }
    const std::size_t name_begin = cursor;
    while (cursor < declaration.size() && !is_hspace(declaration[cursor]) &&
      declaration[cursor] != '=')
    {
      ++cursor;
    }
    if (cursor == name_begin) {
      throw ParseError(where + "expected a name in '" + declaration + "'");
    }
    const std::string field_name = declaration.substr(name_begin, cursor - name_begin);
    const std::string rest = trim(declaration.substr(cursor));
    const bool is_constant = !rest.empty() && rest.front() == '=';

    if (is_constant) {
      if (!valid_constant_name(field_name)) {
        throw ParseError(where + "'" + field_name + "' is an invalid constant name");
      }
      pending_lines.clear();
      last_field = kNpos;
      continue;
    }

    if (!valid_field_name(field_name)) {
      throw ParseError(where + "'" + field_name + "' is an invalid field name");
    }

    Field field;
    field.name = field_name;
    const ProtoType type = resolve_type(type_token, package, where);
    field.proto_type = type.proto_type;
    if (!type.import_path.empty()) {
      imports.insert(type.import_path);
    }

    message.fields.push_back(std::move(field));
    field_comments.push_back(std::move(pending_lines));
    pending_lines.clear();
    if (inline_comment) {
      field_comments.back().push_back(*inline_comment);
    }
    last_field = message.fields.size() - 1;
  }

  finish_header();

  for (std::size_t index = 0; index < message.fields.size(); ++index) {
    CommentInfo info = finalize_comment(std::move(field_comments[index]));
    message.fields[index].comment = std::move(info.text);
    message.fields[index].unit = std::move(info.unit);
  }

  if (!keep_message_comment) {
    // rosidl_parser synthesizes service/action messages without the structure
    // level annotations of the IDL structs.
    message.comment.clear();
  }

  if (message.fields.empty()) {
    // rosidl_adapter inserts a dummy member so that the generated IDL struct is
    // valid; protobuf requires the same.
    Field placeholder;
    placeholder.name = "structure_needs_at_least_one_member";
    placeholder.proto_type = "uint32";
    message.fields.push_back(std::move(placeholder));
  }

  return message;
}

struct Section
{
  std::string text;
  std::size_t line_offset = 0;
};

// Splits a .srv/.action file at lines containing exactly "---".
std::vector<Section> split_sections(const std::string& content)
{
  std::vector<Section> sections;
  std::vector<std::string> lines;
  std::size_t line_number = 0;
  std::size_t section_offset = 0;

  auto finish_section = [&]() {
      std::string text;
      for (std::size_t index = 0; index < lines.size(); ++index) {
        if (index != 0) {
          text.push_back('\n');
        }
        text += lines[index];
      }
      sections.push_back(Section{std::move(text), section_offset});
      lines.clear();
    };

  for (const std::string& raw : split_lines(content)) {
    ++line_number;
    std::string line = raw;
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line == "---") {
      finish_section();
      section_offset = line_number;
      continue;
    }
    lines.push_back(raw);
  }
  finish_section();
  return sections;
}

Message make_message(const std::string& name)
{
  Message message;
  message.name = name;
  return message;
}

void add_field(Message& message, const std::string& name, const std::string& proto_type)
{
  Field field;
  field.name = name;
  field.proto_type = proto_type;
  message.fields.push_back(std::move(field));
}

}  // namespace

ProtoFile parse_interface_file(const std::string& path, const std::string& package)
{
  const std::filesystem::path file(path);
  const std::string extension = file.extension().string();
  const std::string name = file.stem().string();
  const std::string content = read_file(path);
  std::set<std::string> imports;

  ProtoFile result;
  result.package = package;

  if (extension == ".msg") {
    result.subdir = "msg";
    result.messages.push_back(
      parse_message_text(path, package, name, content, 0, true, imports));
  } else if (extension == ".srv") {
    result.subdir = "srv";
    const std::vector<Section> sections = split_sections(content);
    if (sections.size() != 2) {
      throw ParseError(
              path + ": could not find unique separator '---' between request and response");
    }
    result.messages.push_back(
      parse_message_text(
        path, package, name + "_Request", sections[0].text, sections[0].line_offset, false,
        imports));
    result.messages.push_back(
      parse_message_text(
        path, package, name + "_Response", sections[1].text, sections[1].line_offset, false,
        imports));
    result.cc_generic_services = true;
    result.service_name = name;
    result.rpcs.push_back(Rpc{"Call", name + "_Request", name + "_Response"});
  } else if (extension == ".action") {
    result.subdir = "action";
    const std::vector<Section> sections = split_sections(content);
    if (sections.size() != 3) {
      throw ParseError(
              path + ": number of '---' separators nonconformant with action definition");
    }
    Message goal = parse_message_text(
      path, package, name + "_Goal", sections[0].text, sections[0].line_offset, false, imports);
    Message action_result = parse_message_text(
      path, package, name + "_Result", sections[1].text, sections[1].line_offset, false,
      imports);
    Message feedback = parse_message_text(
      path, package, name + "_Feedback", sections[2].text, sections[2].line_offset, false,
      imports);

    // These messages are synthesized by rosidl_parser when it turns the three
    // action structs into an Action; they have no counterparts in the .action
    // file or the generated IDL.
    imports.insert("unique_identifier_msgs/msg/UUID.proto");
    imports.insert("builtin_interfaces/msg/Time.proto");

    Message send_goal_request = make_message(name + "_SendGoal_Request");
    add_field(send_goal_request, "goal_id", "unique_identifier_msgs.msg.pb.UUID");
    add_field(send_goal_request, "goal", package + ".action.pb." + name + "_Goal");

    Message send_goal_response = make_message(name + "_SendGoal_Response");
    add_field(send_goal_response, "accepted", "bool");
    add_field(send_goal_response, "stamp", "builtin_interfaces.msg.pb.Time");

    Message get_result_request = make_message(name + "_GetResult_Request");
    add_field(get_result_request, "goal_id", "unique_identifier_msgs.msg.pb.UUID");

    Message get_result_response = make_message(name + "_GetResult_Response");
    // The status field is int8 in the synthesized message.
    add_field(get_result_response, "status", "int32");
    add_field(get_result_response, "result", package + ".action.pb." + name + "_Result");

    Message feedback_message = make_message(name + "_FeedbackMessage");
    add_field(feedback_message, "goal_id", "unique_identifier_msgs.msg.pb.UUID");
    add_field(feedback_message, "feedback", package + ".action.pb." + name + "_Feedback");

    result.messages.push_back(std::move(goal));
    result.messages.push_back(std::move(send_goal_request));
    result.messages.push_back(std::move(send_goal_response));
    result.messages.push_back(std::move(action_result));
    result.messages.push_back(std::move(get_result_request));
    result.messages.push_back(std::move(get_result_response));
    result.messages.push_back(std::move(feedback));
    result.messages.push_back(std::move(feedback_message));

    result.cc_generic_services = true;
    result.service_name = name;
    result.rpcs.push_back(
      Rpc{"SendGoal", name + "_SendGoal_Request", name + "_SendGoal_Response"});
    result.rpcs.push_back(
      Rpc{"GetResult", name + "_GetResult_Request", name + "_GetResult_Response"});
  } else {
    throw ParseError(
            path + ": unsupported file extension '" + extension +
            "' (expected .msg, .srv or .action)");
  }

  imports.erase(package + "/" + result.subdir + "/" + name + ".proto");
  result.imports.assign(imports.begin(), imports.end());
  return result;
}

}  // namespace msg2proto
