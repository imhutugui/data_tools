// Standalone .msg/.srv/.action -> .proto converter.
//
// Converts ROS 2 interface files into protobuf files without requiring a ROS
// installation. The generated files are byte-compatible with the ones produced
// by rosidl_adapter_proto (apart from the provenance header).

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "msg_parser.hpp"
#include "proto_writer.hpp"

namespace {

constexpr const char* kVersion = "1.0.0";

void print_usage(std::ostream& out)
{
  out
    << "Usage: msg2proto [options] <input>...\n"
    << "\n"
    << "Convert ROS 2 .msg, .srv and .action files to protobuf definitions. An\n"
    << "input is either an interface file or a directory that is searched\n"
    << "recursively for interface files, so several inputs and whole package\n"
    << "trees can be converted in one run. Every interface must reside in a\n"
    << "<package>/msg, <package>/srv or <package>/action directory; output is\n"
    << "written to <output-dir>/<package>/<subdir>/<Name>.proto.\n"
    << "\n"
    << "Options:\n"
    << "  -o, --output-dir <dir>   Directory the generated files are written to (required)\n"
    << "  -I, --include-dir <dir>  Search root for package relative inputs such as\n"
    << "                           <package>/srv/<Name>.srv (may be repeated)\n"
    << "  -h, --help               Show this help\n"
    << "  --version                Show the version\n";
}

struct Options
{
  std::string output_dir;
  std::vector<std::string> include_dirs;
  std::vector<std::string> inputs;
};

bool take_value(
  const std::vector<std::string>& arguments, std::size_t& index, const std::string& option,
  std::string& value)
{
  if (index + 1 >= arguments.size()) {
    std::cerr << "msg2proto: error: option '" << option << "' requires a value\n";
    return false;
  }
  value = arguments[++index];
  return true;
}

// Accepts both "--option value" and "--option=value".
bool parse_long_option(
  const std::string& argument, const std::string& option, std::string& inline_value,
  bool& has_inline_value)
{
  if (argument == option) {
    has_inline_value = false;
    return true;
  }
  if (argument.rfind(option + "=", 0) == 0) {
    inline_value = argument.substr(option.size() + 1);
    has_inline_value = true;
    return true;
  }
  return false;
}

std::optional<Options> parse_arguments(
  const std::vector<std::string>& arguments, bool& exit_requested, int& exit_code)
{
  Options options;
  for (std::size_t index = 0; index < arguments.size(); ++index) {
    const std::string& argument = arguments[index];
    if (argument == "-h" || argument == "--help") {
      print_usage(std::cout);
      exit_requested = true;
      exit_code = 0;
      return std::nullopt;
    }
    if (argument == "--version") {
      std::cout << "msg2proto " << kVersion << "\n";
      exit_requested = true;
      exit_code = 0;
      return std::nullopt;
    }

    std::string value;
    bool has_inline_value = false;
    if (argument == "-o" || parse_long_option(argument, "--output-dir", value, has_inline_value)) {
      if (has_inline_value) {
        options.output_dir = value;
      } else if (!take_value(arguments, index, argument, options.output_dir)) {
        return std::nullopt;
      }
      continue;
    }
    if (argument == "-I" || parse_long_option(argument, "--include-dir", value, has_inline_value)) {
      std::string include_dir;
      if (has_inline_value) {
        include_dir = value;
      } else if (!take_value(arguments, index, argument, include_dir)) {
        return std::nullopt;
      }
      options.include_dirs.push_back(include_dir);
      continue;
    }
    if (!argument.empty() && argument[0] == '-' && argument != "-") {
      std::cerr << "msg2proto: error: unknown option '" << argument << "'\n";
      return std::nullopt;
    }
    options.inputs.push_back(argument);
  }

  if (options.output_dir.empty()) {
    std::cerr << "msg2proto: error: no output directory given (use -o <dir>)\n";
    return std::nullopt;
  }
  if (options.inputs.empty()) {
    std::cerr << "msg2proto: error: no input files given\n";
    return std::nullopt;
  }
  return options;
}

std::optional<std::filesystem::path> resolve_input(
  const std::string& input, const std::vector<std::string>& include_dirs)
{
  std::error_code error;
  if (std::filesystem::exists(input, error)) {
    return std::filesystem::path(input);
  }
  for (const std::string& include_dir : include_dirs) {
    const std::filesystem::path candidate = std::filesystem::path(include_dir) / input;
    if (std::filesystem::exists(candidate, error)) {
      return candidate;
    }
  }
  return std::nullopt;
}

bool is_interface_file(const std::filesystem::path& file)
{
  const std::string extension = file.extension().string();
  return extension == ".msg" || extension == ".srv" || extension == ".action";
}

// Appends `path` to `files` when it is an interface file and searches it
// recursively when it is a directory. Explicitly named files are always kept
// so that the converter can report a precise error for unsupported extensions.
void collect_interface_files(
  const std::filesystem::path& path, std::vector<std::filesystem::path>& files)
{
  std::error_code error;
  if (!std::filesystem::is_directory(path, error)) {
    files.push_back(path);
    return;
  }

  std::vector<std::filesystem::path> discovered;
  std::filesystem::recursive_directory_iterator iterator(path, error);
  const std::filesystem::recursive_directory_iterator end;
  while (!error && iterator != end) {
    std::error_code entry_error;
    if (iterator->is_regular_file(entry_error) && is_interface_file(iterator->path())) {
      discovered.push_back(iterator->path());
    }
    iterator.increment(error);
  }
  if (error) {
    throw msg2proto::ParseError(
            path.string() + ": could not read directory: " + error.message());
  }
  if (discovered.empty()) {
    throw msg2proto::ParseError(
            path.string() + ": no .msg, .srv or .action files found");
  }
  std::sort(discovered.begin(), discovered.end());
  files.insert(files.end(), discovered.begin(), discovered.end());
}

// Reads the <name> element of a package.xml. This is plain text parsing, no ROS
// installation is involved; the directory name is only a fallback for trees
// without a package manifest.
std::optional<std::string> package_name_from_manifest(const std::filesystem::path& package_dir)
{
  std::ifstream stream(package_dir / "package.xml", std::ios::binary);
  if (!stream) {
    return std::nullopt;
  }
  const std::string content(
    (std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
  const std::size_t begin = content.find("<name>");
  if (begin == std::string::npos) {
    return std::nullopt;
  }
  const std::size_t value_begin = begin + std::string("<name>").size();
  const std::size_t end = content.find("</name>", value_begin);
  if (end == std::string::npos) {
    return std::nullopt;
  }
  std::string name = content.substr(value_begin, end - value_begin);
  const std::size_t first = name.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::nullopt;
  }
  const std::size_t last = name.find_last_not_of(" \t\r\n");
  return name.substr(first, last - first + 1);
}

const char* interface_subdir(const std::filesystem::path& file)
{
  const std::string extension = file.extension().string();
  if (extension == ".msg") {
    return "msg";
  }
  if (extension == ".srv") {
    return "srv";
  }
  if (extension == ".action") {
    return "action";
  }
  throw msg2proto::ParseError(
          file.string() + ": unsupported file extension (expected .msg, .srv or .action)");
}

std::string infer_package(const std::filesystem::path& file, const std::string& subdir)
{
  const std::filesystem::path parent = file.parent_path();
  const std::filesystem::path package_dir = parent.parent_path();
  if (parent.filename() != subdir || package_dir.filename().empty()) {
    throw msg2proto::ParseError(
            file.string() + ": input must be located in a <package>/" + subdir +
            " directory");
  }
  const std::optional<std::string> manifest_name = package_name_from_manifest(package_dir);
  if (manifest_name) {
    return *manifest_name;
  }
  return package_dir.filename().string();
}

bool write_file(const std::filesystem::path& path, const std::string& content)
{
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  if (error) {
    std::cerr << "msg2proto: error: could not create directory '"
              << path.parent_path().string() << "': " << error.message() << "\n";
    return false;
  }
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) {
    std::cerr << "msg2proto: error: could not open '" << path.string() << "' for writing\n";
    return false;
  }
  stream << content;
  if (!stream) {
    std::cerr << "msg2proto: error: could not write '" << path.string() << "'\n";
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv)
{
  const std::vector<std::string> arguments(argv + 1, argv + argc);
  bool exit_requested = false;
  int exit_code = 0;
  const std::optional<Options> options =
    parse_arguments(arguments, exit_requested, exit_code);
  if (!options) {
    if (exit_requested) {
      return exit_code;
    }
    print_usage(std::cerr);
    return 1;
  }

  std::vector<std::filesystem::path> files;
  for (const std::string& input : options->inputs) {
    const std::optional<std::filesystem::path> path =
      resolve_input(input, options->include_dirs);
    if (!path) {
      std::cerr << "msg2proto: error: input '" << input << "' not found\n";
      return 1;
    }
    try {
      collect_interface_files(*path, files);
    } catch (const std::exception& error) {
      std::cerr << "msg2proto: error: " << error.what() << "\n";
      return 1;
    }
  }

  const std::filesystem::path output_dir(options->output_dir);
  for (const std::filesystem::path& file : files) {
    try {
      const std::string subdir = interface_subdir(file);
      const std::string package = infer_package(file, subdir);
      const msg2proto::ProtoFile interface =
        msg2proto::parse_interface_file(file.string(), package);
      const std::string interface_path = subdir + "/" + file.filename().string();
      const std::string proto = msg2proto::render_proto(interface, interface_path);

      const std::filesystem::path output_file =
        output_dir / package / subdir / (file.stem().string() + ".proto");
      if (!write_file(output_file, proto)) {
        return 1;
      }
    } catch (const std::exception& error) {
      std::cerr << "msg2proto: error: " << error.what() << "\n";
      return 1;
    }
  }
  return 0;
}
