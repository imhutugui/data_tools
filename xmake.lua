-- Standalone .msg/.srv/.action -> .proto converter.
--
--   xmake                 build
--   xmake test            run the golden tests
--   xmake install -o DIR  install the binary
--
-- The tool only uses the C++17 standard library, so it builds with MSVC,
-- MinGW, GCC and Clang on Windows, Linux and macOS without platform libraries.

set_project("msg2proto")
set_version("1.0.0")
set_xmakever("2.8.0")
set_languages("c++17")
set_warnings("all", "extra")

add_rules("mode.debug", "mode.release")

target("msg2proto")
    set_kind("binary")
    add_files("msg2proto_src/*.cpp")
    add_includedirs("msg2proto_src")
    add_tests("golden")

    -- Regenerate every fixture and compare it byte for byte with the output of
    -- rosidl_adapter_proto (stored under test/expected).
    on_test(function (target)
        local project = os.projectdir()
        local fixtures = path.join(project, "msg2proto_test", "fixtures")
        local expected = path.join(project, "msg2proto_test", "expected")
        local output = path.join(os.tmpdir(), "msg2proto-golden")
        os.tryrm(output)
        os.mkdir(output)

        local cases = {}
        for _, pattern in ipairs({"*/msg/*.msg", "*/srv/*.srv", "*/action/*.action"}) do
            for _, file in ipairs(os.files(path.join(fixtures, pattern))) do
                table.insert(cases, file)
            end
        end
        table.sort(cases)

        if #cases == 0 then
            print(string.format("msg2proto: no fixtures found under %s", fixtures))
            return false
        end

        local failures = {}
        for _, file in ipairs(cases) do
            local relative = path.relative(file, fixtures)
            local code = os.execv(target:targetfile(), {"-I", fixtures, "-o", output, relative})
            if code ~= 0 then
                table.insert(failures,
                    string.format("%s: conversion failed (exit code %s)", relative, code))
            else
                local proto = relative:gsub("%.[%a]+$", ".proto")
                local actual = path.join(output, proto)
                local wanted = path.join(expected, proto)
                if not os.isfile(actual) then
                    table.insert(failures, string.format("%s: no output generated", proto))
                elseif io.readfile(actual) ~= io.readfile(wanted) then
                    table.insert(failures,
                        string.format("%s: output differs from %s", proto, wanted))
                end
            end
        end

        -- Batch conversion: a single invocation over the fixture root must
        -- reproduce the expected tree exactly.
        local batch = path.join(os.tmpdir(), "msg2proto-golden-batch")
        os.tryrm(batch)
        os.mkdir(batch)
        local batch_code = os.execv(target:targetfile(), {"-I", fixtures, "-o", batch, fixtures})
        local expected_files = os.files(path.join(expected, "**"))
        if batch_code ~= 0 then
            table.insert(failures,
                string.format("batch conversion failed (exit code %s)", batch_code))
        else
            for _, file in ipairs(expected_files) do
                local relative = path.relative(file, expected)
                local actual = path.join(batch, relative)
                if not os.isfile(actual) then
                    table.insert(failures,
                        string.format("%s: missing from batch output", relative))
                elseif io.readfile(actual) ~= io.readfile(file) then
                    table.insert(failures,
                        string.format("%s: batch output differs", relative))
                end
            end
            local produced = os.files(path.join(batch, "**"))
            if #produced ~= #expected_files then
                table.insert(failures, string.format(
                    "batch output contains %d files, expected %d",
                    #produced, #expected_files))
            end
        end

        if #failures > 0 then
            for _, failure in ipairs(failures) do
                print(string.format("FAILED: %s", failure))
            end
            return false
        end
        print(string.format("msg2proto: all %d golden tests passed", #cases))
        print(string.format("msg2proto: batch conversion produced all %d files", #expected_files))
        return true
    end)
