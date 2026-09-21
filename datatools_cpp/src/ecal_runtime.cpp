// datatools_cpp — eCAL 运行时生命周期实现。

#include <datatools_cpp/ecal_runtime.hpp>

#include <ecal/ecal.h>

#include <mutex>
#include <string>

namespace datatools {

const char* const ECAL_TOPIC_TYPE = "proto";

namespace {

std::mutex g_mutex;
int g_refcount = 0;
bool g_initialized_by_us = false;
bool g_available = false;

/// 去掉 topic 的前导 '/'，与 Python `topic.lstrip('/')` 对齐。
std::string strip_leading_slashes(const std::string& topic) {
    size_t pos = 0;
    while (pos < topic.size() && topic[pos] == '/') {
        ++pos;
    }
    return topic.substr(pos);
}

}  // namespace

std::string to_ecal_topic(const std::string& topic) {
    return std::string(ECAL_TOPIC_TYPE) + ":" + strip_leading_slashes(topic);
}

bool ecal_acquire(const std::string& process_name) {
    std::lock_guard<std::mutex> lock(g_mutex);

    if (g_refcount == 0) {
        const std::string name = process_name.empty() ? "datatools" : process_name;

        // 若宿主程序已初始化 eCAL，则不重复初始化，也不在 release 时 Finalize。
        if (!eCAL::IsInitialized()) {
            static char arg0[] = "datatools";
            char* argv[] = {arg0, nullptr};
            const int rc = eCAL::Initialize(1, argv, name.c_str());
            if (rc < 0) {
                g_available = false;
                return false;
            }
            g_initialized_by_us = true;
        } else {
            g_initialized_by_us = false;
        }
        g_available = true;
    }

    ++g_refcount;
    return g_available;
}

void ecal_release() {
    std::lock_guard<std::mutex> lock(g_mutex);

    if (g_refcount == 0) {
        return;
    }
    --g_refcount;
    if (g_refcount == 0 && g_initialized_by_us) {
        eCAL::Finalize();
        g_initialized_by_us = false;
        g_available = false;
    }
}

bool ecal_is_running() {
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_refcount > 0 && g_available;
}

}  // namespace datatools
