// datatools_cpp — WebSocket 协议编解码层实现。
//
// 见 ws_protocol.hpp。这里没有任何 Asio/Beast 依赖，纯字节/JSON 处理。

#include "ws_protocol.hpp"

#include <chrono>
#include <cstdlib>

namespace datatools {
namespace ws_proto {

using json_lite::Json;

namespace {

int64_t system_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

void append_u32_le(std::string& s, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        s.push_back(static_cast<char>((v >> (i * 8)) & 0xFF));
    }
}

void append_u64_le(std::string& s, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        s.push_back(static_cast<char>((v >> (i * 8)) & 0xFF));
    }
}

void append_u64_be(std::string& s, uint64_t v) {
    for (int i = 7; i >= 0; --i) {
        s.push_back(static_cast<char>((v >> (i * 8)) & 0xFF));
    }
}

std::string schema_encoding_of(const WsChannelInfo& info) {
    return info.schema_encoding.empty() ? info.encoding : info.schema_encoding;
}

/// Foxglove advertise 里的单个 channel 对象。
Json foxglove_channel_json(int channel_id, const WsChannelInfo& info) {
    Json ch = Json::make_object();
    ch.set("id", channel_id);
    ch.set("topic", info.topic);
    ch.set("encoding", info.encoding);
    ch.set("schemaName", info.schema_name);
    ch.set("schemaEncoding", schema_encoding_of(info));
    ch.set("schema", info.schema);
    return ch;
}

/// 从 subscribe 的 channels 数组取一个 id（字符串或数字都接受）。
int channel_entry_id(const Json& entry) {
    if (entry.is_string()) {
        return std::atoi(entry.as_string().c_str());
    }
    return static_cast<int>(entry.as_int64());
}

}  // namespace

int64_t now_ns() { return system_now_ns(); }

std::string server_info_text(WsProtocol protocol, const std::string& server_name,
                             uint64_t client_id) {
    Json j = Json::make_object();
    if (protocol == WsProtocol::Raw) {
        // Python WsBackend raw: {"type":"serverInfo","name":..,"time":..}
        j.set("type", "serverInfo");
        j.set("name", server_name);
        j.set("time", system_now_ns());
        return j.dump();
    }
    j.set("op", "serverInfo");
    j.set("name", server_name);
    j.set("capabilities", Json::make_array());
    Json encodings = Json::make_array();
    encodings.push("protobuf");
    j.set("supportedEncodings", std::move(encodings));
    j.set("metadata", Json::make_object());
    j.set("sessionId", std::to_string(client_id));
    return j.dump();
}

std::vector<std::string> advertise_text(WsProtocol protocol, int channel_id,
                                        const WsChannelInfo& info) {
    if (info.topic.empty() && info.encoding.empty()) {
        return {};
    }

    if (protocol == WsProtocol::Raw) {
        // Python WsBackend raw: {"op":"advertise","id","channel":{...}}
        Json ch = Json::make_object();
        ch.set("topic", info.topic);
        ch.set("encoding", info.encoding);
        ch.set("schema", info.schema.empty() ? Json(nullptr) : Json(info.schema));
        ch.set("schemaEncoding", schema_encoding_of(info));
        ch.set("schemaName", info.schema_name);
        Json msg = Json::make_object();
        msg.set("op", "advertise");
        msg.set("id", std::to_string(channel_id));
        msg.set("channel", std::move(ch));
        return {msg.dump()};
    }

    Json channels = Json::make_array();
    channels.push(foxglove_channel_json(channel_id, info));
    Json msg = Json::make_object();
    msg.set("op", "advertise");
    msg.set("channels", std::move(channels));
    return {msg.dump()};
}

std::vector<std::string> advertise_text_all(
    WsProtocol protocol, const std::vector<WsChannelInfo>& channels) {
    if (channels.empty()) {
        return {};
    }

    if (protocol == WsProtocol::Raw) {
        // raw 模式每个 channel 单独一条
        std::vector<std::string> out;
        for (size_t i = 0; i < channels.size(); ++i) {
            for (auto& text :
                 advertise_text(protocol, static_cast<int>(i + 1), channels[i])) {
                out.push_back(std::move(text));
            }
        }
        return out;
    }

    // Foxglove 模式：一条 advertise 携带所有 channel
    Json channel_list = Json::make_array();
    for (size_t i = 0; i < channels.size(); ++i) {
        channel_list.push(
            foxglove_channel_json(static_cast<int>(i + 1), channels[i]));
    }
    Json msg = Json::make_object();
    msg.set("op", "advertise");
    msg.set("channels", std::move(channel_list));
    return {msg.dump()};
}

std::vector<Frame> encode_message(WsProtocol protocol, int channel_id,
                                  int64_t timestamp_ns,
                                  const std::string& payload) {
    std::vector<Frame> frames;

    if (protocol == WsProtocol::Raw) {
        // 文本头告知 channel，随后是一帧二进制
        Frame header;
        header.binary = false;
        header.data = "{\"op\":\"binary\",\"channel\":\"" +
                      std::to_string(channel_id) + "\"}";
        frames.push_back(std::move(header));

        Frame body;
        body.binary = true;
        // R3 统一帧格式: [8B BE ts][1B schema_ver][payload]
        body.data.reserve(8 + 1 + payload.size());
        append_u64_be(body.data, static_cast<uint64_t>(timestamp_ns));
        body.data.push_back(static_cast<char>(SCHEMA_VERSION_PROTO));
        body.data.append(payload);
        frames.push_back(std::move(body));
        return frames;
    }

    // Foxglove: 单个二进制帧
    Frame frame;
    frame.binary = true;
    frame.data.reserve(1 + 4 + 8 + payload.size());
    frame.data.push_back(static_cast<char>(kOpMessageData));
    append_u32_le(frame.data, static_cast<uint32_t>(channel_id));
    append_u64_le(frame.data, static_cast<uint64_t>(timestamp_ns));
    frame.data.append(payload);
    frames.push_back(std::move(frame));
    return frames;
}

bool apply_subscription_request(const Json& msg, std::set<int>& subscriptions) {
    const std::string op = msg.at("op").as_string();

    if (op == "subscribe") {
        // 标准 Foxglove: {"op":"subscribe","subscriptions":[{"id":1,"channelId":3}]}
        const Json& subs = msg.at("subscriptions");
        for (size_t i = 0; i < subs.size(); ++i) {
            const int ch = static_cast<int>(subs[i].at("channelId").as_int64());
            if (ch > 0) {
                subscriptions.insert(ch);
            }
        }
        // Python WsBackend 兼容: {"op":"subscribe","channels":["1",2]}
        const Json& chs = msg.at("channels");
        for (size_t i = 0; i < chs.size(); ++i) {
            const int id = channel_entry_id(chs[i]);
            if (id > 0) {
                subscriptions.insert(id);
            }
        }
        return true;
    }

    if (op == "unsubscribe") {
        // 标准 Foxglove: {"op":"unsubscribe","subscriptionIds":[1]}
        const Json& subs = msg.at("subscriptionIds");
        for (size_t i = 0; i < subs.size(); ++i) {
            subscriptions.erase(static_cast<int>(subs[i].as_int64()));
        }
        // Python WsBackend 兼容: {"op":"unsubscribe","channels":["1"]}
        const Json& chs = msg.at("channels");
        for (size_t i = 0; i < chs.size(); ++i) {
            subscriptions.erase(channel_entry_id(chs[i]));
        }
        return true;
    }

    return false;
}

}  // namespace ws_proto
}  // namespace datatools
