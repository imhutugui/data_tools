// datatools_cpp — WebSocket 订阅端协议编解码层实现。
//
// 见 ws_subscriber_protocol.hpp。无 Asio/Beast 依赖，纯字节/JSON 处理。

#include "ws_subscriber_protocol.hpp"

#include <cstdlib>

#include "ws_protocol.hpp"  // kOpMessageData / kFoxgloveSubprotocol（与发布端共用）

#include "datatools_logging.hpp"

namespace datatools {
namespace ws_sub_proto {

using json_lite::Json;

namespace {

/// 从 JSON 取一个 channel id（字符串或数字都接受）。
int channel_id_of(const Json& v) {
    if (v.is_string()) {
        return std::atoi(v.as_string().c_str());
    }
    return static_cast<int>(v.as_int64());
}

/// 解析 advertise 里的 channel 列表，兼容两种形状：
///   Foxglove : {"channels":[{"id":1,"topic":"/imu"}]}
///   raw      : {"id":"1","channel":{"topic":"/imu"}}
std::vector<AdvertisedChannel> parse_advertise(const Json& msg) {
    std::vector<AdvertisedChannel> out;

    const Json& chs = msg.at("channels");
    for (size_t i = 0; i < chs.size(); ++i) {
        const int id = channel_id_of(chs[i].at("id"));
        const std::string topic = chs[i].at("topic").as_string();
        if (id > 0 && !topic.empty()) {
            out.push_back(AdvertisedChannel{id, topic});
        }
    }

    if (msg.has("channel")) {
        const int id = channel_id_of(msg.at("id"));
        const std::string topic = msg.at("channel").at("topic").as_string();
        if (id > 0 && !topic.empty()) {
            out.push_back(AdvertisedChannel{id, topic});
        }
    }

    return out;
}

}  // namespace

ParsedText parse_text(const std::string& text) {
    ParsedText out;

    Json msg;
    try {
        msg = Json::parse(text);
    } catch (const std::exception&) {
        out.kind = TextKind::Malformed;
        // 每帧都可能走到这里（热路径），用 D 级：默认不刷屏，需要时
        // 设 LPP_LOG_LEVEL=DEBUG 就能看到是哪些帧坏了。
        LOG(D, "[ws-sub] 坏帧: JSON 解析失败, " << text.size() << " 字节");
        return out;
    }

    std::string op = msg.at("op").as_string();
    if (op.empty()) {
        // Python WsBackend raw 的 serverInfo 用 "type" 而非 "op"
        op = msg.at("type").as_string();
    }

    if (op == "serverInfo") {
        out.kind = TextKind::ServerInfo;
    } else if (op == "advertise") {
        out.kind = TextKind::Advertise;
        out.channels = parse_advertise(msg);
    } else if (op == "binary") {
        out.kind = TextKind::BinaryHeader;
        out.channel_id = channel_id_of(msg.at("channel"));
    }
    return out;
}

DecodedFrame decode_frame(WsSubProtocol protocol, const std::string& data,
                         int pending_channel) {
    DecodedFrame out;

    if (protocol == WsSubProtocol::RawPrefix) {
        // [1B msg_type][payload]，无时间戳（与 Python 一致：长度 < 2 丢弃）
        if (data.size() < 2) {
            return out;
        }
        out.ok = true;
        out.prefix_type = static_cast<uint8_t>(data[0]);
        out.timestamp_ns = 0;
        out.payload = data.substr(1);
        return out;
    }

    if (protocol == WsSubProtocol::Raw) {
        // 兼容 Python WsBackend 的实现细节：它把 {"op":"binary"} JSON 头经
        // json.dumps().encode() 以【二进制帧】发出（而非文本帧）。protobuf
        // 载荷首字节不可能为 '{'，此预判零成本；文本头照常支持。
        if (!data.empty() && data[0] == '{') {
            Json msg;
            try {
                msg = Json::parse(data);
            } catch (const std::exception&) {
                LOG(D, "[ws-sub] 坏帧: Raw 二进制头 JSON 解析失败, "
                           << data.size() << " 字节");
                return out;  // 坏帧
            }
            if (msg.at("op").as_string() == "binary") {
                out.is_binary_header = true;
                out.channel_id = channel_id_of(msg.at("channel"));
            }
            return out;
        }
        // R3 统一帧格式: [8B 大端 ts_ns][1B schema_ver][payload]，channel 来自 binary 头
        if (data.size() < FRAME_HEADER_SIZE) {
            return out;
        }
        uint64_t be = 0;
        for (int i = 0; i < 8; ++i) {
            be = (be << 8) | static_cast<uint8_t>(data[i]);
        }
        const uint8_t schema_ver = static_cast<uint8_t>(data[TS_PREFIX_SIZE]);
        out.ok = true;
        out.channel_id = pending_channel;
        out.timestamp_ns = static_cast<int64_t>(be);
        if (schema_ver == SCHEMA_VERSION_EOF) {
            // R4: EOF 控制帧 → channel 置 0（约定为 EOF 分发）
            out.channel_id = 0;
            out.payload.clear();
        } else {
            out.payload = data.substr(FRAME_HEADER_SIZE);
        }
        return out;
    }

    // Foxglove: [0x01][u32 LE channel][u64 LE ts][payload]
    if (data.size() < 13 ||
        static_cast<uint8_t>(data[0]) != ws_proto::kOpMessageData) {
        return out;
    }
    uint32_t channel = 0;
    for (int i = 0; i < 4; ++i) {
        channel |= static_cast<uint32_t>(static_cast<uint8_t>(data[1 + i]))
                   << (8 * i);
    }
    uint64_t ts = 0;
    for (int i = 0; i < 8; ++i) {
        ts |= static_cast<uint64_t>(static_cast<uint8_t>(data[5 + i]))
              << (8 * i);
    }
    out.ok = true;
    out.channel_id = static_cast<int>(channel);
    out.timestamp_ns = static_cast<int64_t>(ts);
    out.payload = data.substr(13);
    return out;
}

std::string subscribe_request(WsSubProtocol protocol,
                              const std::vector<int>& channel_ids) {
    if (protocol == WsSubProtocol::RawPrefix) {
        return {};  // 前缀流无握手，不需要 subscribe
    }

    Json req = Json::make_object();
    req.set("op", "subscribe");

    if (protocol == WsSubProtocol::Foxglove) {
        // {"op":"subscribe","subscriptions":[{"id":1,"channelId":3}]}
        Json subs = Json::make_array();
        int sub_id = 1;
        for (const int id : channel_ids) {
            Json s = Json::make_object();
            s.set("id", sub_id++);
            s.set("channelId", id);
            subs.push(std::move(s));
        }
        req.set("subscriptions", std::move(subs));
    } else {
        // Python WsBackend / WsSubBackend: {"op":"subscribe","channels":["1",2]}
        Json chs = Json::make_array();
        for (const int id : channel_ids) {
            chs.push(std::to_string(id));
        }
        req.set("channels", std::move(chs));
    }
    return req.dump();
}

}  // namespace ws_sub_proto
}  // namespace datatools
