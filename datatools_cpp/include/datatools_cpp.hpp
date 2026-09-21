// datatools_cpp — 统一入口头文件。
//
// 包含所有公共 API，供 C++ 消费端 / 发布端使用。

#ifndef DATATOOLS_CPP_HPP
#define DATATOOLS_CPP_HPP

#include "datatools_cpp/message_types.hpp"
#include "datatools_cpp/message_consumer.hpp"
#include "datatools_cpp/message_publisher.hpp"
#include "datatools_cpp/proto_utils.hpp"

#ifdef DATATOOLS_CPP_HAS_ECAL
#include "datatools_cpp/ecal_runtime.hpp"
#include "datatools_cpp/ecal_publisher.hpp"
#include "datatools_cpp/ecal_consumer.hpp"
#endif  // DATATOOLS_CPP_HAS_ECAL

#ifdef DATATOOLS_CPP_HAS_WS
#include "datatools_cpp/json_lite.hpp"
#include "datatools_cpp/ws_publisher.hpp"
#include "datatools_cpp/ws_subscriber.hpp"
#endif  // DATATOOLS_CPP_HAS_WS

#endif  // DATATOOLS_CPP_HPP
