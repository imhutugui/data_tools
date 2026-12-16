"""smw service wire protocol (minimal Python impl).

Service layer moved from eCAL native service to smw typed Service (2026-12-15):
  - Each proto service (Admin/Localization/Navigation) is split into per-method
    pub/sub endpoints with topics ``__svc/<proto service full name>/<Method>/{req,rep}``.
  - Transport: matches smw wire=smw (non-raw) SMW1 frame (24B little-endian header
    + type + payload). C++ SmwTypedBus/ServiceServer default is wire=smw; the
    payload is the service body below.
    (If C++ side explicitly uses wire=raw&compat=datatools, switch to raw mode.)
  - Service body: 20B little-endian header:
      kind(1) | code(1) | rsv(2)=0 | call_id(8) | client_id(8)
    kind: 0=REQ, 1=REP, 2=PING, 3=PONG.
    REP code: 0=handler error, 1=OK, 2=transport/overload/shutting-down.
  - Body data is raw protobuf serialized bytes (byte-identical to smw C++).
"""
from __future__ import annotations

import atexit
import secrets
import struct
import time

# --- service body header (smw/src/service.cpp) ---
HDR = struct.Struct("<BBHQQ")
KIND_REQ = 0
KIND_REP = 1
KIND_PING = 2
KIND_PONG = 3

CODE_FAIL = 0
CODE_OK = 1
CODE_TRANSPORT = 2

# --- SMW1 transport frame (smw/src/wire.h), wire=smw mode ---
SMW1_MAGIC = 0x31574D53  # "SMW1"
SMW1_VERSION = 1
SMW1_HDR = struct.Struct("<IHHQQ")  # magic, version, type_len, timestamp_ns, sender_id
SMW1_HDR_BYTES = SMW1_HDR.size  # 24
SMW_SVC_TYPE = "smw/svc"

# Mapping aligned with submodules/data_tools/proto/slam_common/slam/v0/*Service.proto service blocks.
# Python proto_gen currently has messages only (no generated stubs), so map explicitly.
METHOD_SERVICE = {
    "SetInitialPose": "slam_common.v0.LocalizationService",
    "Relocalize": "slam_common.v0.LocalizationService",
    "GetPose": "slam_common.v0.LocalizationService",
    "SetNavGoal": "slam_common.v0.NavigationService",
    "SetWaypoints": "slam_common.v0.NavigationService",
    "CancelNav": "slam_common.v0.NavigationService",
    "GetCostmap": "slam_common.v0.NavigationService",
    "SetParam": "slam_common.v0.AdminService",
    "GetParam": "slam_common.v0.AdminService",
    "SaveMap": "slam_common.v0.AdminService",
    "Optimize": "slam_common.v0.AdminService",
    "GetStatus": "slam_common.v0.AdminService",
}

_ecal_owned = False
_ecal_finalized = False


def ensure_ecal(unit_name: str = "datatools_service"):
    """Initialize eCAL once; finalize at process exit if we initialized it."""
    import ecal.nanobind_core as nb

    global _ecal_owned
    if not nb.is_initialized():
        nb.initialize(unit_name)
        _ecal_owned = True
        atexit.register(_finalize_ecal)
    return nb


def _finalize_ecal() -> None:
    global _ecal_finalized
    if not _ecal_owned or _ecal_finalized:
        return
    _ecal_finalized = True
    try:
        import ecal.nanobind_core as nb

        if nb.is_initialized():
            nb.finalize()
    except Exception:
        pass


def service_key(service_name: str, method: str) -> str:
    """Method -> smw entity key (matches C++ ServiceServerCore / entityKey)."""
    if not service_name or service_name == "slam":
        try:
            svc = METHOD_SERVICE[method]
        except KeyError:
            raise KeyError(f"unknown slam rpc method: {method}") from None
        return f"{svc}/{method}"
    # custom service_name keeps timeout semantics for unknown services in tests
    return f"{service_name}/{method}"


def req_topic(service_name: str, method: str) -> str:
    # C++ smw service uses __svc/<key>/{req,rep} (no datatools proto: compat prefix).
    return "__svc/" + service_key(service_name, method) + "/req"


def rep_topic(service_name: str, method: str) -> str:
    return "__svc/" + service_key(service_name, method) + "/rep"


def new_client_id() -> int:
    return secrets.randbits(64) or 1


def pack(kind: int, code: int, call_id: int, client_id: int, body: bytes = b"") -> bytes:
    return HDR.pack(kind, code, 0, call_id, client_id) + bytes(body)


def unpack(data: bytes):
    if len(data) < HDR.size:
        return None
    kind, code, rsv, call_id, client_id = HDR.unpack_from(data, 0)
    if rsv != 0 or client_id == 0:
        return None
    return kind, code, call_id, client_id, bytes(data[HDR.size:])


def pack_smw1(payload: bytes, sender_id: int = 0, type_name: str = SMW_SVC_TYPE) -> bytes:
    """Wrap service payload in SMW1 transport frame (wire=smw, eCAL non-raw mode)."""
    tb = type_name.encode("utf-8")
    if len(tb) > 0xFFFF:
        raise ValueError("smw type name too long")
    ts = time.time_ns()
    return SMW1_HDR.pack(SMW1_MAGIC, SMW1_VERSION, len(tb), ts, sender_id & 0xFFFFFFFFFFFFFFFF) + tb + bytes(payload)


def unpack_smw1(data: bytes):
    """Return (type_name, payload_bytes, sender_id) or None."""
    if len(data) < SMW1_HDR_BYTES:
        return None
    magic, ver, type_len, _ts, sender_id = SMW1_HDR.unpack_from(data, 0)
    if magic != SMW1_MAGIC or ver != SMW1_VERSION:
        return None
    total = SMW1_HDR_BYTES + type_len
    if len(data) < total:
        return None
    try:
        type_name = data[SMW1_HDR_BYTES:total].decode("utf-8")
    except Exception:
        return None
    return type_name, bytes(data[total:]), sender_id
