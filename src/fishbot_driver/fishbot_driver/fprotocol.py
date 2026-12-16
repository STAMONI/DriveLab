import logging
import struct
import time
from typing import Any, Callable, Optional


logger = logging.getLogger(__name__)


class DynamicStruct:
    def __init__(self, field_defs):
        self.fields = field_defs
        self.values = {name: default_value for name, _, default_value in field_defs}
        self.callback: Optional[Callable[..., Any]] = None

    def parse(self, data: bytes):
        index = 0
        next_array_size = 0

        for field_name, fmt, _ in self.fields:
            field_size = struct.calcsize(fmt)
            if field_name.startswith("_"):
                self.values[field_name] = struct.unpack(
                    fmt, data[index : index + field_size]
                )[0]
                next_array_size = self.values[field_name]
                index += field_size
                continue

            if next_array_size:
                item_fmt = fmt[-1]
                item_size = struct.calcsize(item_fmt)
                dynamic_fmt = f"{next_array_size}{item_fmt}"
                end = index + next_array_size * item_size
                self.values[field_name] = struct.unpack(dynamic_fmt, data[index:end])
                index = end
                next_array_size = 0
            else:
                self.values[field_name] = struct.unpack(
                    fmt, data[index : index + field_size]
                )[0]
                index += field_size

    def to_bytes(self) -> bytes:
        packed = bytearray()
        next_array_size = 0
        for field_name, fmt, _ in self.fields:
            value = self.values.get(field_name)
            if field_name.startswith("_"):
                packed += struct.pack(fmt, value)
                next_array_size = value
                continue

            if next_array_size:
                item_fmt = fmt[-1]
                items = list(value) if value is not None else []
                items = (items + [0] * next_array_size)[:next_array_size]
                packed += struct.pack(
                    f"{next_array_size}{item_fmt}", *items
                )
                next_array_size = 0
            else:
                packed += struct.pack(fmt, value)
        return bytes(packed)

    def __getattr__(self, name):
        return self.values[name]

    def __setattr__(self, name, value):
        if name in ("fields", "values", "callback"):
            super().__setattr__(name, value)
        else:
            self.values[name] = value

    def to_json(self):
        return dict(self.values)


class BaseValue:
    def __init__(self, value, format_char):
        self._value = value
        self._format = format_char
        self.callback: Optional[Callable[..., Any]] = None

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, val):
        self._value = val

    def parse(self, data: bytes):
        self._value = struct.unpack(
            self._format, data[: struct.calcsize(self._format)]
        )[0]

    def to_bytes(self) -> bytes:
        return struct.pack(self._format, self._value)


class CircularBuffer:
    def __init__(self, size):
        self.csize = size
        self.buffer = [None] * size
        self.head = 0
        self.tail = 0
        self.count = 0

    def put(self, data):
        if len(data) > self.csize - self.count:
            return -1
        for byte in data:
            self.buffer[self.tail] = byte
            self.tail = (self.tail + 1) % self.csize
            self.count += 1
        return 0

    def get(self, n=1):
        if self.count == 0 or n > self.count:
            return -1
        data = []
        for _ in range(n):
            data.append(self.buffer[self.head])
            self.head = (self.head + 1) % self.csize
            self.count -= 1
        return data


class FProtocolHeader:
    def __init__(self, from_node=0, to=0, packet_type=0, index=0, data_size=0):
        self.from_node = from_node
        self.to = to
        self.type = packet_type
        self.index = index
        self.data_size = data_size

    @classmethod
    def from_bytes(cls, data):
        return cls(
            from_node=data[0],
            to=data[1],
            packet_type=data[2],
            index=data[3] | (data[4] << 8),
            data_size=data[5] | (data[6] << 8),
        )


class FProtocolType:
    SERVICE_REQUEST_WRITE = 0x01
    SERVICE_REQUEST_READ = 0x02
    SERVICE_RESPONSE_WRITE = 0x03
    SERVICE_RESPONSE_READ = 0x04
    SERVICE_RESPONSE_ERROR = 0x05
    TRANSPORT_DATA = 0x06
    HEART_PING = 0x07
    HEART_PONG = 0x08
    TIME_SYNC_REQ = 0x09
    TIME_SYNC_RES = 0x0A


class FProtocol:
    FRAME_HEAD = [0x55, 0xAA, 0x55, 0xAA]

    def __init__(self, read_callback, write_callback):
        self.other_nodes = {}
        self.self_node_id = None
        self.self_node_proto = None
        self.read_callback = read_callback
        self.write_callback = write_callback
        self.rxbuff = CircularBuffer(4096)
        self.frame = {
            "recv_size": 0,
            "data": [],
            "header": self.FRAME_HEAD,
            "data_size": 0,
            "error_code": 0,
        }
        self.heartbeat_callback: Optional[Callable[..., Any]] = None
        self.time_sync_callback: Optional[Callable[..., Any]] = None

    def add_other_node(self, node_id, node_proto):
        self.other_nodes[node_id] = node_proto

    def set_self_node(self, node_id, node_proto):
        self.self_node_id = node_id
        self.self_node_proto = node_proto

    def set_heartbeat_callback(self, callback):
        self.heartbeat_callback = callback

    def set_time_sync_callback(self, callback):
        self.time_sync_callback = callback

    def tick(self):
        if self.read_callback:
            data = self.read_callback()
            if data:
                self.rxbuff.put(data)

        if self.frame["recv_size"] < 4:
            while self.frame["recv_size"] < 4:
                rdata = self.rxbuff.get(1)
                if rdata == -1:
                    return
                rbyte = rdata[0]
                if rbyte == self.FRAME_HEAD[self.frame["recv_size"]]:
                    self.frame["data"].append(rbyte)
                    self.frame["recv_size"] += 1
                elif rbyte == self.FRAME_HEAD[0]:
                    self.frame["data"] = [rbyte]
                    self.frame["recv_size"] = 1
                else:
                    self.frame["recv_size"] = 0
                    self.frame["data"] = []

        if self.frame["recv_size"] >= 4 and self.frame["recv_size"] < 11:
            additional_data = self.rxbuff.get(11 - self.frame["recv_size"])
            if additional_data == -1:
                return
            self.frame["data"].extend(additional_data)
            self.frame["recv_size"] = len(self.frame["data"])
            if self.frame["recv_size"] != 11:
                return
            header = FProtocolHeader.from_bytes(self.frame["data"][4:11])
            self.frame["header"] = header
            if header.from_node not in self.other_nodes or (
                header.to != self.self_node_id and header.to != 0xFF
            ):
                self._reset_frame()
                return
            if header.type == FProtocolType.HEART_PING:
                self.frame["data_size"] = 0
            else:
                self.frame["data_size"] = header.data_size

        if self.frame["recv_size"] >= 11 and self.frame["recv_size"] < (
            11 + self.frame["data_size"]
        ):
            additional_data = self.rxbuff.get(self.frame["data_size"])
            if additional_data == -1:
                return
            self.frame["data"].extend(additional_data)
            self.frame["recv_size"] = len(self.frame["data"])

        if self.frame["recv_size"] >= (11 + self.frame["data_size"]):
            checksum_data = self.rxbuff.get(2)
            if checksum_data == -1:
                return
            calculated_checksum = self.checksum16(self.frame["data"])
            received_checksum = (checksum_data[0] << 8) | checksum_data[1]
            if calculated_checksum == received_checksum:
                if (
                    self.frame["header"].type == FProtocolType.SERVICE_RESPONSE_ERROR
                    and len(self.frame["data"]) >= 13
                ):
                    self.frame["error_code"] = (
                        self.frame["data"][11] << 8
                    ) | self.frame["data"][12]
                self.process_frame(self.frame)
            else:
                logger.warning("checksum error")
            self._reset_frame()

    def process_frame(self, frame):
        header = frame["header"]
        if (
            header.type == FProtocolType.HEART_PING
            and header.from_node in self.other_nodes
        ):
            if self.heartbeat_callback:
                self.heartbeat_callback(header.type, header.from_node, 0)
            self.fprotocol_write(header.from_node, FProtocolType.HEART_PONG, 0, [])
            return

        if (
            header.type == FProtocolType.TIME_SYNC_REQ
            and header.from_node in self.other_nodes
        ):
            payload = bytes(frame["data"][11 : 11 + header.data_size])
            t0_ms = int.from_bytes(payload[0:8], "little") if len(payload) >= 8 else 0
            t1_ms = int(time.time() * 1000)
            resp_payload = t0_ms.to_bytes(8, "little") + t1_ms.to_bytes(8, "little")
            self.fprotocol_write(
                header.from_node,
                FProtocolType.TIME_SYNC_RES,
                0,
                resp_payload,
                len(resp_payload),
            )
            return

        if (
            header.type == FProtocolType.TIME_SYNC_RES
            and header.from_node in self.other_nodes
        ):
            payload = bytes(frame["data"][11 : 11 + header.data_size])
            t0_ms = int.from_bytes(payload[0:8], "little") if len(payload) >= 8 else 0
            t1_ms = int.from_bytes(payload[8:16], "little") if len(payload) >= 16 else 0
            t2_ms = int(time.time() * 1000)
            if self.time_sync_callback:
                rtt = max(0, t2_ms - t0_ms)
                corrected_ms = t1_ms + (rtt // 2)
                offset = corrected_ms - t2_ms
                self.time_sync_callback(header.from_node, corrected_ms, offset, rtt)
            return

        if header.from_node not in self.other_nodes:
            return

        if header.type in (
            FProtocolType.SERVICE_RESPONSE_READ,
            FProtocolType.TRANSPORT_DATA,
        ):
            try:
                fdata = self.other_nodes[header.from_node].get_index_data(header.index)
                payload_bytes = bytes(frame["data"][11 : 11 + header.data_size])
                fdata.parse(payload_bytes)
                if fdata and fdata.callback:
                    fdata.callback(header.type, header.from_node, frame["error_code"])
            except struct.error as exc:
                logger.warning("frame parse failed: %s", exc)
            except Exception as exc:
                logger.error("frame process failed: %s", exc)

    def fprotocol_write(self, to, packet_type, index, data, data_size=0):
        if self.self_node_id is None:
            raise RuntimeError("self node id is not set")
        frame = []
        frame.extend(self.FRAME_HEAD)
        frame.extend(
            [
                self.self_node_id & 0xFF,
                to & 0xFF,
                packet_type,
                index & 0xFF,
                (index >> 8) & 0xFF,
                data_size & 0xFF,
                (data_size >> 8) & 0xFF,
            ]
        )
        if data:
            frame.extend(data)
        checksum = self.checksum16(frame)
        frame.append((checksum >> 8) & 0xFF)
        frame.append(checksum & 0xFF)
        self.write_callback(bytes(frame))

    @staticmethod
    def checksum16(data):
        sum_val = 0
        for byte in data:
            sum_val += byte
            if sum_val & 0xFFFF0000:
                sum_val = (sum_val & 0xFFFF) + (sum_val >> 16)
        return ~sum_val & 0xFFFF

    def _reset_frame(self):
        self.frame["data"].clear()
        self.frame["recv_size"] = 0
        self.frame["data_size"] = 0
        self.frame["error_code"] = 0
