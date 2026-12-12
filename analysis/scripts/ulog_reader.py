"""
Minimal, dependency-free reader for PX4 ULog (.ulg) files (numpy only).
Implements the documented ULog file format (https://docs.px4.io/main/en/dev_log/ulog_file_format.html):
header, flag bits, format ('F'), info ('I', 'M'), parameters ('P'), subscriptions ('A'),
data ('D'), logged strings ('L', 'C') and dropouts ('O').

Usage:
    from ulog_reader import ULog
    u = ULog("log_53.ulg")
    d = u.data["vehicle_local_position"][0]   # dict of numpy arrays, keyed by field
"""
import struct
import numpy as np

_BASIC = {
    "int8_t": "i1", "uint8_t": "u1", "int16_t": "<i2", "uint16_t": "<u2",
    "int32_t": "<i4", "uint32_t": "<u4", "int64_t": "<i8", "uint64_t": "<u8",
    "float": "<f4", "double": "<f8", "bool": "u1", "char": "S1",
}
_SIZE = {"int8_t": 1, "uint8_t": 1, "int16_t": 2, "uint16_t": 2, "int32_t": 4, "uint32_t": 4,
         "int64_t": 8, "uint64_t": 8, "float": 4, "double": 8, "bool": 1, "char": 1}


class ULog:
    def __init__(self, path):
        self.path = path
        self.formats = {}        # name -> list of (type, array_len, field_name)
        self.info = {}
        self.params = {}
        self.param_changes = []  # (timestamp, name, value) for parameters set after logging started
        self.subs = {}           # msg_id -> (name, multi_id)
        self.logged = []         # (timestamp_us, level, text)
        self.dropouts = []       # (approx file offset index, duration_ms)
        self._raw = {}           # msg_id -> list of bytes
        self._read()
        self.data = {}           # topic -> {multi_id: {field: array}}
        self._decode()

    # ---------- parsing ----------
    @staticmethod
    def _parse_value(type_str, raw):
        base = type_str.split("[")[0]
        if "[" in type_str:
            n = int(type_str.split("[")[1].rstrip("]"))
            if base == "char":
                return raw[:n].split(b"\0")[0].decode("utf-8", "replace")
            fmt = "<" + {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i",
                         "uint32_t": "I", "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d",
                         "bool": "?"}[base] * n
            return struct.unpack(fmt, raw[:struct.calcsize(fmt)])
        fmt = "<" + {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i",
                     "uint32_t": "I", "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d",
                     "bool": "?", "char": "c"}[base]
        return struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0]

    def _read(self):
        with open(self.path, "rb") as f:
            buf = f.read()
        if buf[:7] != b"ULog\x01\x12\x35":
            raise ValueError(f"{self.path}: not a ULog file")
        self.file_version = buf[7]
        self.start_timestamp = struct.unpack("<Q", buf[8:16])[0]
        p, n = 16, len(buf)
        while p + 3 <= n:
            size, mtype = struct.unpack("<HB", buf[p:p + 3])
            body = buf[p + 3:p + 3 + size]
            p += 3 + size
            if len(body) < size:
                self.truncated = True
                break
            t = chr(mtype)
            if t == "D":
                mid = struct.unpack("<H", body[:2])[0]
                self._raw.setdefault(mid, []).append(body[2:])
            elif t == "F":
                s = body.decode("utf-8", "replace")
                name, fields = s.split(":", 1)
                lst = []
                for fd in fields.strip(";").split(";"):
                    if not fd:
                        continue
                    ty, fname = fd.strip().split(" ")
                    alen = 1
                    if "[" in ty:
                        ty, a = ty.split("[")
                        alen = int(a.rstrip("]"))
                    lst.append((ty, alen, fname))
                self.formats[name] = lst
            elif t in ("I", "P", "M", "Q"):
                off = 2 if t == "M" else (1 if t != "Q" else 2)
                if t == "Q":
                    off = 2
                klen = body[off - 1]
                key = body[off:off + klen].decode("utf-8", "replace")
                val_raw = body[off + klen:]
                ty, name = key.split(" ", 1)
                try:
                    val = self._parse_value(ty, val_raw)
                except Exception:
                    val = val_raw
                if t == "P":
                    if hasattr(self, "_data_started"):
                        self.param_changes.append((name, val))
                    self.params[name] = val
                elif t == "I":
                    self.info[name] = val
                elif t == "M":
                    self.info.setdefault(name, val)
            elif t == "A":
                multi_id = body[0]
                mid = struct.unpack("<H", body[1:3])[0]
                self.subs[mid] = (body[3:].decode("utf-8", "replace"), multi_id)
                self._data_started = True
            elif t == "L":
                lvl = body[0]
                ts = struct.unpack("<Q", body[1:9])[0]
                self.logged.append((ts, lvl, body[9:].decode("utf-8", "replace")))
            elif t == "C":
                lvl = body[0]
                ts = struct.unpack("<Q", body[3:11])[0]
                self.logged.append((ts, lvl, body[11:].decode("utf-8", "replace")))
            elif t == "O":
                self.dropouts.append(struct.unpack("<H", body[:2])[0])

    # ---------- decoding ----------
    def _flatten(self, name, prefix="", offset=0):
        """Return list of (field_name, numpy dtype str, offset, count) and total size."""
        out = []
        for ty, alen, fname in self.formats[name]:
            for k in range(alen):
                fn = prefix + fname + (f"[{k}]" if alen > 1 else "")
                if ty in _BASIC:
                    if not fname.startswith("_padding"):
                        if ty == "char" and alen > 1:
                            if k == 0:
                                out.append((prefix + fname, f"S{alen}", offset, 1))
                        else:
                            out.append((fn, _BASIC[ty], offset, 1))
                    offset += _SIZE[ty]
                else:
                    sub, offset = self._flatten(ty, fn + ".", offset)
                    out.extend(sub)
        return out, offset

    def _decode(self):
        for mid, rows in self._raw.items():
            if mid not in self.subs:
                continue
            name, multi = self.subs[mid]
            if name not in self.formats:
                continue
            fields, size = self._flatten(name)
            blob = b"".join(r[:size].ljust(size, b"\0") for r in rows)
            arr = np.frombuffer(blob, dtype=np.uint8).reshape(len(rows), size)
            cols = {}
            for fn, dt, off, _ in fields:
                nb = np.dtype(dt).itemsize
                cols[fn] = arr[:, off:off + nb].copy().view(dt).ravel()
            self.data.setdefault(name, {})[multi] = cols
        self._raw = None

    def topics(self):
        return {k: {m: len(next(iter(v.values()))) for m, v in d.items()} for k, d in self.data.items()}

    def get(self, topic, multi=0):
        d = self.data.get(topic, {})
        return d.get(multi)
