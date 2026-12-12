"""
Minimal, dependency-free reader for ROS 2 MCAP bags (uncompressed chunks) with a CDR decoder
driven by the 'ros2msg' schemas embedded in the file. No ROS installation needed.

MCAP spec: https://mcap.dev/spec ; ROS 2 schema encoding 'ros2msg'; payloads are CDR (XCDR1, little endian).

Usage:
    from mcap_ros2_reader import read_mcap
    msgs = read_mcap("bag.mcap", topics={"/aruco/pose"})   # -> {topic: [(log_time_ns, dict), ...]}
"""
import struct

PRIM = {  # type: (struct fmt, size)
    "bool": ("?", 1), "byte": ("B", 1), "char": ("B", 1), "uint8": ("B", 1), "int8": ("b", 1),
    "int16": ("h", 2), "uint16": ("H", 2), "int32": ("i", 4), "uint32": ("I", 4),
    "int64": ("q", 8), "uint64": ("Q", 8), "float32": ("f", 4), "float64": ("d", 8),
    "float": ("f", 4), "double": ("d", 8),
}
BUILTIN = {
    "builtin_interfaces/Time": [("int32", "sec", None), ("uint32", "nanosec", None)],
    "builtin_interfaces/Duration": [("int32", "sec", None), ("uint32", "nanosec", None)],
}


def _norm(t, pkg):
    t = t.replace("/msg/", "/")
    if "/" not in t and t not in PRIM and t not in ("string", "wstring"):
        if t == "Header":
            return "std_msgs/Header"
        return f"{pkg}/{t}"
    return t


def parse_schema(name, text):
    """Return {type_name: [(type, field, array_spec)]} for the main type and its dependencies."""
    defs = {}
    blocks = [("main", text)]
    if "\n=====" in text or text.startswith("====="):
        parts = text.split("================================================================================")
        blocks = [("main", parts[0])]
        for p in parts[1:]:
            lines = p.strip("\n").split("\n")
            if lines and lines[0].startswith("MSG:"):
                blocks.append((lines[0][4:].strip(), "\n".join(lines[1:])))
    main_name = name.replace("/msg/", "/")
    for tname, body in blocks:
        tname = main_name if tname == "main" else tname.replace("/msg/", "/")
        pkg = tname.split("/")[0]
        fields = []
        for line in body.split("\n"):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) < 2:
                continue
            ty, fname = parts[0], parts[1]
            if "=" in fname or (len(parts) > 2 and parts[2].startswith("=")):   # constant
                continue
            arr = None
            if "[" in ty:
                base, spec = ty.split("[", 1)
                spec = spec.rstrip("]")
                arr = ("seq", None) if spec == "" or spec.startswith("<=") else ("fixed", int(spec))
                ty = base
            if ty.startswith("string<=") or ty.startswith("wstring<="):
                ty = ty.split("<=")[0]
            fields.append((_norm(ty, pkg), fname, arr))
        defs[tname] = fields
    defs.update({k: v for k, v in BUILTIN.items() if k not in defs})
    return main_name, defs


class CDR:
    def __init__(self, data):
        self.b = data
        self.p = 4          # skip encapsulation header
        self.origin = 4

    def align(self, n):
        r = (self.p - self.origin) % n
        if r:
            self.p += n - r

    def prim(self, t):
        fmt, n = PRIM[t]
        self.align(n)
        v = struct.unpack_from("<" + fmt, self.b, self.p)[0]
        self.p += n
        return v

    def string(self):
        n = self.prim("uint32")
        s = self.b[self.p:self.p + n]
        self.p += n
        return s.rstrip(b"\0").decode("utf-8", "replace")


def decode(cdr, tname, defs):
    out = {}
    for ty, fname, arr in defs[tname]:
        def one():
            if ty in PRIM:
                return cdr.prim(ty)
            if ty in ("string", "wstring"):
                return cdr.string()
            return decode(cdr, ty, defs)
        if arr is None:
            out[fname] = one()
        else:
            n = arr[1] if arr[0] == "fixed" else cdr.prim("uint32")
            out[fname] = [one() for _ in range(n)]
    return out


def _str(b, p):
    n = struct.unpack_from("<I", b, p)[0]
    return b[p + 4:p + 4 + n].decode("utf-8", "replace"), p + 4 + n


def _records(b, p, end):
    while p + 9 <= end:
        op = b[p]
        ln = struct.unpack_from("<Q", b, p + 1)[0]
        yield op, b[p + 9:p + 9 + ln]
        p += 9 + ln


def read_mcap(path, topics=None):
    b = open(path, "rb").read()
    if b[:8] != b"\x89MCAP0\r\n":
        raise ValueError("not an MCAP file")
    schemas, channels, out = {}, {}, {}

    def handle(op, body):
        if op == 0x03:   # schema
            sid = struct.unpack_from("<H", body, 0)[0]
            name, p = _str(body, 2)
            enc, p = _str(body, p)
            n = struct.unpack_from("<I", body, p)[0]
            schemas[sid] = (name, enc, body[p + 4:p + 4 + n].decode("utf-8", "replace"))
        elif op == 0x04:  # channel
            cid, sid = struct.unpack_from("<HH", body, 0)
            topic, p = _str(body, 4)
            menc, p = _str(body, p)
            channels[cid] = (topic, sid, menc)
        elif op == 0x05:  # message
            cid, seq, log_t, pub_t = struct.unpack_from("<HIQQ", body, 0)
            topic, sid, menc = channels[cid]
            if topics is not None and topic not in topics:
                return
            name, enc, text = schemas[sid]
            key = (sid,)
            if key not in _cache:
                _cache[key] = parse_schema(name, text)
            main, defs = _cache[key]
            try:
                msg = decode(CDR(body[22:]), main, defs)
            except Exception as e:  # keep going; report later
                msg = {"_decode_error": str(e)}
            out.setdefault(topic, []).append((log_t, msg))
        elif op == 0x06:  # chunk
            p = 8 + 8 + 8 + 4
            comp, p = _str(body, p)
            if comp:
                raise ValueError(f"compressed chunk ({comp}) not supported")
            rl = struct.unpack_from("<Q", body, p)[0]
            recs = body[p + 8:p + 8 + rl]
            for op2, b2 in _records(recs, 0, len(recs)):
                handle(op2, b2)

    _cache = {}
    for op, body in _records(b, 8, len(b)):
        if op == 0x0F:   # data end
            break
        handle(op, body)
    return out, {cid: c[0] for cid, c in channels.items()}, schemas
