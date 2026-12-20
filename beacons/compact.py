"""Compact binary body of ``beacon-observation/2`` (magic ``BOC2``), for saturated networks.

Same content as the JSON body except detector details: ``quality`` keeps ``side_px`` only, ``source`` keeps the
camera id (from the batch) and the frame sequence, ``obs_id`` is rebuilt, ``status.detail`` is dropped.
Quantisation: times 1 ms, positions 1 mm, yaw 1e-4 rad, σxy 0.1 mm, σyaw 1 mrad, side 0.1 px.

Layout (little-endian)::

    header  B version | B flags | B team | B state | I sequence | 8s boot_id | i boot_started_ms (-1: none)
            i publish_ms (-1: none) | B len + beacon_id | B len + camera_id
            I frames_received | I frames_processed | I frames_skipped | i last_frame_ms | H processing_0.1ms (last)
            H processing_0.1ms (mean) | H analysed frames | i analysed first_ms | i analysed last_ms | B kinds mask
            H dropped | [Q send_mono_us if flags & 1] | H n_obs
    obs     B kind | B flags (1 valid, 2 has yaw, 4 yaw period pi, 8 team set, 16 marker set) | B validity
            B team (0 yellow, 1 blue) | H marker id | i acq_ms | I frame_sequence
            [h x_mm | h y_mm | h z_mm if valid] | [h yaw_1e-4 if has yaw] | H sigma_xy_0.1mm | H sigma_yaw_mrad
            H side_0.1px | B extra len + extra JSON (stones: level, face; empty otherwise)
    coverage (if flags & 2) B cell_cm | h x0_mm | h y0_mm | H nx | H ny | f height_m | H runs | runs × (B value, H count)
"""
from __future__ import annotations

import json
import math
import struct

from .contract import (KINDS, STATES, TEAMS, VALIDITY, BeaconStatus, ContractError, Observation, ObservationBatch,
                       isotropic_covariance)

VERSION = 2
_HEAD = struct.Struct("<BBBBI8sii")
_STAT = struct.Struct("<IIIiHHHiiBH")
_OBS = struct.Struct("<BBBBHiI")
_FAMILY = "aruco_4x4_50"
KIND_MASK = {k: 1 << i for i, k in enumerate(KINDS)}


def _ms(t):
    return -1 if t is None else int(round(t * 1000))


def _t(ms):
    return None if ms < 0 else ms / 1000.0


def _clamp(v, lo, hi):
    return max(lo, min(hi, int(round(v))))


def _boot_bytes(boot_id):
    raw = bytes.fromhex(boot_id) if len(boot_id) == 16 else boot_id.encode()[:8]
    return raw.ljust(8, b"\0")


def pack(batch: ObservationBatch) -> bytes:
    send = (batch.diag or {}).get("send_mono_us")
    flags = (1 if send is not None else 0) | (2 if batch.coverage else 0)
    s = batch.status
    a = batch.analysed or {}
    out = bytearray(_HEAD.pack(VERSION, flags, TEAMS.index(batch.team), STATES.index(s.state), batch.sequence,
                               _boot_bytes(batch.boot_id), _ms(batch.boot_started_s), _ms(batch.publish_time_s)))
    for text in (batch.beacon_id, batch.camera_id):
        raw = text.encode()[:255]
        out += bytes([len(raw)]) + raw
    kinds = sum(KIND_MASK.get(k, 0) for k in a.get("kinds", []))
    out += _STAT.pack(s.frames_received, s.frames_processed, s.frames_skipped, _ms(s.last_frame_time_s),
                      _clamp((s.processing_ms_last or 0) * 10, 0, 65535), _clamp((s.processing_ms_mean or 0) * 10, 0, 65535),
                      min(int(a.get("frames", 0)), 65535), _ms(a.get("first_time_s")), _ms(a.get("last_time_s")), kinds,
                      min(int(batch.dropped), 65535))
    if send is not None:
        out += struct.pack("<Q", int(send))
    out += struct.pack("<H", len(batch.observations))
    for o in batch.observations:
        ident = o.identity or {}
        team, marker = ident.get("team"), (ident.get("marker") or {}).get("id")
        oflags = ((1 if o.valid else 0) | (2 if o.yaw_rad is not None else 0)
                  | (4 if abs(o.yaw_period_rad - math.pi) < 1e-6 else 0) | (8 if team is not None else 0)
                  | (16 if marker is not None else 0))
        out += _OBS.pack(KINDS.index(o.kind), oflags, VALIDITY.index(o.validity) if o.validity in VALIDITY else VALIDITY.index("rejected"),
                         TEAMS.index(team) if team is not None else 0, int(marker or 0), _ms(o.acquisition_time_s),
                         int(o.source.get("frame_sequence", 0)) & 0xFFFFFFFF)
        if o.valid:
            out += struct.pack("<hhh", *(_clamp(v * 1000, -32768, 32767) for v in o.position_m))
        if o.yaw_rad is not None:
            out += struct.pack("<h", _clamp(math.atan2(math.sin(o.yaw_rad), math.cos(o.yaw_rad)) * 1e4, -32768, 32767))
        side = o.quality.get("side_px") or 0.0
        out += struct.pack("<HHH", _clamp(o.sigma_xy * 1e4, 0, 65535), _clamp(o.sigma_yaw * 1e3, 0, 65535),
                           _clamp(side * 10, 0, 65535))
        extra = {k: ident[k] for k in ("level", "face") if k in ident}
        raw = json.dumps(extra, separators=(",", ":")).encode() if extra else b""
        out += bytes([len(raw)]) + raw
    if batch.coverage:
        c = batch.coverage
        runs = c["rle"]
        out += struct.pack("<BhhHHfH", _clamp(c["cell_m"] * 100, 1, 255), _clamp(c["x0"] * 1000, -32768, 32767),
                           _clamp(c["y0"] * 1000, -32768, 32767), c["nx"], c["ny"], float(c["height_m"]), len(runs))
        for v, n in runs:
            out += struct.pack("<BH", v, n)
    return bytes(out)


class _Reader:
    def __init__(self, data):
        self.data, self.pos = data, 0

    def take(self, fmt):
        if isinstance(fmt, str):
            fmt = struct.Struct(fmt)
        if self.pos + fmt.size > len(self.data):
            raise ContractError("truncated compact batch")
        values = fmt.unpack_from(self.data, self.pos)
        self.pos += fmt.size
        return values

    def text(self):
        (n,) = self.take("<B")
        if self.pos + n > len(self.data):
            raise ContractError("truncated compact batch")
        raw = self.data[self.pos:self.pos + n]
        self.pos += n
        return raw.decode()


def _header(r):
    version, flags, team, state, seq, boot, boot_ms, pub_ms = r.take(_HEAD)
    if version != VERSION:
        raise ContractError(f"unknown compact version {version}")
    return flags, team, state, seq, boot, boot_ms, pub_ms


def peek_header(body: bytes):
    try:
        _, team, _, seq, _, _, pub_ms = _header(_Reader(body))
        return {"team": TEAMS[team], "sequence": seq, "publish_time_s": _t(pub_ms)}
    except (ContractError, IndexError, struct.error):
        return None


def unpack(body: bytes) -> ObservationBatch:
    try:
        r = _Reader(body)
        flags, team, state, seq, boot, boot_ms, pub_ms = _header(r)
        beacon_id, camera_id = r.text(), r.text()
        received, processed, skipped, last_ms, proc_last, proc_mean, a_frames, a_first, a_last, kinds, dropped = r.take(_STAT)
        diag = {"send_mono_us": r.take("<Q")[0]} if flags & 1 else {}
        (n,) = r.take("<H")
        observations = []
        for k in range(n):
            kind, oflags, validity, oteam, marker, acq_ms, frame_seq = r.take(_OBS)
            position = [v / 1000.0 for v in r.take("<hhh")] if oflags & 1 else None
            yaw = r.take("<h")[0] / 1e4 if oflags & 2 else None
            sxy, syaw, side = r.take("<HHH")
            (elen,) = r.take("<B")
            extra = json.loads(body[r.pos:r.pos + elen]) if elen else {}
            r.pos += elen
            identity = {}
            if oflags & 8:
                identity["team"] = TEAMS[oteam]
                if KINDS[kind] == "robot":
                    identity["object_id"] = f"{TEAMS[oteam]}/robot"
            if oflags & 16:
                identity["marker"] = {"family": _FAMILY, "id": marker}
            identity.update(extra)
            observations.append(Observation(
                KINDS[kind], acq_ms / 1000.0, position, isotropic_covariance(sxy / 1e4, syaw / 1e3), yaw,
                math.pi if oflags & 4 else 2 * math.pi, identity, bool(oflags & 1), VALIDITY[validity],
                {"side_px": side / 10.0} if side else {}, {"camera_id": camera_id, "frame_sequence": frame_seq},
                f"{beacon_id}:{frame_seq}:{k}"))
        coverage = None
        if flags & 2:
            cell_cm, x0, y0, nx, ny, height, nruns = r.take("<BhhHHfH")
            runs = [list(r.take("<BH")) for _ in range(nruns)]
            coverage = {"cell_m": cell_cm / 100.0, "x0": x0 / 1000.0, "y0": y0 / 1000.0, "nx": nx, "ny": ny,
                        "height_m": round(height, 4), "rle": runs}
        boot_id = boot.hex()
        status = BeaconStatus(STATES[state], received, processed, skipped, _t(last_ms), proc_last / 10.0, proc_mean / 10.0)
        analysed = {"frames": a_frames, "first_time_s": _t(a_first), "last_time_s": _t(a_last),
                    "kinds": [kk for kk in KINDS if kinds & KIND_MASK[kk]]}
        return ObservationBatch(TEAMS[team], beacon_id, camera_id, seq, _t(pub_ms), status, analysed, observations,
                                diag, boot_id, _t(boot_ms), coverage, dropped)
    except (IndexError, struct.error, UnicodeDecodeError, ValueError) as exc:
        raise ContractError(f"malformed compact batch: {exc}") from exc
