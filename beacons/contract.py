"""Beacon observation contract, schema ``beacon-observation/2``.

A beacon publishes ``ObservationBatch`` datagrams.  Each batch carries the beacon's health (``BeaconStatus``),
the frames it analysed since the previous batch (so that *not seen* can be told apart from *not looked at*), the
**coverage** of those frames (which cells of the table it could see, could not see, or saw hidden) and zero or more
``Observation`` objects.  ``docs/distributed-perception.md`` is the normative description.

Conventions
-----------
* Times are **match-clock seconds** (``acquisition_time_s``): the instant the image was exposed, in the same
  clock as the robot's sensors (simulator: frame metadata; hardware: see the documentation, "Clock").
* Positions are in the **world frame** (metres, origin at the table centre, +X away from the audience, +Y towards
  the yellow side, +Z up).  Yaw is about +Z; ``yaw_period_rad`` says whether it is defined modulo 2π or π.
* ``covariance`` is the 3×3 covariance of (x, y, yaw), world axes.  Unknown yaw: ``yaw_rad`` null, yaw terms 0.
* ``valid`` false: detected but not usable (``validity`` gives why); ``position_m`` is then **null**.

Identity (schema 2)
-------------------
``kind`` is the physical category only (``robot``, ``pami``, ``stone``, ``construction``, ``unknown``).  Who the
object belongs to is **absolute**, never relative to the beacon's team: ``identity = {"object_id": "blue/robot",
"team": "blue", "marker": {"family": "aruco_4x4_50", "id": 1}}``.  A consumer derives "own" or "opponent" by
comparing ``identity.team`` with its own team.  Stones: ``object_id`` null, ``team`` null.

Beacon restarts
---------------
``beacon_id`` is the stable name of the beacon computer; ``boot_id`` is a random id drawn at each process start
and ``boot_started_s`` the match time of that start (null until the clock is known).  ``sequence`` counts batches
**within a boot**.  A receiver orders boots by ``boot_started_s`` and, inside a boot, batches by ``sequence``.

Coverage
--------
``coverage`` describes what the analysed frames could see at ``height_m`` (robot plate height): a grid over the
table, ``cell_m`` square cells, ``nx`` × ``ny`` cells from (``x0``, ``y0``), row-major (y outer), each cell
``0`` not visible (outside the image or too far to detect), ``1`` visible, ``2`` occluded (in view, but hidden by a
detected object or a masked part of the image).  Run-length encoded as ``[[value, count], ...]``.

Wire formats
------------
* JSON  : ``b"BOB2" | HMAC-SHA256(team key, body) | body (UTF-8 JSON)``;
* compact: ``b"BOC2" | HMAC-SHA256(team key, body)[:16] | body (binary, ``beacons.compact``)``.
The key is per team, provisioned out of band.  A packet with another team's key, another team name or an unknown
schema is rejected: a team never consumes the other team's beacons, even on a shared network.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import math
from dataclasses import asdict, dataclass, field

SCHEMA = "beacon-observation/2"
MAGIC = b"BOB2"
MAGIC_COMPACT = b"BOC2"
MAX_DATAGRAM = 60_000
KINDS = ("robot", "pami", "stone", "construction", "unknown")
TEAMS = ("yellow", "blue")
STATES = ("starting", "ok", "degraded", "no_camera", "stopping")
VALIDITY = ("ok", "too_small", "no_upward_solution", "reprojection", "ambiguous", "not_applicable", "rejected")
CELL_NOT_VISIBLE, CELL_VISIBLE, CELL_OCCLUDED = 0, 1, 2


class ContractError(ValueError):
    pass


def robot_identity(team, marker_id, family="aruco_4x4_50"):
    return {"object_id": f"{team}/robot", "team": team, "marker": {"family": family, "id": int(marker_id)}}


@dataclass
class Observation:
    kind: str                         # one of KINDS
    acquisition_time_s: float         # match clock, exposure instant
    position_m: list | None           # [x, y, z] world frame; None when not valid
    covariance: list                  # 3x3 (x, y, yaw), world axes
    yaw_rad: float | None = None
    yaw_period_rad: float = 2 * math.pi
    identity: dict = field(default_factory=dict)   # {"object_id", "team", "marker": {"family", "id"}}
    valid: bool = True
    validity: str = "ok"
    quality: dict = field(default_factory=dict)    # detector-specific (side_px, reprojection_px, ...)
    source: dict = field(default_factory=dict)     # {"camera_id", "calibration_id", "frame_sequence"}
    obs_id: str = ""
    frame: str = "world"

    @property
    def team(self):
        return self.identity.get("team")

    @property
    def sigma_xy(self):
        c = self.covariance
        return math.sqrt(max(c[0][0], c[1][1], 0.0))

    @property
    def sigma_yaw(self):
        return math.sqrt(max(self.covariance[2][2], 0.0))


@dataclass
class BeaconStatus:
    state: str = "starting"           # one of STATES
    frames_received: int = 0          # from the camera since this boot
    frames_processed: int = 0
    frames_skipped: int = 0           # received but not analysed (processor busy, acquisition decimation)
    last_frame_time_s: float | None = None
    processing_ms_last: float | None = None
    processing_ms_mean: float | None = None
    clock: str = "match_clock"        # how acquisition_time_s is obtained ("match_clock" in simulation)
    detail: str = ""


@dataclass
class ObservationBatch:
    team: str
    beacon_id: str                    # stable identity of the beacon computer, e.g. "yellow-central"
    camera_id: str
    sequence: int                     # per boot, +1 per batch (gaps = lost batches)
    publish_time_s: float | None      # beacon's estimate of the match clock at sending time
    status: BeaconStatus
    analysed: dict                    # {"frames": n, "first_time_s", "last_time_s", "kinds": [...]}
    observations: list                # [Observation]
    diag: dict = field(default_factory=dict)   # diagnostics only (simulation timing), never needed by consumers
    boot_id: str = ""
    boot_started_s: float | None = None
    coverage: dict | None = None      # see module docstring
    dropped: int = 0                  # observations not sent (priority / size budget), so the consumer knows
    schema: str = SCHEMA


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def validate(batch: ObservationBatch):
    if batch.schema != SCHEMA:
        raise ContractError(f"unknown schema {batch.schema!r}")
    if batch.team not in TEAMS:
        raise ContractError("invalid team")
    if not isinstance(batch.sequence, int) or batch.sequence < 0:
        raise ContractError("invalid sequence")
    if not isinstance(batch.boot_id, str) or not batch.boot_id:
        raise ContractError("missing boot_id")
    if batch.boot_started_s is not None and not _finite(batch.boot_started_s):
        raise ContractError("invalid boot_started_s")
    if batch.status.state not in STATES:
        raise ContractError("invalid status state")
    for o in batch.observations:
        if o.kind not in KINDS:
            raise ContractError(f"invalid kind {o.kind!r}")
        if o.frame != "world":
            raise ContractError("observations must be in the world frame")
        if not _finite(o.acquisition_time_s):
            raise ContractError("invalid observation time")
        if o.valid:
            if o.position_m is None or len(o.position_m) != 3 or not all(_finite(v) for v in o.position_m):
                raise ContractError("a valid observation needs a finite position")
        elif o.position_m is not None:
            raise ContractError("an invalid observation has no position")
        if len(o.covariance) != 3 or any(len(r) != 3 or not all(_finite(v) for v in r) for r in o.covariance):
            raise ContractError("invalid covariance")
        if o.yaw_rad is not None and not _finite(o.yaw_rad):
            raise ContractError("invalid yaw")
        team = o.identity.get("team")
        if team is not None and team not in TEAMS:
            raise ContractError("invalid identity team")
    if batch.coverage is not None:
        c = batch.coverage
        try:
            cells = sum(int(n) for _, n in c["rle"])
            if cells != int(c["nx"]) * int(c["ny"]) or not all(v in (0, 1, 2) for v, _ in c["rle"]):
                raise ContractError("inconsistent coverage grid")
        except (KeyError, TypeError, ValueError) as exc:
            raise ContractError(f"malformed coverage: {exc}") from exc
    return batch


def to_json(batch: ObservationBatch) -> bytes:
    return json.dumps(asdict(batch), separators=(",", ":"), allow_nan=False).encode()


def from_dict(data: dict) -> ObservationBatch:
    try:
        status = BeaconStatus(**data["status"])
        observations = [Observation(**o) for o in data["observations"]]
        batch = ObservationBatch(data["team"], data["beacon_id"], data["camera_id"], data["sequence"],
                                 data["publish_time_s"], status, data["analysed"], observations,
                                 data.get("diag", {}), data["boot_id"], data.get("boot_started_s"),
                                 data.get("coverage"), int(data.get("dropped", 0)), data["schema"])
    except (KeyError, TypeError) as exc:
        raise ContractError(f"malformed batch: {exc}") from exc
    return validate(batch)


def encode(batch: ObservationBatch, key: bytes, compact=False) -> bytes:
    validate(batch)
    if compact:
        from .compact import pack
        body = pack(batch)
        packet = MAGIC_COMPACT + hmac.new(key, body, hashlib.sha256).digest()[:16] + body
    else:
        body = to_json(batch)
        packet = MAGIC + hmac.new(key, body, hashlib.sha256).digest() + body
    if len(packet) > MAX_DATAGRAM:
        raise ContractError("batch too large for one datagram")
    return packet


def peek(packet: bytes) -> dict | None:
    """Unauthenticated header read (network emulator outage windows, diagnostics; never trusted)."""
    if packet.startswith(MAGIC):
        try:
            return json.loads(packet[36:])
        except ValueError:
            return None
    if packet.startswith(MAGIC_COMPACT):
        from .compact import peek_header
        return peek_header(packet[20:])
    if packet.startswith(b"BRP2"):                       # consumer report (beacons.receiver)
        try:
            return json.loads(packet[20:])
        except ValueError:
            return None
    return None


def decode(packet: bytes, key: bytes, team: str) -> ObservationBatch:
    if packet.startswith(MAGIC_COMPACT) and len(packet) > 20:
        mac, body = packet[4:20], packet[20:]
        if not hmac.compare_digest(mac, hmac.new(key, body, hashlib.sha256).digest()[:16]):
            raise ContractError("authentication failed")
        from .compact import unpack
        batch = validate(unpack(body))
    elif packet.startswith(MAGIC) and len(packet) > 36:
        mac, body = packet[4:36], packet[36:]
        if not hmac.compare_digest(mac, hmac.new(key, body, hashlib.sha256).digest()):
            raise ContractError("authentication failed")
        try:
            data = json.loads(body)
        except ValueError as exc:
            raise ContractError("invalid JSON") from exc
        batch = from_dict(data)
    else:
        raise ContractError("not a beacon packet")
    if batch.team != team:
        raise ContractError("batch of another team")
    return batch


def isotropic_covariance(sigma_xy, sigma_yaw=None):
    s2 = float(sigma_xy) ** 2
    y2 = 0.0 if sigma_yaw is None else float(sigma_yaw) ** 2
    return [[s2, 0.0, 0.0], [0.0, s2, 0.0], [0.0, 0.0, y2]]


# ---------------------------------------------------------------------------------------------- coverage grid
def rle(values):
    out = []
    for v in values:
        if out and out[-1][0] == v:
            out[-1][1] += 1
        else:
            out.append([int(v), 1])
    return out


def unrle(pairs):
    out = []
    for v, n in pairs:
        out.extend([int(v)] * int(n))
    return out


def coverage_cell(coverage, x, y):
    """Cell value at world (x, y), or None outside the grid.  Decodes lazily and caches on the dict."""
    cells = coverage.get("_cells")
    if cells is None:
        cells = coverage["_cells"] = unrle(coverage["rle"])
    i = math.floor((x - coverage["x0"]) / coverage["cell_m"])
    j = math.floor((y - coverage["y0"]) / coverage["cell_m"])
    if not (0 <= i < coverage["nx"] and 0 <= j < coverage["ny"]):
        return None
    return cells[j * coverage["nx"] + i]
