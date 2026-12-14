"""PS profile for the isolated XenseSim FemSensor adapter (no Isaac/CUDA imports)."""
import hashlib
import json
from zipfile import BadZipFile
from pathlib import Path
import numpy as np

PADS = ("left_tactile", "right_tactile")
WS_FIXTURE = "Franka xensews"
XG1_FIXTURE = "xense-xg1-umi"
WS_DIGESTS = {
    "3fd053c7046999bce2bbdfc21f9d0fbe09071e3a3d6246c4f682097c469b5b51",
    "2cd8f3b989f70d56965cdf70325f0ab2285986af8c72229253661f61a3948b8b",
}


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1048576), b""):
            h.update(block)
    return h.hexdigest()


CAPTURE_KEYS = ("width_px", "height_px", "width_m", "near_m", "far_m", "hz")
FEM_OPTIONS = ("mesh_size", "render_size", "marker_row_col", "marker_dx_dy_mm", "marker_radius")
ASSET_KEYS = {"fem_file": {"node", "elements"}, "calibrate_file": {"weights", "ref"}}


def _number(value, label, *, positive=False, integer=False):
    valid_type = type(value) is int if integer else type(value) in (int, float)
    if not valid_type or not np.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"set a valid PS {label}")
    return value


def capture_profile(path):
    """Read only the parameters needed by the camera. No model assets required."""
    cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(cfg, dict) or cfg.get("model") != "xenseps":
        raise ValueError("expected a JSON object with model=xenseps")
    if cfg.get("mechanical_fixture", WS_FIXTURE) not in (WS_FIXTURE, XG1_FIXTURE):
        raise ValueError("unknown PS profile mechanical_fixture")
    pads = cfg.get("pads")
    if not isinstance(pads, dict) or any(not isinstance(pads.get(p), dict) for p in PADS):
        raise ValueError("expected PS pads.left_tactile and pads.right_tactile objects")
    for key in CAPTURE_KEYS:
        _number(cfg.get(key), key, positive=True, integer=key in ("width_px", "height_px", "hz"))
    if cfg["near_m"] >= cfg["far_m"]:
        raise ValueError("PS near_m must be smaller than far_m")
    for name in PADS:
        m = np.asarray(pads[name].get("case_from_camera"), dtype=float)
        if (m.shape != (4, 4) or not np.isfinite(m).all()
                or not np.allclose(m[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
                or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6, rtol=0)
                or not np.isclose(np.linalg.det(m[:3, :3]), 1, atol=1e-6, rtol=0)):
            raise ValueError(f"set rigid PS case_from_camera for {name}")
    return cfg


def fem_options(pad):
    options = pad.get("fem_options")
    if not isinstance(options, dict) or set(options) != set(FEM_OPTIONS):
        raise ValueError(f"specify PS fem_options: {', '.join(FEM_OPTIONS)}")
    result = {}
    for key in FEM_OPTIONS:
        value = options[key]
        if key == "marker_radius":
            result[key] = _number(value, key, positive=True, integer=True)
        else:
            if not isinstance(value, (tuple, list)) or len(value) != 2:
                raise ValueError(f"set PS {key} as a two-element array")
            result[key] = tuple(_number(x, key, positive=True, integer=key != "marker_dx_dy_mm")
                                for x in value)
    return result


def profile(path):
    """Check replay configuration and basic asset roles; does not run FemSensor."""
    path = Path(path).resolve()
    cfg = capture_profile(path)
    def num(key):
        return _number(cfg.get(key), key)

    if not cfg["near_m"] <= num("rest_depth_m") <= cfg["far_m"]:
        raise ValueError("PS rest_depth_m must be within camera clipping range")
    lo, hi = num("clip_min_m"), num("clip_max_m")
    if not lo <= 0 <= hi or lo == hi:
        raise ValueError("PS clip interval must include zero and have nonzero width")
    if num("scale") == 0:
        raise ValueError("PS scale must be nonzero")
    _number(cfg.get("nstep"), "nstep", positive=True, integer=True)
    assets, checked = {}, {}
    for pad in PADS:
        fem_options(cfg["pads"][pad])
        assets[pad] = {}
        for role, required in ASSET_KEYS.items():
            value = cfg["pads"][pad].get(role)
            p = (path.parent / value).resolve() if isinstance(value, str) and value else None
            if p is None or not p.is_file() or p.suffix.lower() != ".npz":
                raise ValueError(f"{pad}.{role}: missing PS NPZ ({p})")
            if p not in checked:
                sha = digest(p)
                if sha in WS_DIGESTS or p.name.lower().startswith("g1-ws"):
                    raise ValueError(f"{pad}.{role}: G1-WS asset refused: {p}")
                try:
                    archive = np.load(p, allow_pickle=False)
                except (OSError, ValueError, BadZipFile) as exc:
                    raise ValueError(f"{pad}.{role}: cannot open NPZ {p}: {exc}") from exc
                if not isinstance(archive, np.lib.npyio.NpzFile):
                    raise ValueError(f"{pad}.{role}: expected an NPZ archive")
                with archive:
                    checked[p] = (sha, set(archive.files))
            sha, keys = checked[p]
            if not required <= keys:
                raise ValueError(f"{pad}.{role}: missing NPZ arrays {sorted(required - keys)} in {p}")
            assets[pad][role] = (p, sha)
        if len({v[1] for v in assets[pad].values()}) != 2:
            raise ValueError(f"{pad}: expected distinct FEM and calibration archives")
    return cfg, assets


def profile_id(cfg):
    return hashlib.sha256(json.dumps(cfg, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


CAPTURE_VERSION = 2


def capture_id(cfg):
    """Bind only the geometry and timing needed to reproduce the ray capture."""
    geometry = {key: cfg[key] for key in CAPTURE_KEYS}
    for key in ("width_m", "near_m", "far_m"):
        geometry[key] = float(geometry[key])
    geometry["case_from_camera"] = [np.asarray(cfg["pads"][pad]["case_from_camera"], dtype=float).tolist()
                                    for pad in PADS]
    if cfg.get("mechanical_fixture", WS_FIXTURE) != WS_FIXTURE:
        geometry["mechanical_fixture"] = cfg["mechanical_fixture"]
    return profile_id(dict(model="xenseps", capture_version=CAPTURE_VERSION, **geometry))


def validate_clock(steps, times, physics_dt, hz):
    n = steps.size
    if (hz <= 0 or not n or steps.shape != (n,) or steps.dtype.kind not in "iu" or times.shape != (n,)
            or not np.isfinite(times).all() or not np.isfinite(physics_dt)
            or physics_dt <= 0 or steps[0] < 0 or not (steps[1:] > steps[:-1]).all()
            or not np.allclose(times, steps * physics_dt, atol=1e-9, rtol=0)
            or not np.allclose(np.diff(times), 1 / hz, atol=1e-9, rtol=0)):
        raise ValueError("invalid PS capture clock: steps, physics_dt or sampling interval disagree")
