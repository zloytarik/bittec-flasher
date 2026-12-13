import base64
import json
import math
import re
import time
import zlib
from pathlib import Path
from pymavlink import mavutil

RO_PATTERNS = [
    r"^SYSID_SW_(MREV|TYPE)$", r"^FORMAT_VERSION$", r"^STAT_", r"_DEVID$",
    r"_DEV_ID\d*$", r"^INS_(ACC|GYR)\d*_ID$", r"^COMPASS_PRIO\d*_ID$",
    r"^COMPASS_EXTERN\d*$", r"^MIS_TOTAL$", r"^FENCE_TOTAL$", r"^RALLY_TOTAL$",
    r"^BRD_BOOT_COUNT$", r"^BARO\d*_GND_(PRESS|TEMP)$", r"^INS_.*_CALTEMP$",
    r"^SIM_", r"^LOG_FILE_",
]
CALIB_PATTERNS = [
    r"^INS_ACC", r"^INS_GYR", r"^INS_TCAL",
    r"^COMPASS_(OFS|DIA|ODI|MOT|SCALE|DEC|USE|ORIENT|CAL_)",
    r"^ARSPD\d*_OFFSET$", r"^AHRS_TRIM_",
]
RO_RE = [re.compile(p, re.IGNORECASE) for p in RO_PATTERNS]
CALIB_RE = [re.compile(p, re.IGNORECASE) for p in CALIB_PATTERNS]
SERVO_RE = re.compile(r"^SERVO\d*_", re.IGNORECASE)
VER_BIN_RE = re.compile(rb"Ardu(?:Plane|Copter|Rover|Sub|Tracker|Heli)\s+V([0-9]+\.[0-9]+\.[0-9]+[^\x00]{0,20})\(([0-9a-fA-F]{7,10})\)")

def classify_param(name: str) -> str:
    n = name.strip().upper()
    if any(rx.search(n) for rx in RO_RE):
        return "readonly"
    if any(rx.search(n) for rx in CALIB_RE):
        return "calib"
    if SERVO_RE.match(n):
        return "servo"
    return "main"

def parse_param_file_raw(path: Path) -> dict[str, float]:
    out: dict[str, float] = {}
    for raw in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = raw.strip()
        if not line or line.startswith(("#", ";", "//")):
            continue
        parts = re.split(r"[\s,;]+", line)
        if len(parts) < 2:
            continue
        name = parts[0].strip().upper()
        if not re.match(r"^[A-Z0-9_]+$", name):
            continue
        try:
            out[name] = float(parts[1])
        except ValueError:
            continue
    return out

def _hex_to_bytes(path: Path) -> bytes:
    buf = bytearray()
    for raw in path.read_text(encoding="ascii", errors="ignore").splitlines():
        s = raw.strip()
        if not s.startswith(":") or len(s) < 11:
            continue
        try:
            b = bytes.fromhex(s[1:])
            if len(b) >= 5 and b[3] == 0x00:
                buf.extend(b[4:4 + b[0]])
        except ValueError:
            continue
    return bytes(buf)

def inspect_firmware_file(fw_path: Path | None) -> dict:
    if not fw_path or not fw_path.is_file():
        return {"present": False, "file_name": "", "board_id": None, "git_hash": "", "version": ""}
    ext = fw_path.suffix.lower()
    board_id, git_hash, version = None, "", ""
    raw_img = b""
    if ext == ".apj":
        data = json.loads(fw_path.read_text(encoding="utf-8"))
        board_id = data.get("board_id")
        git_hash = str(data.get("git_identity") or "").strip().lower()
        if data.get("image"):
            try:
                raw_img = zlib.decompress(base64.b64decode(data["image"]))
            except Exception:
                raw_img = b""
    elif ext == ".bin":
        raw_img = fw_path.read_bytes()
    elif ext == ".hex":
        raw_img = _hex_to_bytes(fw_path)
    if raw_img:
        m = VER_BIN_RE.search(raw_img)
        if m:
            version = m.group(1).decode("ascii", errors="ignore").strip()
            if not git_hash:
                git_hash = m.group(2).decode("ascii", errors="ignore").strip().lower()
    return {"present": True, "file_name": fw_path.name, "board_id": board_id, "git_hash": git_hash[:8], "version": version}

def fetch_fc_firmware_info(conn, timeout: float = 3.5) -> dict:
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0,
    )
    try:
        conn.mav.autopilot_version_request_send(conn.target_system, conn.target_component)
    except Exception:
        pass
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = conn.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=0.4)
        if msg is None:
            continue
        v = int(getattr(msg, "flight_sw_version", 0))
        ver = f"{(v >> 24) & 0xFF}.{(v >> 16) & 0xFF}.{(v >> 8) & 0xFF}" if v else ""
        custom = bytes(getattr(msg, "flight_custom_version", b"")).decode("ascii", errors="ignore").strip("\x00").strip().lower()
        bv = int(getattr(msg, "board_version", 0))
        bid = (bv >> 16) & 0xFFFF if bv else None
        return {"present": True, "board_id": bid, "git_hash": custom[:8], "version": ver}
    return {"present": False, "board_id": None, "git_hash": "", "version": ""}

def compare_firmware(file_info: dict, fc_info: dict) -> dict:
    if not file_info.get("present"):
        status = "no_file"
    elif not fc_info.get("present") or not fc_info.get("git_hash"):
        status = "fc_unknown"
    elif not file_info.get("git_hash"):
        status = "file_unknown"
    else:
        git_ok = file_info["git_hash"][:8] == fc_info["git_hash"][:8]
        fb, cb = file_info.get("board_id"), fc_info.get("board_id")
        board_ok = (not fb) or (not cb) or (int(fb) == int(cb))
        status = "match" if (git_ok and board_ok) else "mismatch"
    return {"status": status, "file": file_info, "fc": fc_info}

def compare_params(file_params: dict[str, float], fc_params: dict[str, tuple[float, int]]) -> dict:
    fc_map = {k.strip().upper(): float(v[0] if isinstance(v, (tuple, list)) else v) for k, v in fc_params.items()}
    rows = []
    counts = {c: {"diff": 0, "same": 0, "missing_fc": 0} for c in ("main", "servo", "calib", "readonly")}
    for name, fval in sorted(file_params.items()):
        key = name.strip().upper()
        cat = classify_param(key)
        if key not in fc_map:
            status, cval = "missing_fc", None
        else:
            cval = fc_map[key]
            status = "same" if math.isclose(cval, float(fval), rel_tol=1e-5, abs_tol=1e-4) else "diff"
        counts[cat][status] += 1
        rows.append({"name": key, "category": cat, "status": status, "fc_val": cval, "file_val": float(fval)})
    order = {"diff": 0, "missing_fc": 1, "same": 2}
    rows.sort(key=lambda r: (order[r["status"]], r["name"]))
    return {"rows": rows, "counts": counts, "total_file": len(file_params), "total_fc": len(fc_map)}

def format_log_report(fw_cmp: dict, p_cmp: dict | None, lang: str = "ua") -> list[str]:
    en = (lang == "en")
    lines = ["[COMPARE] ===================="]
    st = fw_cmp["status"]
    fi, ci = fw_cmp["file"], fw_cmp["fc"]
    fw_msg = {
        "match": "Firmware MATCHES (FC = Reference file on PC)" if en else "Прошивки ЗБІГАЮТЬСЯ (польотник = еталонний файл на ПК)",
        "mismatch": "Firmware DOES NOT MATCH (FC != Reference file on PC)" if en else "Прошивки НЕ ЗБІГАЮТЬСЯ (польотник != еталонний файл на ПК)",
        "no_file": "Reference firmware file on PC not selected" if en else "Еталонний файл прошивки на ПК не обрано",
        "fc_unknown": "Could not read firmware version from FC" if en else "Не вдалося зчитати версію прошивки з польотника",
        "file_unknown": "Could not extract git hash from reference file" if en else "Не вдалося визначити git-хеш з еталонного файлу",
    }[st]
    lines.append(f"[COMPARE] {fw_msg}")
    lines.append(
        f"[COMPARE] {'FC (onboard)' if en else 'Прошивка на польотнику'}: "
        f"ver={ci.get('version') or '?'} | git={ci.get('git_hash') or '?'} | board_id={ci.get('board_id')}"
    )
    lines.append(
        f"[COMPARE] {'Reference file (PC)' if en else 'Еталонний файл (на ПК)'}: "
        f"{fi.get('file_name') or '-'} | ver={fi.get('version') or '?'} | git={fi.get('git_hash') or '?'} | board_id={fi.get('board_id')}"
    )
    if p_cmp:
        c = p_cmp["counts"]
        same_all = sum(v["same"] for v in c.values())
        pf_name = p_cmp.get("file_name") or ""
        if pf_name:
            lines.append(f"[COMPARE] {'Reference params (PC)' if en else 'Еталон параметрів (файл на ПК)'}: {pf_name}")
        lines.append(
            f"[COMPARE] {'Parameters' if en else 'Параметри'}: "
            f"{'Main diff' if en else 'Основні відмінності'}={c['main']['diff']}, "
            f"SERVO*={c['servo']['diff']}, "
            f"{'Calib' if en else 'Калібровки'}={c['calib']['diff']}, "
            f"{'Read-Only' if en else 'Незмінні'}={c['readonly']['diff']}, "
            f"{'Missing on FC' if en else 'Відсутні на польотнику'}={sum(v['missing_fc'] for v in c.values())}, "
            f"{'Identical' if en else 'Однакові'}={same_all}"
        )
        for cat, title in (
            ("main", "MAIN DIFF" if en else "ОСНОВНІ ВІДМІННОСТІ"),
            ("servo", "SERVO* DIFF" if en else "СЕРВОПРИВОДИ (SERVO*)"),
            ("calib", "CALIBRATION DIFF" if en else "КАЛІБРОВКИ (ACC/GYR/COMPASS)"),
            ("readonly", "READ-ONLY / FIXED" if en else "НЕЗМІННІ / СЛУЖБОВІ"),
        ):
            diffs = [r for r in p_cmp["rows"] if r["category"] == cat and r["status"] != "same"]
            if diffs:
                lines.append(f"[COMPARE] --- {title} ({len(diffs)}) ---")
                for r in diffs[:25]:
                    fv = "N/A" if r["fc_val"] is None else f"{r['fc_val']:g}"
                    lbl_fc = "FC" if en else "Польотник"
                    lbl_ref = "Ref" if en else "Еталон"
                    lines.append(f"[COMPARE]   {r['name']}: {lbl_fc}={fv} | {lbl_ref}={r['file_val']:g}")
                if len(diffs) > 25:
                    lines.append(f"[COMPARE]   ... (+{len(diffs) - 25} {'more' if en else 'ще'})")
    lines.append("[COMPARE] ====================")
    return lines
