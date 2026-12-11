"""Per-conversation retry circuit breaker shared by the post-call hooks (writers) and the guard (reader).

Contract: `<state_dir>/<sha12(conversation_id)>.json` = `{"signature", "script_hash", "count", "last_ts"}`
  - state_dir   : `$CAD_RETRY_STATE_DIR` or `/tmp/cad_jobs/.retry_state`
  - signature   : opaque, stable failure signature from `mcp_failure_report` (same failure => same string)
  - script_hash : `script_fingerprint(script)` = executed script + runpy targets + resolvable local imports
  - count       : consecutive Fusion execution failures (fail/timeout, never guard blocks) with this
                  exact (signature, script_hash); any other failure restarts at 1
  - last_ts     : epoch seconds of the last recorded failure; state older than STALE_AFTER_S is ignored

Writers: `record_failure()` after a failed/timed-out execution; `record_success()` after a successful
execution (clears state only when the succeeding script_hash matches). Warn when count >= WARN_AT.
Reader: `blocking_state()` -> state when the incoming script is unchanged and count >= BLOCK_AT
(i.e. the call would be the 3rd identical attempt).
"""
import ast
import hashlib
import json
import os
import re
import time

DEFAULT_STATE_DIR = "/tmp/cad_jobs/.retry_state"
DEFAULT_JOBS_DIR = "/tmp/cad_jobs"
TRUSTED_SCRIPTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
STALE_AFTER_S = 6 * 3600
WARN_AT = 2
BLOCK_AT = 2
MAX_FINGERPRINT_FILES = 48

_JOB_PATH_RE = re.compile(r"""["']((?:/private)?/tmp/cad_jobs/[^"'\n]+?\.py)["']""")
_SYS_PATH_RE = re.compile(r"""sys\.path\.(?:insert\(\s*-?\d+\s*,|append\()\s*["']([^"'\n]+)["']""")


def state_dir() -> str:
    return os.environ.get("CAD_RETRY_STATE_DIR") or DEFAULT_STATE_DIR


def conversation_id(payload: dict) -> str:
    if not isinstance(payload, dict):
        return ""
    for key in ("conversation_id", "conversationId", "session_id", "sessionId"):
        val = payload.get(key)
        if val:
            return str(val)
    return ""


def sha12(text: str) -> str:
    return hashlib.sha256(str(text).encode("utf-8")).hexdigest()[:12]


def state_path(conv_id: str) -> str:
    return os.path.join(state_dir(), f"{sha12(conv_id)}.json")


def _read_text(path: str):
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except Exception:
        return None


def _import_specs(src: str) -> list:
    """(level, dotted module, imported names) for every import statement."""
    try:
        tree = ast.parse(src)
    except Exception:
        return []
    specs = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            specs.extend((0, a.name, ()) for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            specs.append((node.level or 0, node.module or "", tuple(a.name for a in node.names if a.name != "*")))
    return specs


def _module_files(base: str, dotted: str) -> list:
    """Existing files for each package level of `dotted` under `base` (`a.py` or `a/__init__.py`, then `a/b...`)."""
    files, cur = [], base
    for part in [p for p in dotted.split(".") if p]:
        mod_file = os.path.join(cur, f"{part}.py")
        pkg_init = os.path.join(cur, part, "__init__.py")
        if os.path.isfile(mod_file):
            files.append(mod_file)
            break
        if not os.path.isfile(pkg_init):
            break
        files.append(pkg_init)
        cur = os.path.join(cur, part)
    return files


def _is_under(path: str, roots: list) -> bool:
    return any(path == r or path.startswith(r + os.sep) for r in roots)


def script_fingerprint(script: str, jobs_dir: str = DEFAULT_JOBS_DIR, trusted_dir: str = TRUSTED_SCRIPTS_DIR) -> str:
    """16-hex digest over the script plus every local job file it can execute (runpy targets, imported helpers).

    Only files under `jobs_dir` are recursively AST-parsed; files under `trusted_dir` (the SDK itself)
    are fingerprinted by `(st_mtime_ns, st_size)` without parsing the 30k-line SDK AST on every call!
    """
    jobs_real = os.path.realpath(jobs_dir)
    trusted_real = os.path.realpath(trusted_dir)
    allowed_roots = [jobs_real, trusted_real]
    base_dirs = [jobs_real, os.path.join(jobs_real, "parts"), trusted_real]
    entries = {"<script>": hashlib.sha256(str(script or "").encode("utf-8")).hexdigest()}
    queue = [("<script>", str(script or ""), None)]
    seen = set()
    while queue and len(seen) < MAX_FINGERPRINT_FILES:
        label, src, src_dir = queue.pop(0)
        if label in seen:
            continue
        seen.add(label)
        search = list(base_dirs)
        if src_dir:
            search.insert(0, src_dir)
        for lit in _SYS_PATH_RE.findall(src):
            lit_real = os.path.realpath(os.path.expanduser(lit))
            if _is_under(lit_real, allowed_roots):
                search.append(lit_real)
        candidates = [os.path.realpath(p) for p in _JOB_PATH_RE.findall(src)]
        for level, dotted, names in _import_specs(src):
            if level:
                if not src_dir:
                    continue
                base = src_dir
                for _ in range(level - 1):
                    base = os.path.dirname(base)
                bases = [base]
            else:
                bases = search
            for d in bases:
                found = _module_files(d, dotted) if dotted else []
                pkg_dir = os.path.join(d, *dotted.split(".")) if dotted else d
                for name in names:
                    found += _module_files(pkg_dir, name)
                if found:
                    candidates.extend(os.path.realpath(f) for f in found)
                    break
        for cand in candidates:
            if cand in seen or cand in entries or not _is_under(cand, allowed_roots):
                continue
            if _is_under(cand, [trusted_real]) and not _is_under(cand, [jobs_real]):
                try:
                    st = os.stat(cand)
                    entries[cand] = f"SDK:{st.st_mtime_ns}:{st.st_size}"
                except OSError:
                    entries[cand] = "MISSING"
                seen.add(cand)
                continue
            text = _read_text(cand)
            entries[cand] = "MISSING" if text is None else hashlib.sha256(text.encode("utf-8")).hexdigest()
            if text is not None:
                queue.append((cand, text, os.path.dirname(cand)))
    blob = "\n".join(f"{k}\0{v}" for k, v in sorted(entries.items()))
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()[:16]


def read_state(conv_id: str, now: float = None) -> dict:
    """Valid, fresh state dict or None."""
    if not conv_id:
        return None
    try:
        with open(state_path(conv_id), encoding="utf-8") as fh:
            st = json.load(fh)
    except Exception:
        return None
    if not (
        isinstance(st, dict)
        and isinstance(st.get("signature"), str)
        and isinstance(st.get("script_hash"), str)
        and isinstance(st.get("count"), int)
        and not isinstance(st.get("count"), bool)
        and isinstance(st.get("last_ts"), (int, float))
    ):
        return None
    now = time.time() if now is None else now
    if now - float(st["last_ts"]) > STALE_AFTER_S:
        return None
    return st


def _write_state(conv_id: str, st: dict) -> None:
    d = state_dir()
    os.makedirs(d, exist_ok=True)
    path = state_path(conv_id)
    tmp = f"{path}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(st, fh)
    os.replace(tmp, path)


def record_failure(conv_id: str, signature: str, script_hash: str, now: float = None) -> dict:
    """Record a Fusion execution failure; returns the new state (count is consecutive identical failures)."""
    if not conv_id or not signature or not script_hash:
        return {}
    now = time.time() if now is None else now
    prev = read_state(conv_id, now=now)
    same = bool(prev) and prev["signature"] == signature and prev["script_hash"] == script_hash
    st = {
        "signature": str(signature),
        "script_hash": str(script_hash),
        "count": (prev["count"] + 1) if same else 1,
        "last_ts": float(now),
    }
    try:
        _write_state(conv_id, st)
    except Exception:
        return st
    return st


def record_success(conv_id: str, script_hash: str) -> None:
    """Clear state when the previously failing script (same hash) now succeeds."""
    st = read_state(conv_id)
    if st and st["script_hash"] == script_hash:
        try:
            os.remove(state_path(conv_id))
        except OSError:
            pass


def should_warn(st: dict) -> bool:
    return bool(st) and int(st.get("count", 0)) >= WARN_AT


def blocking_state(conv_id: str, script_hash: str, now: float = None) -> dict:
    """State when this call would be the 3rd+ identical attempt after identical failures, else None."""
    st = read_state(conv_id, now=now)
    if st and st["script_hash"] == script_hash and st["count"] >= BLOCK_AT:
        return st
    return None


PART_COMPILE_MAX_FAILS = 3


def _part_budget_path(conv_id: str) -> str:
    return os.path.join(state_dir(), f"{sha12(conv_id)}.parts.json")


def _read_part_budget(conv_id: str, now: float = None) -> dict:
    if not conv_id:
        return {}
    try:
        with open(_part_budget_path(conv_id), encoding="utf-8") as fh:
            data = json.load(fh)
    except Exception:
        return {}
    if not isinstance(data, dict):
        return {}
    now_t = time.time() if now is None else now
    if now_t - float(data.get("_ts", now_t)) > STALE_AFTER_S:
        return {}
    return data


def record_part_compile_attempt(conv_id: str, part_name: str, ok: bool, now: float = None) -> dict:
    """Track consecutive failed `compile_part()` attempts per `(conversation_id, part_name)`; resets on success."""
    pkey = str(part_name or "").strip().lower()
    if not conv_id or not pkey:
        return {}
    now_t = time.time() if now is None else now
    data = _read_part_budget(conv_id, now=now_t)
    counts = data.get("counts") if isinstance(data.get("counts"), dict) else {}
    if ok:
        counts.pop(pkey, None)
    else:
        counts[pkey] = int(counts.get(pkey, 0)) + 1
    out = {"_ts": float(now_t), "counts": counts}
    try:
        d = state_dir()
        os.makedirs(d, exist_ok=True)
        path = _part_budget_path(conv_id)
        tmp = f"{path}.{os.getpid()}.tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(out, fh)
        os.replace(tmp, path)
    except Exception:
        pass
    return {"part": pkey, "fail_count": int(counts.get(pkey, 0))}


def part_compile_blocked(conv_id: str, part_name: str, *, max_fails: int = PART_COMPILE_MAX_FAILS, now: float = None) -> dict:
    """Return blocking info dict when `(conv_id, part_name)` has hit `max_fails` consecutive compile failures, else None."""
    pkey = str(part_name or "").strip().lower()
    if not conv_id or not pkey:
        return None
    data = _read_part_budget(conv_id, now=now)
    counts = data.get("counts") if isinstance(data.get("counts"), dict) else {}
    cnt = int(counts.get(pkey, 0))
    if cnt >= int(max_fails):
        return {"part": pkey, "fail_count": cnt, "max_fails": int(max_fails)}
    return None
