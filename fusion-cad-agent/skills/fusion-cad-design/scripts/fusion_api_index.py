"""Name index built from Fusion's bundled Python API stubs (`adsk/defs/adsk/{core,fusion}.py`).

Used by failure hints (`mcp_failure_report.py`) for close-match member suggestions and
member-owner lookups on `AttributeError: 'X' object has no attribute 'y'`. Cached as JSON
keyed by stub mtimes; returns an empty index when the stubs are not installed.
"""
import ast
import difflib
import glob
import json
import os

STUB_MODULES = ("core", "fusion")
CACHE_PATH = os.path.expanduser("~/.cache/fusion-cad/fusion_api_index.json")
INDEX_VERSION = 2


def _candidate_stub_dirs() -> list:
    base = os.path.expanduser("~/Library/Application Support/Autodesk")
    dirs = [os.path.join(base, "Autodesk Fusion 360", "API", "Python", "defs", "adsk")]
    dirs += sorted(
        glob.glob(os.path.join(glob.escape(base), "webdeploy", "production", "*", "Autodesk Fusion.app", "Contents", "Api", "Python", "packages", "adsk", "defs", "adsk")),
        key=lambda d: os.path.getmtime(d) if os.path.exists(d) else 0,
        reverse=True,
    )
    return dirs


def find_stub_dir() -> str:
    for d in _candidate_stub_dirs():
        if all(os.path.isfile(os.path.join(d, f"{m}.py")) for m in STUB_MODULES):
            return d
    return ""


def _extract_base_name(node: ast.AST) -> str:
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    if isinstance(node, ast.Subscript):
        return _extract_base_name(node.value)
    return ""


def _build(stub_dir: str) -> dict:
    props, methods, enum_members = set(), {}, set()
    own_members, class_bases = {}, {}
    for mod in STUB_MODULES:
        with open(os.path.join(stub_dir, f"{mod}.py"), encoding="utf-8") as fh:
            tree = ast.parse(fh.read())
        for cls in tree.body:
            if not isinstance(cls, ast.ClassDef):
                continue
            members = own_members.setdefault(cls.name, set())
            bases = class_bases.setdefault(cls.name, [])
            for b in cls.bases:
                bname = _extract_base_name(b)
                if bname and bname not in bases:
                    bases.append(bname)
            for item in cls.body:
                if isinstance(item, ast.FunctionDef):
                    if item.name.startswith("_"):
                        continue
                    decos = [ast.unparse(d) for d in item.decorator_list]
                    members.add(item.name)
                    if "property" in decos:
                        props.add(item.name)
                    elif not any(d.endswith(".setter") for d in decos):
                        methods.setdefault(item.name, set()).add(cls.name)
                elif isinstance(item, (ast.Assign, ast.AnnAssign)):
                    for tgt in (item.targets if isinstance(item, ast.Assign) else [item.target]):
                        if isinstance(tgt, ast.Name) and not tgt.id.startswith("_"):
                            enum_members.add(tgt.id)
                            members.add(tgt.id)

    resolved_cache = {}

    def _resolve_members(cname: str, visiting: set) -> set:
        if cname in resolved_cache:
            return resolved_cache[cname]
        if cname in visiting:
            return set(own_members.get(cname, ()))
        visiting.add(cname)
        mems = set(own_members.get(cname, ()))
        for bname in class_bases.get(cname, ()):
            if bname in own_members:
                mems.update(_resolve_members(bname, visiting))
        visiting.discard(cname)
        resolved_cache[cname] = mems
        return mems

    class_members = {c: sorted(_resolve_members(c, set())) for c in own_members}
    own_class_members = {c: sorted(m) for c, m in own_members.items()}
    return {
        "version": INDEX_VERSION,
        "properties": sorted(props),
        "enum_members": sorted(enum_members),
        "classes": sorted(class_members),
        "methods": {k: sorted(v) for k, v in sorted(methods.items())},
        "class_members": class_members,
        "own_class_members": own_class_members,
    }


def _stub_key(stub_dir: str) -> list:
    return [stub_dir] + [os.path.getmtime(os.path.join(stub_dir, f"{m}.py")) for m in STUB_MODULES]


_MEMO = {}


def load_index(stub_dir: str = None, cache_path: str = CACHE_PATH) -> dict:
    stub_dir = stub_dir if stub_dir is not None else find_stub_dir()
    if not stub_dir:
        return {}
    memo_key = (stub_dir, cache_path)
    if memo_key in _MEMO:
        return _MEMO[memo_key]
    key = _stub_key(stub_dir)
    try:
        with open(cache_path, encoding="utf-8") as fh:
            cached = json.load(fh)
        if cached.get("version") == INDEX_VERSION and cached.get("key") == key:
            _MEMO[memo_key] = cached
            return cached
    except Exception:
        pass
    try:
        idx = _build(stub_dir)
    except Exception:
        return {}
    idx["key"] = key
    try:
        if os.path.dirname(cache_path):
            os.makedirs(os.path.dirname(cache_path), exist_ok=True)
        tmp = f"{cache_path}.{os.getpid()}.tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(idx, fh)
        os.replace(tmp, cache_path)
    except Exception:
        pass
    _MEMO[memo_key] = idx
    return idx


def suggest_members(class_name: str, attr: str, idx: dict = None, n: int = 3) -> list:
    """Close matches for `attr` among members of `class_name` (falls back to all API member names)."""
    idx = load_index() if idx is None else idx
    pool = idx.get("class_members", {}).get(class_name)
    if not pool:
        pool = sorted(set(idx.get("properties", ())) | set(idx.get("methods", {})))
    exact_ci = [m for m in pool if m.lower() == attr.lower() and m != attr]
    return (exact_ci + [m for m in difflib.get_close_matches(attr, pool, n=n, cutoff=0.6) if m not in exact_ci])[:n]


def owners_of_member(attr: str, idx: dict = None, limit: int = 5) -> list:
    """Classes that actually define `attr` (useful when an agent calls it on the wrong object type)."""
    idx = load_index() if idx is None else idx
    own = idx.get("own_class_members")
    if isinstance(own, dict):
        direct = [c for c, mems in own.items() if attr in mems]
        if direct:
            return direct[:limit]
    return [c for c, mems in idx.get("class_members", {}).items() if attr in mems][:limit]
