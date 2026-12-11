"""
Shared, faithful offline fakes for Autodesk Fusion `adsk.core` / `adsk.fusion` objects,
plus a realistic golden `forensic_packet.json` fixture builder.

Keep fakes strictly behavioral (matching real Fusion API contracts) so orchestration tests
exercise real production code paths in `cad_sdk`, `cad_compiler`, `audit_design`, and `cad_parity`.
"""

from __future__ import annotations

import contextlib
import math
import re
import types
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple


class FakeCollection:
    """Generic Fusion-style `.count` / `.item(i)` / `.itemByName(n)` collection."""

    def __init__(self, items: Sequence[Any] = ()):
        self._items: List[Any] = list(items)

    @property
    def count(self) -> int:
        return len(self._items)

    def item(self, index: int) -> Any:
        return self._items[index]

    def itemByName(self, name: str) -> Any:
        for it in self._items:
            if getattr(it, "name", None) == name:
                return it
        return None

    def itemById(self, item_id: str) -> Any:
        for it in self._items:
            if getattr(it, "id", None) == item_id:
                return it
        return None

    def append(self, obj: Any) -> None:
        self._items.append(obj)

    def add(self, obj: Any) -> None:
        self._items.append(obj)

    def __iter__(self):
        return iter(self._items)

    def __len__(self) -> int:
        return len(self._items)

    def __getitem__(self, index: int) -> Any:
        return self._items[index]


class FakeObjectCollection(FakeCollection):
    """Faithful `adsk.core.ObjectCollection` fake matching `adsk/core.py`."""

    @classmethod
    def create(cls) -> "FakeObjectCollection":
        return cls()

    @classmethod
    def createWithArray(cls, array: Sequence[Any]) -> "FakeObjectCollection":
        return cls(array)

    def add(self, item: Any) -> bool:
        self._items.append(item)
        return True

    def contains(self, item: Any) -> bool:
        return item in self._items

    def clear(self) -> bool:
        self._items.clear()
        return True

    def asArray(self) -> List[Any]:
        return list(self._items)

    def find(self, item: Any, startIndex: int = 0) -> int:
        start = max(0, int(startIndex))
        for idx in range(start, len(self._items)):
            if self._items[idx] == item:
                return idx
        return -1

    def removeByItem(self, item: Any) -> bool:
        if item in self._items:
            self._items.remove(item)
            return True
        return False

    def removeByIndex(self, index: int) -> bool:
        if 0 <= index < len(self._items):
            self._items.pop(index)
            return True
        return False


class FakePoint3D:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    @classmethod
    def create(cls, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> "FakePoint3D":
        return cls(x, y, z)


class FakeVector3D:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    @classmethod
    def create(cls, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> "FakeVector3D":
        return cls(x, y, z)

    def normalize(self) -> bool:
        n = math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)
        if n < 1e-12:
            return False
        self.x /= n
        self.y /= n
        self.z /= n
        return True


class FakeBoundingBox3D:
    """Fusion bounding box in cm."""

    def __init__(self, min_cm: Sequence[float], max_cm: Sequence[float]):
        self.minPoint = FakePoint3D(*min_cm)
        self.maxPoint = FakePoint3D(*max_cm)


class FakeMatrix3D:
    def __init__(self, arr: Optional[Sequence[float]] = None):
        self._arr = [float(v) for v in (arr or [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])]

    @classmethod
    def create(cls) -> "FakeMatrix3D":
        return cls()

    def setWithArray(self, arr: Sequence[float]) -> bool:
        self._arr = [float(v) for v in arr]
        return True

    def asArray(self) -> List[float]:
        return list(self._arr)


class FakeAttributes:
    def __init__(self, store: Optional[Dict[tuple, str]] = None):
        self._store: Dict[tuple, str] = dict(store or {})

    def itemByName(self, group: str, name: str):
        v = self._store.get((group, name))
        return types.SimpleNamespace(value=v) if v is not None else None

    def add(self, group: str, name: str, value: str):
        self._store[(group, name)] = str(value)
        return types.SimpleNamespace(value=str(value))


class FakeMaterialProperty:
    def __init__(self, prop_id: str, value: float, units: str = "kg/m^3"):
        self.id = prop_id
        self.value = float(value)
        self.units = str(units)


class FakeMaterial:
    def __init__(
        self,
        name: str,
        density: float = 1200.0,
        *,
        units: Optional[str] = None,
        density_kg_mm3: Optional[float] = None,
    ):
        self.name = name
        if density_kg_mm3 is not None:
            val = float(density_kg_mm3)
            eff_units = "kg/mm^3" if units is None else str(units)
        else:
            val = float(density)
            if units is not None:
                eff_units = str(units)
            elif 0.0 < val < 1e-2:
                eff_units = "kg/mm^3"
            else:
                eff_units = "kg/m^3"
        self.materialProperties = FakeCollection([
            FakeMaterialProperty("structural_Density", val, units=eff_units),
        ])


class FakeDocumentMaterials(FakeCollection):
    def __init__(self, items: Sequence[FakeMaterial] = ()):
        super().__init__(items)
        self.copied: List[tuple] = []

    def addByCopy(self, base_mat: FakeMaterial, new_name: str) -> FakeMaterial:
        base_prop = base_mat.materialProperties.itemById("structural_Density")
        if base_prop is not None:
            base_units = getattr(base_prop, "units", "kg/m^3")
            cloned = FakeMaterial(new_name, base_prop.value, units=base_units)
        else:
            cloned = FakeMaterial(new_name)
        self.append(cloned)
        self.copied.append((base_mat.name, new_name))
        return cloned


class FakeTimelineGroup:
    def __init__(
        self,
        name: str,
        items: Sequence[Any] = (),
        *,
        parent_timeline: Any = None,
        index: int = -1,
    ):
        self.name = name
        self.isGroup = True
        self.isCollapsed = False
        self.parentGroup: Any = None
        self.entity: Any = None
        self.healthState: int = 0
        self.errorOrWarningMessage: str = ""
        self.isDeletable: bool = True
        self.isSuppressed: bool = False
        self.parentTimeline: Any = parent_timeline
        self._index: int = int(index)
        self._items: List[Any] = list(items)

    @property
    def count(self) -> int:
        return len(self._items)

    def item(self, i: int) -> Any:
        return self._items[i]

    @property
    def index(self) -> int:
        tl = self.parentTimeline
        if tl is not None:
            if self in tl._items:
                return tl._items.index(self)
            if self.isCollapsed and self._items:
                for m in self._items:
                    if m in tl._items:
                        return tl._items.index(m)
            return -1
        return self._index

    @index.setter
    def index(self, val: int) -> None:
        self._index = int(val)

    def deleteObject(self) -> bool:
        return False

    def deleteMe(self, deleteGroupAndContents: bool = False) -> bool:
        tl = self.parentTimeline
        if tl is not None and self in tl._groups:
            tl._groups.remove(self)
        members = list(self._items)
        if deleteGroupAndContents:
            if tl is not None:
                if self in tl._items:
                    tl._items.remove(self)
                for m in members:
                    if m in tl._items:
                        tl._items.remove(m)
            for m in members:
                if getattr(m, "parentGroup", None) is self:
                    m.parentGroup = None
            self._items.clear()
        else:
            for m in members:
                if getattr(m, "parentGroup", None) is self:
                    m.parentGroup = None
            if tl is not None and self in tl._items:
                pos = tl._items.index(self)
                missing_members = [m for m in members if m not in tl._items]
                tl._items[pos : pos + 1] = missing_members
            self._items.clear()
        if tl is not None and getattr(tl, "_marker", None) is not None:
            tl._marker = min(tl._marker, len(tl._items))
        return True


class FakeTimelineItem:
    def __init__(
        self,
        name: str,
        *,
        entity: Any = None,
        is_group: bool = False,
        parent_group: Any = None,
        health_state: int = 0,
        error_msg: str = "",
        owner_list: Optional[List[Any]] = None,
        parent_timeline: Any = None,
        is_deletable: bool = True,
        is_suppressed: bool = False,
        index: int = -1,
    ):
        self.name = name
        self.entity = entity
        self.isGroup = is_group
        self.parentGroup = parent_group
        self.healthState = health_state
        self.errorOrWarningMessage = error_msg
        self._owner_list = owner_list
        self.parentTimeline = parent_timeline
        self.isDeletable = bool(is_deletable)
        self.isSuppressed = bool(is_suppressed)
        self._index = int(index)

    @property
    def index(self) -> int:
        if self.parentGroup is not None and getattr(self.parentGroup, "isCollapsed", False):
            return -1
        if self.parentTimeline is not None and self in self.parentTimeline._items:
            return self.parentTimeline._items.index(self)
        if self._owner_list is not None and self in self._owner_list:
            return self._owner_list.index(self)
        return self._index

    @index.setter
    def index(self, val: int) -> None:
        self._index = int(val)

    def rollTo(self, rollBefore: bool = False) -> bool:
        tl = self.parentTimeline
        idx = self.index
        if tl is None or idx < 0:
            return False
        tl.markerPosition = idx if rollBefore else idx + 1
        return True

    def deleteObject(self) -> bool:
        if not self.isDeletable:
            return False
        if self.parentGroup is not None and getattr(self.parentGroup, "isCollapsed", False):
            return False
        return self._remove_from_owner()

    def deleteMe(self) -> bool:
        return self._remove_from_owner()

    def _remove_from_owner(self) -> bool:
        tl = self.parentTimeline
        if tl is not None and self in tl._items:
            tl._items.remove(self)
            if getattr(tl, "_marker", None) is not None:
                tl._marker = min(tl._marker, len(tl._items))
            return True
        if self._owner_list is not None and self in self._owner_list:
            self._owner_list.remove(self)
            return True
        return True


class FakeTimeline:
    def __init__(self, items: Sequence[Any] = ()):
        self._items: List[Any] = list(items)
        self._groups: List[FakeTimelineGroup] = []
        self._marker: Optional[int] = None
        self.timelineGroups = FakeTimelineGroups(self)
        for it in self._items:
            if hasattr(it, "parentTimeline"):
                it.parentTimeline = self
            if hasattr(it, "_owner_list") and it._owner_list is None:
                it._owner_list = self._items
            if getattr(it, "isGroup", False) and hasattr(it, "_items"):
                for child in it._items:
                    if hasattr(child, "parentTimeline"):
                        child.parentTimeline = self

    @property
    def count(self) -> int:
        return len(self._items)

    @property
    def markerPosition(self) -> int:
        if self._marker is None:
            return len(self._items)
        return max(0, min(int(self._marker), len(self._items)))

    @markerPosition.setter
    def markerPosition(self, value: int) -> None:
        self._marker = max(0, min(int(value), len(self._items)))

    def moveToBeginning(self) -> bool:
        self._marker = 0
        return True

    def moveToEnd(self) -> bool:
        self._marker = None
        return True

    def deleteAllAfterMarker(self) -> bool:
        pos = self.markerPosition
        removed = self._items[pos:]
        del self._items[pos:]
        removed_ids = {id(it) for it in removed}
        for it in removed:
            if getattr(it, "isGroup", False) and it in self._groups:
                self._groups.remove(it)
        for grp in list(self._groups):
            if any(id(m) in removed_ids for m in grp._items):
                grp._items = [m for m in grp._items if id(m) not in removed_ids]
                if not grp._items and grp in self._groups:
                    self._groups.remove(grp)
        self._marker = None
        return True

    def item(self, i: int) -> Any:
        return self._items[i]

    def push_item(self, name: str, entity: Any = None, health_state: int = 0) -> FakeTimelineItem:
        it = FakeTimelineItem(
            name,
            entity=entity,
            health_state=health_state,
            owner_list=self._items,
            parent_timeline=self,
        )
        self._items.append(it)
        return it


class FakeTimelineGroups:
    def __init__(self, timeline: FakeTimeline):
        self._tl = timeline
        self.created: List[tuple] = []

    @property
    def count(self) -> int:
        return len(self._tl._groups)

    def item(self, i: int) -> FakeTimelineGroup:
        return self._tl._groups[i]

    def add(self, start_idx: int, end_idx: int) -> FakeTimelineGroup:
        members = self._tl._items[start_idx : end_idx + 1]
        grp = FakeTimelineGroup("", members, parent_timeline=self._tl)
        for m in members:
            m.parentGroup = grp
        self._tl._groups.append(grp)
        self.created.append((start_idx, end_idx, grp))
        return grp


class FakeOccurrence:
    """Faithful `adsk.fusion.Occurrence` fake supporting top-level, nested, and raising-token proxies."""

    def __init__(
        self,
        name: str,
        *,
        component: Any = None,
        entity_token: Optional[str] = None,
        raise_on_entity_token: bool = False,
        assembly_context: Any = None,
        source_component: Any = None,
        full_path_name: Optional[str] = None,
        child_occurrences: Sequence[Any] = (),
        bounding_box: Any = None,
    ):
        self.name = name
        self.component = component if component is not None else types.SimpleNamespace(name=name.split(":")[0])
        self._entity_token = entity_token
        self._raise_on_entity_token = bool(raise_on_entity_token)
        self.assemblyContext = assembly_context
        self.sourceComponent = source_component
        if full_path_name is not None:
            self.fullPathName = full_path_name
        elif assembly_context is not None:
            parent_fp = getattr(assembly_context, "fullPathName", getattr(assembly_context, "name", ""))
            self.fullPathName = f"{parent_fp}+{name}" if parent_fp else name
        else:
            self.fullPathName = name
        self.childOccurrences = FakeCollection(child_occurrences)
        self.isGrounded = False
        self.isGroundToParent = False
        self.isValid = True
        self.isSuppressed = False
        self.boundingBox = bounding_box or FakeBoundingBox3D((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))

    @property
    def entityToken(self) -> Optional[str]:
        if self._raise_on_entity_token:
            raise RuntimeError("2 : InternalValidationError : entityToken unavailable on nested occurrence proxy")
        return self._entity_token


class FakeBRepFace:
    """Faithful `adsk.fusion.BRepFace` fake with surface type and assembly-context proxy support."""

    def __init__(
        self,
        surface_type: int = 0,
        *,
        name: str = "Face",
        entity_token: Optional[str] = None,
        assembly_context: Any = None,
        native_object: Any = None,
        body: Any = None,
    ):
        self.name = name
        self.geometry = types.SimpleNamespace(surfaceType=int(surface_type))
        self.entityToken = entity_token
        self.assemblyContext = assembly_context
        self.nativeObject = native_object
        self.body = body

    def createForAssemblyContext(self, occ: Any) -> "FakeBRepFace":
        if self.assemblyContext is not None:
            raise RuntimeError("createForAssemblyContext called on non-native proxy")
        base_tok = f"{self.entityToken}@{getattr(occ, 'fullPathName', getattr(occ, 'name', id(occ)))}" if self.entityToken else None
        return FakeBRepFace(
            self.geometry.surfaceType,
            name=self.name,
            entity_token=base_tok,
            assembly_context=occ,
            native_object=self,
            body=self.body,
        )


class FakeBRepEdge:
    """Faithful `adsk.fusion.BRepEdge` fake with cm length, adjacent faces, and proxy support."""

    def __init__(
        self,
        name: str = "Edge",
        *,
        length_mm: float = 10.0,
        face_surface_types: Sequence[int] = (0, 0),
        body: Any = None,
        entity_token: Optional[str] = None,
        assembly_context: Any = None,
        native_object: Any = None,
        geometry: Any = None,
    ):
        self.name = name
        self.length = float(length_mm) * 0.1  # cm kernel units
        self.faces = FakeCollection([FakeBRepFace(st, body=body) for st in face_surface_types])
        self.body = body
        self.entityToken = entity_token
        self.assemblyContext = assembly_context
        self.nativeObject = native_object
        self.geometry = geometry if geometry is not None else types.SimpleNamespace(center=FakePoint3D(0.0, 0.0, 0.0))

    def createForAssemblyContext(self, occ: Any) -> "FakeBRepEdge":
        if self.assemblyContext is not None:
            raise RuntimeError("createForAssemblyContext called on non-native proxy")
        occ_comp = getattr(occ, "component", None)
        body_comp = getattr(self.body, "parentComponent", None) if self.body is not None else None
        if occ_comp is not None and body_comp is not None and occ_comp is not body_comp:
            return None  # type: ignore
        base_tok = f"{self.entityToken}@{getattr(occ, 'fullPathName', getattr(occ, 'name', id(occ)))}" if self.entityToken else None
        return FakeBRepEdge(
            self.name,
            length_mm=self.length * 10.0,
            face_surface_types=[f.geometry.surfaceType for f in self.faces],
            body=self.body,
            entity_token=base_tok,
            assembly_context=occ,
            native_object=self,
            geometry=self.geometry,
        )


class FakeBRepBody:
    """Minimal `adsk.fusion.BRepBody` fake tracking face count across feature adds/deletes."""

    def __init__(
        self,
        name: str = "Body1",
        *,
        face_count: int = 6,
        parent_component: Any = None,
    ):
        self.name = name
        self.parentComponent = parent_component
        self.faces = FakeCollection([FakeBRepFace(0, name=f"F{i}", body=self) for i in range(face_count)])
        self.edges = FakeCollection()


_FAKE_VAL_RE = re.compile(r"^(?:VAL\()?\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*(mm|cm|m|in|ft)?\s*\)?$", re.IGNORECASE)
_FAKE_UNIT_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "in": 25.4, "ft": 304.8}


def _parse_fake_value_input_mm(val: Any, default_unit: str = "mm") -> float:
    if isinstance(val, (int, float)):
        return float(val)
    m = _FAKE_VAL_RE.match(str(val).strip())
    if not m:
        raise ValueError(f"Unparseable fake ValueInput: {val!r}")
    return float(m.group(1)) * _FAKE_UNIT_MM.get((m.group(2) or default_unit).lower(), 1.0)


class FakeBlendFeature:
    """Fake fillet/chamfer feature whose `deleteMe()` cleanly reverts body faces and timeline items."""

    def __init__(
        self,
        name: str,
        *,
        health_state: int = 0,
        error_msg: str = "",
        timeline_item: Any = None,
        added_faces: Sequence[Tuple[Any, Any]] = (),
        fail_delete_mode: Optional[str] = None,
    ):
        self.name = name
        self.healthState = int(health_state)
        self.errorOrWarningMessage = str(error_msg)
        self.isValid = True
        self.timelineObject = timeline_item
        self._added_faces: List[Tuple[Any, Any]] = list(added_faces)
        self._fail_delete_mode = fail_delete_mode
        self.deleted = False
        if timeline_item is not None and fail_delete_mode in ("return_false", "raise", "silent_noop"):
            timeline_item.isDeletable = False
            if fail_delete_mode == "raise":
                timeline_item.deleteObject = lambda: (_ for _ in ()).throw(RuntimeError("timeline delete failed"))
                timeline_item.deleteMe = lambda: (_ for _ in ()).throw(RuntimeError("timeline delete failed"))
            elif fail_delete_mode == "return_false":
                timeline_item.deleteObject = lambda: False
                timeline_item.deleteMe = lambda: False

    def deleteMe(self) -> bool:
        if self._fail_delete_mode == "return_false":
            return False
        if self._fail_delete_mode == "raise":
            raise RuntimeError(f"deleteMe failed on {self.name}")
        if self._fail_delete_mode == "silent_noop":
            return True
        if self.deleted:
            return True
        self.deleted = True
        for body, face in reversed(self._added_faces):
            if hasattr(body, "faces") and hasattr(body.faces, "_items") and face in body.faces._items:
                body.faces._items.remove(face)
        self._added_faces.clear()
        if self.timelineObject is not None:
            self.timelineObject.deleteMe()
        return True


class FakeFilletFeatures:
    """Configurable `filletFeatures` fake supporting per-edge size limits, pairwise failures, rollback failures, and marker shifts."""

    def __init__(
        self,
        *,
        timeline: Optional[FakeTimeline] = None,
        edge_max_mm: Optional[Dict[Any, float]] = None,
        failing_pairs: Sequence[Tuple[Any, Any]] = (),
        fail_hook: Optional[Callable[[List[Any], float], Optional[str]]] = None,
        unhealthy_on_fail: bool = False,
        fail_delete_mode: Optional[str] = None,
        reject_edge_set: bool = False,
        default_length_unit: str = "mm",
        shift_marker_on_add: bool = False,
    ):
        self.timeline = timeline
        self.edge_max_mm: Dict[Any, float] = dict(edge_max_mm or {})
        self.failing_pairs = [tuple(p) for p in failing_pairs]
        self.fail_hook = fail_hook
        self.unhealthy_on_fail = bool(unhealthy_on_fail)
        self.fail_delete_mode = fail_delete_mode
        self.reject_edge_set = bool(reject_edge_set)
        self.default_length_unit = str(default_length_unit)
        self.shift_marker_on_add = bool(shift_marker_on_add)
        self.add_calls: List[Tuple[List[Any], float]] = []

    def createInput(self):
        sets: List[Tuple[List[Any], float, bool]] = []
        reject = self.reject_edge_set
        du = self.default_length_unit

        class _FilletInput:
            def addConstantRadiusEdgeSet(self, edges_col, radius_val, tangent_chain):
                if reject:
                    return False
                edge_list = [edges_col.item(i) for i in range(edges_col.count)] if hasattr(edges_col, "count") else list(edges_col)
                sets.append((edge_list, _parse_fake_value_input_mm(radius_val, default_unit=du), bool(tangent_chain)))
                return True

        inp = _FilletInput()
        inp._sets = sets  # type: ignore[attr-defined]
        return inp

    def add(self, inp) -> FakeBlendFeature:
        all_edges: List[Any] = []
        max_r = 0.0
        for edges, r_mm, _tc in inp._sets:
            all_edges.extend(edges)
            max_r = max(max_r, r_mm)
        self.add_calls.append((list(all_edges), max_r))

        fail_reason: Optional[str] = None
        if self.fail_hook is not None:
            fail_reason = self.fail_hook(all_edges, max_r)
        if fail_reason is None:
            for e in all_edges:
                if e in self.edge_max_mm and max_r > self.edge_max_mm[e] + 1e-9:
                    fail_reason = f"3 : Fillet failed at R={max_r:.2f} mm (geometry self-intersects)."
                    break
        if fail_reason is None:
            edge_set = set(all_edges)
            for a, b in self.failing_pairs:
                if a in edge_set and b in edge_set:
                    fail_reason = f"3 : Fillet failed due to interacting adjacent edges at R={max_r:.2f} mm."
                    break

        if fail_reason is not None:
            if self.unhealthy_on_fail:
                tl_item = self.timeline.push_item("FilletFail", health_state=2) if self.timeline is not None else None
                feat = FakeBlendFeature(
                    "FilletFail",
                    health_state=2,
                    error_msg=fail_reason,
                    timeline_item=tl_item,
                    fail_delete_mode=self.fail_delete_mode,
                )
                if tl_item is not None:
                    tl_item.entity = feat
                return feat
            raise RuntimeError(fail_reason)

        added_faces: List[Tuple[Any, Any]] = []
        for idx, e in enumerate(all_edges):
            body = getattr(e, "body", None)
            if body is not None and hasattr(body, "faces"):
                nf = FakeBRepFace(1, name=f"FilletFace_{idx}", body=body)
                body.faces.append(nf)
                added_faces.append((body, nf))
        tl_item = self.timeline.push_item("Fillet", health_state=0) if self.timeline is not None else None
        if self.timeline is not None and self.shift_marker_on_add:
            self.timeline.markerPosition = self.timeline.count
        feat = FakeBlendFeature(
            "Fillet",
            health_state=0,
            timeline_item=tl_item,
            added_faces=added_faces,
            fail_delete_mode=self.fail_delete_mode,
        )
        if tl_item is not None:
            tl_item.entity = feat
        return feat


class FakeChamferFeatures:
    """Configurable `chamferFeatures` fake supporting per-edge size limits, pairwise failures, rollback failures, and marker shifts."""

    def __init__(
        self,
        *,
        timeline: Optional[FakeTimeline] = None,
        edge_max_mm: Optional[Dict[Any, float]] = None,
        failing_pairs: Sequence[Tuple[Any, Any]] = (),
        fail_hook: Optional[Callable[[List[Any], float], Optional[str]]] = None,
        unhealthy_on_fail: bool = False,
        fail_delete_mode: Optional[str] = None,
        default_length_unit: str = "mm",
        shift_marker_on_add: bool = False,
    ):
        self.timeline = timeline
        self.edge_max_mm: Dict[Any, float] = dict(edge_max_mm or {})
        self.failing_pairs = [tuple(p) for p in failing_pairs]
        self.fail_hook = fail_hook
        self.unhealthy_on_fail = bool(unhealthy_on_fail)
        self.fail_delete_mode = fail_delete_mode
        self.default_length_unit = str(default_length_unit)
        self.shift_marker_on_add = bool(shift_marker_on_add)
        self.add_calls: List[Tuple[List[Any], float]] = []

    def createInput2(self):
        sets: List[Tuple[List[Any], float]] = []
        du = self.default_length_unit

        def _extract(edges_col):
            return [edges_col.item(i) for i in range(edges_col.count)] if hasattr(edges_col, "count") else list(edges_col)

        class _ChamferEdgeSets:
            def addEqualDistanceChamferEdgeSet(self, edges_col, d, tc):
                sets.append((_extract(edges_col), _parse_fake_value_input_mm(d, default_unit=du)))
                return True

            def addTwoDistancesChamferEdgeSet(self, edges_col, d1, d2, flipped, tc):
                sets.append((
                    _extract(edges_col),
                    max(
                        _parse_fake_value_input_mm(d1, default_unit=du),
                        _parse_fake_value_input_mm(d2, default_unit=du),
                    ),
                ))
                return True

            def addDistanceAndAngleChamferEdgeSet(self, edges_col, d, ang, flipped, tc):
                sets.append((_extract(edges_col), _parse_fake_value_input_mm(d, default_unit=du)))
                return True

        return types.SimpleNamespace(chamferEdgeSets=_ChamferEdgeSets(), cornerType=0, _sets=sets)

    def add(self, inp) -> FakeBlendFeature:
        all_edges: List[Any] = []
        max_d = 0.0
        for edges, d_mm in inp._sets:
            all_edges.extend(edges)
            max_d = max(max_d, d_mm)
        self.add_calls.append((list(all_edges), max_d))

        fail_reason: Optional[str] = None
        if self.fail_hook is not None:
            fail_reason = self.fail_hook(all_edges, max_d)
        if fail_reason is None:
            for edges, d_mm in inp._sets:
                for e in edges:
                    if e in self.edge_max_mm and d_mm > self.edge_max_mm[e] + 1e-9:
                        fail_reason = f"3 : Chamfer failed at dist={d_mm:.2f} mm (exceeds adjacent face)."
                        break
                if fail_reason:
                    break
        if fail_reason is None:
            edge_set = set(all_edges)
            for a, b in self.failing_pairs:
                if a in edge_set and b in edge_set:
                    fail_reason = f"3 : Chamfer failed due to interacting adjacent edges at dist={max_d:.2f} mm."
                    break

        if fail_reason is not None:
            if self.unhealthy_on_fail:
                tl_item = self.timeline.push_item("ChamferFail", health_state=2) if self.timeline is not None else None
                feat = FakeBlendFeature(
                    "ChamferFail",
                    health_state=2,
                    error_msg=fail_reason,
                    timeline_item=tl_item,
                    fail_delete_mode=self.fail_delete_mode,
                )
                if tl_item is not None:
                    tl_item.entity = feat
                return feat
            raise RuntimeError(fail_reason)

        added_faces: List[Tuple[Any, Any]] = []
        for idx, e in enumerate(all_edges):
            body = getattr(e, "body", None)
            if body is not None and hasattr(body, "faces"):
                nf = FakeBRepFace(0, name=f"ChamferFace_{idx}", body=body)
                body.faces.append(nf)
                added_faces.append((body, nf))
        tl_item = self.timeline.push_item("Chamfer", health_state=0) if self.timeline is not None else None
        if self.timeline is not None and self.shift_marker_on_add:
            self.timeline.markerPosition = self.timeline.count
        feat = FakeBlendFeature(
            "Chamfer",
            health_state=0,
            timeline_item=tl_item,
            added_faces=added_faces,
            fail_delete_mode=self.fail_delete_mode,
        )
        if tl_item is not None:
            tl_item.entity = feat
        return feat


class FakeJoints(FakeCollection):
    """Collection fake for `Component.joints` tracking created joints (matches real Fusion Joint API)."""

    def createInput(self, jg1, jg2):
        inp = types.SimpleNamespace(
            geometryOrOriginOne=jg1,
            geometryOrOriginTwo=jg2,
            isFlipped=False,
            motion_type="RigidJointMotion",
        )
        inp.setAsRigidJointMotion = lambda: setattr(inp, "motion_type", "RigidJointMotion")
        return inp

    def add(self, ji):
        e1 = getattr(ji.geometryOrOriginOne, "entityOne", getattr(ji.geometryOrOriginOne, "curve", None))
        e2 = getattr(ji.geometryOrOriginTwo, "entityOne", getattr(ji.geometryOrOriginTwo, "curve", None))
        tl_obj = FakeTimelineItem("Joint", health_state=0, error_msg="")
        j = types.SimpleNamespace(
            name="",
            healthState=0,
            errorOrWarningMessage="",
            timelineObject=tl_obj,
            isSuppressed=False,
            isValid=True,
            isFlipped=ji.isFlipped,
            geometryOrOriginOne=ji.geometryOrOriginOne,
            geometryOrOriginTwo=ji.geometryOrOriginTwo,
            occurrenceOne=getattr(e1, "assemblyContext", None),
            occurrenceTwo=getattr(e2, "assemblyContext", None),
            jointMotion=types.SimpleNamespace(objectType=f"adsk::fusion::{ji.motion_type}"),
        )
        tl_obj.entity = j
        j.deleteMe = lambda _j=j: (self._items.remove(_j) if _j in self._items else None) or True
        self._items.append(j)
        return j


class FakeAsBuiltJoints(FakeCollection):
    """Collection fake for `Component.asBuiltJoints` (health lives on `timelineObject`, matching real Fusion)."""

    def createInput(self, occ1, occ2, geom):
        inp = types.SimpleNamespace(occ1=occ1, occ2=occ2, geometry=geom, motion_type="RigidJointMotion")
        inp.setAsRigidJointMotion = lambda: setattr(inp, "motion_type", "RigidJointMotion")
        inp.setAsRevoluteJointMotion = lambda _axis: setattr(inp, "motion_type", "RevoluteJointMotion")
        inp.setAsCylindricalJointMotion = lambda _axis: setattr(inp, "motion_type", "CylindricalJointMotion")
        inp.setAsSliderJointMotion = lambda _axis: setattr(inp, "motion_type", "SliderJointMotion")
        return inp

    def add(self, ab_in):
        tl_obj = FakeTimelineItem("AsBuiltJoint", health_state=0, error_msg="")
        j = types.SimpleNamespace(
            name="",
            timelineObject=tl_obj,
            isSuppressed=False,
            isValid=True,
            occurrenceOne=ab_in.occ1,
            occurrenceTwo=ab_in.occ2,
            geometry=ab_in.geometry,
            jointMotion=types.SimpleNamespace(
                objectType=f"adsk::fusion::{ab_in.motion_type}",
                rotationLimits=types.SimpleNamespace(
                    isMinimumValueEnabled=False,
                    minimumValue=0.0,
                    isMaximumValueEnabled=False,
                    maximumValue=0.0,
                ),
            ),
        )
        tl_obj.entity = j
        j.deleteMe = lambda _j=j: (self._items.remove(_j) if _j in self._items else None) or True
        self._items.append(j)
        return j


class FakeRigidGroups(FakeCollection):
    """Collection fake for `Component.rigidGroups` (health lives on `timelineObject`; no `includeChildren`, matching real Fusion)."""

    def add(self, occs_col, include_children: bool):
        items = [occs_col.item(i) for i in range(occs_col.count)] if hasattr(occs_col, "count") else list(occs_col)
        tl_obj = FakeTimelineItem("RigidGroup", health_state=0, error_msg="")
        rg = types.SimpleNamespace(
            name="",
            timelineObject=tl_obj,
            isSuppressed=False,
            isValid=True,
            occurrences=FakeCollection(items),
        )
        tl_obj.entity = rg
        rg.deleteMe = lambda _r=rg: (self._items.remove(_r) if _r in self._items else None) or True
        self._items.append(rg)
        return rg


def build_fake_adsk(*, libraries: Sequence[Sequence[FakeMaterial]] = (), joints_recorder=None):
    """Build a minimal, consistent fake `adsk` namespace for offline orchestration tests."""
    libs = FakeCollection([types.SimpleNamespace(materials=FakeCollection(mats)) for mats in libraries])
    app = types.SimpleNamespace(
        materialLibraries=libs,
        measureManager=object(),
        activeViewport=types.SimpleNamespace(refresh=lambda: None),
    )

    class _JointGeometry:
        created_calls: List[tuple] = []

        @classmethod
        def createByCurve(cls, curve, keypoint):
            handle = types.SimpleNamespace(curve=curve, entityOne=curve, keypoint=keypoint, consumed=False)
            cls.created_calls.append((curve, keypoint, handle))
            return handle

    class _RevoluteJointMotion:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, "objectType", "").endswith("RevoluteJointMotion") else None

    class _CylindricalJointMotion:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, "objectType", "").endswith("CylindricalJointMotion") else None

    class _TimelineGroupCast:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, "isGroup", False) else None

    class _Circle3D:
        @staticmethod
        def cast(obj):
            return obj

    return types.SimpleNamespace(
        doEvents=lambda: None,
        core=types.SimpleNamespace(
            Application=types.SimpleNamespace(get=lambda: app),
            Point3D=FakePoint3D,
            Vector3D=FakeVector3D,
            Matrix3D=FakeMatrix3D,
            Circle3D=_Circle3D,
            ValueInput=types.SimpleNamespace(createByString=lambda s: f"VAL({s})"),
            ObjectCollection=FakeObjectCollection,
            SurfaceTypes=types.SimpleNamespace(
                PlaneSurfaceType=0,
                CylinderSurfaceType=1,
                ConeSurfaceType=2,
                SphereSurfaceType=3,
                TorusSurfaceType=4,
                EllipticalCylinderSurfaceType=5,
                EllipticalConeSurfaceType=6,
                NurbsSurfaceType=7,
            ),
        ),
        fusion=types.SimpleNamespace(
            DesignTypes=types.SimpleNamespace(
                DirectDesignType=0,
                ParametricDesignType=1,
            ),
            JointGeometry=_JointGeometry,
            JointKeyPointTypes=types.SimpleNamespace(CenterKeyPoint=1),
            JointDirections=types.SimpleNamespace(ZAxisJointDirection=2),
            RevoluteJointMotion=_RevoluteJointMotion,
            CylindricalJointMotion=_CylindricalJointMotion,
            TimelineGroup=_TimelineGroupCast,
            DistanceExtentDefinition=types.SimpleNamespace(create=lambda v: f"DIST({v})"),
            ChamferCornerTypes=types.SimpleNamespace(
                ChamferCornerType=0,
                MiterCornerType=1,
                BlendCornertype=2,
            ),
            FeatureHealthStates=types.SimpleNamespace(
                HealthyFeatureHealthState=0,
                WarningFeatureHealthState=1,
                ErrorFeatureHealthState=2,
                SuppressedFeatureHealthState=3,
            ),
            FeatureOperations=types.SimpleNamespace(
                NewBodyFeatureOperation=0,
                JoinFeatureOperation=1,
                CutFeatureOperation=2,
                IntersectFeatureOperation=3,
                NewComponentFeatureOperation=4,
            ),
            ExtentDirections=types.SimpleNamespace(
                PositiveExtentDirection=0,
                NegativeExtentDirection=1,
                SymmetricExtentDirection=2,
            ),
        ),
    )


@contextlib.contextmanager
def patch_adsk(modules: Sequence[Any], fake_adsk: Any):
    """Temporarily replace `.adsk` across one or more toolchain modules with guaranteed restore."""
    originals = [(m, getattr(m, "adsk", None)) for m in modules]
    try:
        for m in modules:
            m.adsk = fake_adsk
        yield fake_adsk
    finally:
        for m, orig in originals:
            m.adsk = orig


def golden_forensic_packet() -> dict:
    """Realistic multi-part `forensic_packet.json` fixture matching `extract_forensic_packet()` schema."""
    return {
        "meta": {
            "document_name": "Dirty_Actuator_v12",
            "creation_id": "dirty-cid-001",
            "up_axis": [0.0, 1.0, 0.0],
        },
        "custom_bodies": [
            {
                "key": "Motor Mount:1/Motor Mount",
                "component": "Motor Mount",
                "body_name": "Motor Mount",
                "smt_index": 0,
                "is_ref": False,
                "volume_mm3": 36420.5,
                "bbox_mm": [-40.0, -25.0, -40.0, 40.0, 0.0, 40.0],
                "material": "PA6-CF",
                "material_density_g_cm3": 1.24,
            },
            {
                "key": "Bottom Housing:1/Bottom Housing",
                "component": "Bottom Housing",
                "body_name": "Bottom Housing",
                "smt_index": 1,
                "is_ref": False,
                "volume_mm3": 48110.0,
                "bbox_mm": [-42.0, 0.0, -42.0, 42.0, 30.0, 42.0],
                "material": "PA6-CF",
                "material_density_g_cm3": 1.24,
            },
        ],
        "cots_manifest": [
            {
                "occurrence": "M3x12_SHCS:1",
                "component": "M3x12_SHCS",
                "is_linked": True,
                "is_visible": True,
                "bbox_mm": [27.0, -8.0, 27.0, 33.0, 6.0, 33.0],
                "transform2_cm": [1, 0, 0, 3.0, 0, 1, 0, 0.0, 0, 0, 1, 3.0, 0, 0, 0, 1],
            },
            {
                "occurrence": "MJ5208_Motor:1",
                "component": "MJ5208_Motor",
                "is_linked": True,
                "is_visible": True,
                "bbox_mm": [-31.5, -24.0, -31.5, 31.5, 2.0, 31.5],
                "transform2_cm": [1, 0, 0, 0.0, 0, 1, 0, 0.0, 0, 0, 1, 0.0, 0, 0, 0, 1],
            },
        ],
        "threads": [
            {
                "component": "Bottom Housing",
                "designation": "M3x0.5",
                "thread_class": "6H",
                "is_internal": True,
                "is_modeled": False,
                "location_mm": [30.0, 3.0, 30.0],
                "axis": [0.0, 1.0, 0.0],
            },
        ],
        "neighbor_clearances": [
            {
                "a": "Motor Mount:1",
                "b": "Bottom Housing:1",
                "distance_mm": 0.0,
            },
            {
                "a": "Motor Mount:1",
                "b": "MJ5208_Motor:1",
                "distance_mm": 0.35,
            },
        ],
        "kinematic_joints": [
            {
                "name": "REV_Output",
                "motion": "RevoluteJointMotion",
                "occ_one": "Bottom Housing:1",
                "occ_two": "Output Arm:1",
                "origin_mm": [0.0, 30.0, 0.0],
                "axis": [0.0, 1.0, 0.0],
                "limits_deg": {"min": -45.0, "max": 45.0},
            },
        ],
        "coaxial_stacks": [
            {
                "axis": [0.0, 1.0, 0.0],
                "origin_mm": [30.0, 0.0, 30.0],
                "members": [
                    {"body": "Motor Mount:1/Motor Mount", "dia_mm": 3.4},
                    {"body": "M3x12_SHCS:1/Body1", "dia_mm": 3.0},
                ],
            },
        ],
        "bucket1_hard_bugs": {
            "interferences": [
                {"a": "Motor Mount:1/Body1", "b": "MJ5208_Motor:1/Stator", "vol_mm3": 1.25},
            ],
            "fastener_crashes": [],
            "unhealthy_features": [],
            "sliver_or_surface_bodies": [],
        },
    }
