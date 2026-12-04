"""
Shared, faithful offline fakes for Autodesk Fusion `adsk.core` / `adsk.fusion` objects,
plus a realistic golden `forensic_packet.json` fixture builder.

Keep fakes strictly behavioral (matching real Fusion API contracts) so orchestration tests
exercise real production code paths in `cad_sdk`, `cad_compiler`, `audit_design`, and `cad_parity`.
"""

from __future__ import annotations

import contextlib
import math
import types
from typing import Any, Dict, List, Optional, Sequence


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
    def __init__(self, prop_id: str, value: float):
        self.id = prop_id
        self.value = float(value)


class FakeMaterial:
    def __init__(self, name: str, density_kg_mm3: float = 1.2e-6):
        self.name = name
        self.materialProperties = FakeCollection([
            FakeMaterialProperty("structural_Density", density_kg_mm3),
        ])


class FakeDocumentMaterials(FakeCollection):
    def __init__(self, items: Sequence[FakeMaterial] = ()):
        super().__init__(items)
        self.copied: List[tuple] = []

    def addByCopy(self, base_mat: FakeMaterial, new_name: str) -> FakeMaterial:
        base_prop = base_mat.materialProperties.itemById("structural_Density")
        cloned = FakeMaterial(new_name, base_prop.value if base_prop else 1.0e-6)
        self.append(cloned)
        self.copied.append((base_mat.name, new_name))
        return cloned


class FakeTimelineGroup:
    def __init__(self, name: str, items: Sequence[Any] = ()):
        self.name = name
        self.isGroup = True
        self.isCollapsed = False
        self._items = list(items)

    @property
    def count(self) -> int:
        return len(self._items)

    def item(self, i: int) -> Any:
        return self._items[i]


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
    ):
        self.name = name
        self.entity = entity
        self.isGroup = is_group
        self.parentGroup = parent_group
        self.healthState = health_state
        self.errorOrWarningMessage = error_msg
        self._owner_list = owner_list

    def deleteMe(self) -> bool:
        if self._owner_list is not None and self in self._owner_list:
            self._owner_list.remove(self)
        return True


class FakeTimeline:
    def __init__(self, items: Sequence[Any] = ()):
        self._items: List[Any] = list(items)
        self._groups: List[FakeTimelineGroup] = []
        self.timelineGroups = FakeTimelineGroups(self)

    @property
    def count(self) -> int:
        return len(self._items)

    @property
    def markerPosition(self) -> int:
        return len(self._items)

    def item(self, i: int) -> Any:
        return self._items[i]

    def push_item(self, name: str, entity: Any = None, health_state: int = 0) -> FakeTimelineItem:
        it = FakeTimelineItem(name, entity=entity, health_state=health_state, owner_list=self._items)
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
        grp = FakeTimelineGroup("", members)
        for m in members:
            m.parentGroup = grp
        self._tl._groups.append(grp)
        self.created.append((start_idx, end_idx, grp))
        return grp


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
            handle = types.SimpleNamespace(curve=curve, keypoint=keypoint, consumed=False)
            cls.created_calls.append((curve, keypoint, handle))
            return handle

    class _RevoluteJointMotion:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, "objectType", "").endswith("RevoluteJointMotion") else None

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
            ObjectCollection=type("ObjectCollection", (FakeCollection,), {"create": staticmethod(lambda: FakeCollection())}),
        ),
        fusion=types.SimpleNamespace(
            JointGeometry=_JointGeometry,
            JointKeyPointTypes=types.SimpleNamespace(CenterKeyPoint=1),
            JointDirections=types.SimpleNamespace(ZAxisJointDirection=2),
            RevoluteJointMotion=_RevoluteJointMotion,
            TimelineGroup=_TimelineGroupCast,
            DistanceExtentDefinition=types.SimpleNamespace(create=lambda v: f"DIST({v})"),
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
