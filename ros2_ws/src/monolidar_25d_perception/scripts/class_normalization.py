"""Detector class normalization for canonical /detections outputs."""

from pathlib import Path
from typing import Dict, Optional, Tuple

import yaml


DEFAULT_UNKNOWN_CLASS = "unknown_object"

DEFAULT_ALIASES = {
    "wall": "wall",
    "walls": "wall",
    "vertical_wall": "wall",
    "blue_surface": "wall",
    "low_wall": "low_wall",
    "short_wall": "low_wall",
    "half_wall": "low_wall",
    "red_low_wall": "low_wall",
    "table": "table",
    "desk": "table",
    "yellow_table": "table",
    "box": "box",
    "crate": "box",
    "carton": "box",
    "synthetic_box": "box",
    "magenta_box_or_cabinet": "box",
    "cabinet": "cabinet",
    "cupboard": "cabinet",
    "locker": "cabinet",
    "door": "door",
    "doorway": "door",
    "panel_door": "door",
    "chair": "chair",
    "seat": "chair",
    "green_chair_or_surface": "chair",
    "sofa": "sofa",
    "couch": "sofa",
    "person": "person",
    "human": "person",
    "pedestrian": "person",
    "dynamic_person": "dynamic_person",
    "moving_person": "dynamic_person",
    "tracked_person": "dynamic_person",
    "moving_object": "moving_object",
    "dynamic_object": "moving_object",
    "mobile_object": "moving_object",
    "movable_object": "moving_object",
    "unknown": DEFAULT_UNKNOWN_CLASS,
    "unknown_object": DEFAULT_UNKNOWN_CLASS,
    "object": DEFAULT_UNKNOWN_CLASS,
    "generic_object": DEFAULT_UNKNOWN_CLASS,
}


def class_key(value: str) -> str:
    return str(value or "").strip().lower().replace("-", "_").replace(" ", "_")


class ClassNormalizer:
    def __init__(
        self,
        alias_to_canonical: Optional[Dict[str, str]] = None,
        unknown_class: str = DEFAULT_UNKNOWN_CLASS,
    ):
        self.unknown_class = class_key(unknown_class) or DEFAULT_UNKNOWN_CLASS
        self.alias_to_canonical = dict(DEFAULT_ALIASES)
        if alias_to_canonical:
            for alias, canonical in alias_to_canonical.items():
                canonical_key = class_key(canonical)
                if canonical_key:
                    self.alias_to_canonical[class_key(alias)] = canonical_key
                    self.alias_to_canonical[canonical_key] = canonical_key
        self.alias_to_canonical[self.unknown_class] = self.unknown_class

    @classmethod
    def from_yaml(cls, config_path: str, logger=None) -> "ClassNormalizer":
        if not config_path:
            return cls()

        path = Path(config_path)
        if not path.exists():
            _warn(logger, f"class taxonomy config does not exist: {config_path}")
            return cls()

        try:
            with path.open("r", encoding="utf-8") as stream:
                raw_config = yaml.safe_load(stream) or {}
        except (OSError, yaml.YAMLError) as exc:
            _warn(logger, f"failed to load class taxonomy '{config_path}': {exc}")
            return cls()

        contract = raw_config.get("detector_class_contract", raw_config)
        unknown_class = str(contract.get("unknown_class", DEFAULT_UNKNOWN_CLASS))
        aliases: Dict[str, str] = {}
        for entry in contract.get("classes", []):
            canonical = class_key(
                entry.get("canonical_class", entry.get("canonical", entry.get("name", "")))
            )
            if not canonical:
                continue
            aliases[canonical] = canonical
            for alias in entry.get("detector_aliases", entry.get("aliases", [])):
                aliases[class_key(alias)] = canonical

        return cls(aliases, unknown_class)

    def normalize(self, value: str) -> str:
        key = class_key(value)
        if not key:
            return self.unknown_class
        return self.alias_to_canonical.get(key, self.unknown_class)

    def normalize_detection_pair(self, class_id: str, class_label: str) -> Tuple[str, str]:
        canonical = self.normalize(class_id or class_label)
        return canonical, canonical


def _warn(logger, message: str) -> None:
    if logger is None:
        return
    try:
        logger.warning(message)
    except AttributeError:
        logger.warn(message)
