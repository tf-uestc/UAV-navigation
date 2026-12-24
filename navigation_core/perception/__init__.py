"""Perception pipeline with lazy compatibility for the independent catkin math."""

__all__ = ("grounding_payload", "parse_bbox", "normalize_depth", "validate_snapshot", "validate_intrinsics")


def __getattr__(name):
    if name not in __all__ and name != "_response_text":
        raise AttributeError(name)
    from .. import grounding

    return getattr(grounding, name)
