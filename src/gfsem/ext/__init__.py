"""Compiled extensions (built by scripts/build_rollout_ext.sh; binaries are not in git)."""


def load_rollout_cpp():
    """The prebuilt C++ rollout module; raises if it was not built (no compilation at run time)."""
    try:
        from . import rollout_cpp  # pyright: ignore[reportAttributeAccessIssue]
    except ImportError as e:
        raise ImportError("gfsem.ext.rollout_cpp is not built: run scripts/build_rollout_ext.sh (rollout_backend='cpp')") from e
    return rollout_cpp
