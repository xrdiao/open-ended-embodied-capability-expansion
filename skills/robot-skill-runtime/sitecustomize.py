"""Enable robot source provenance in prepared workspaces."""
import os

if os.environ.get("ROBOT_PROVENANCE_WORKSPACE"):
    from robot_provenance import install

    install(os.environ["ROBOT_PROVENANCE_WORKSPACE"])

if os.environ.get("ROBOT_CAPTURE_INLINE") == "1" and os.environ.get("ROBOT_PROVENANCE_WORKSPACE"):
    from inline_source import install as capture_inline
    capture_inline(os.environ["ROBOT_PROVENANCE_WORKSPACE"])
