"""Shared locations for the equivalence tools."""
import os as _os, sys as _sys, importlib.util as _ilu
HERE = _os.path.dirname(_os.path.abspath(__file__))
ROOT = _os.path.abspath(_os.path.join(HERE, "..", ".."))
CONTROLLER_DIR = _os.path.join(ROOT, "controllers", "ello_starter")
BASELINE = _os.path.join(ROOT, "versions", "ello_monolith_pre_modular.py")


def load_baseline():
    """Import the pre-refactor single-file controller as module `old_ello`."""
    spec = _ilu.spec_from_file_location("old_ello", BASELINE)
    mod = _ilu.module_from_spec(spec)
    _sys.modules["old_ello"] = mod
    spec.loader.exec_module(mod)
    return mod
