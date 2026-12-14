"""Shared test configuration.

Tests that need optional host tools (a C compiler, node, foxglove-sdk,
pymavlink) already skip when the tool is missing. To prove that without
uninstalling anything, set any of these environment variables:

  OPENMBOT_TEST_NO_GCC=1            hide gcc/cc/clang from shutil.which
  OPENMBOT_TEST_NO_NODE=1           hide node from shutil.which
  OPENMBOT_TEST_NO_MODULES=a,b      make `import a` / `import b` fail
"""
import builtins
import os
import shutil

_HIDDEN = set()
if os.environ.get("OPENMBOT_TEST_NO_GCC"):
    _HIDDEN |= {"gcc", "cc", "clang", "c99", "cl"}
if os.environ.get("OPENMBOT_TEST_NO_NODE"):
    _HIDDEN |= {"node", "nodejs"}
_NO_MODULES = {m for m in os.environ.get("OPENMBOT_TEST_NO_MODULES", "").split(",") if m}

if _HIDDEN:
    _which = shutil.which

    def _filtered_which(cmd, *args, **kwargs):
        stem = os.path.splitext(os.path.basename(str(cmd)))[0]
        return None if stem in _HIDDEN else _which(cmd, *args, **kwargs)

    shutil.which = _filtered_which

if _NO_MODULES:
    _import = builtins.__import__

    def _blocking_import(name, *args, **kwargs):
        if name.split(".")[0] in _NO_MODULES:
            raise ImportError(f"{name} hidden by OPENMBOT_TEST_NO_MODULES")
        return _import(name, *args, **kwargs)

    builtins.__import__ = _blocking_import
