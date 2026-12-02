"""Optional observers (debug visualisation etc.). The controller works identically without any.

An observer is any object with `on_step(ctx)`, read-only by contract. It is discovered, never imported
by name from the core: for each module in `CFG.plugins.optional_modules` we try to import it and call its
`create_observer()` factory. Missing module => silently skipped. A crashing observer is dropped, so a
debug tool can never take the robot down.

To remove the visualiser entirely: delete the `viz/` folder (no code edits needed), or set the
environment variable ELLO_VIZ=0 to keep it on disk but skip loading it.
"""

import importlib
import os
import sys

from .config import CFG


class ObserverHub:
    def __init__(self, observers=()):
        self._observers = list(observers)

    def notify(self, ctx):
        for obs in list(self._observers):
            try:
                obs.on_step(ctx)
            except Exception as exc:  # noqa: BLE001 - observers must never break control
                print(f"observer {type(obs).__name__} disabled: {exc!r}", file=sys.stderr)
                self._observers.remove(obs)

    def __len__(self):
        return len(self._observers)


def load_observers():
    if os.environ.get(CFG.plugins.disable_env_var) == "0":
        return ObserverHub()
    found = []
    for module_name in CFG.plugins.optional_modules:
        try:
            module = importlib.import_module(module_name)
        except ModuleNotFoundError as exc:
            if exc.name != module_name:      # the plugin exists but one of ITS imports is missing
                print(f"plugin '{module_name}' failed to load: {exc!r}", file=sys.stderr)
            continue
        except Exception as exc:  # noqa: BLE001
            print(f"plugin '{module_name}' failed to load: {exc!r}", file=sys.stderr)
            continue
        factory = getattr(module, "create_observer", None)
        if factory is None:
            continue
        try:
            found.append(factory())
        except Exception as exc:  # noqa: BLE001
            print(f"plugin '{module_name}' failed to start: {exc!r}", file=sys.stderr)
    return ObserverHub(found)
