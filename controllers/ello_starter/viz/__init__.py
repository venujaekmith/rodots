"""Optional debug visualiser plugin (graph.json exporter + browser viewer).

Discovered by ello.observers via `create_observer()`. Nothing in the controller imports this package, so
deleting the whole `viz/` folder removes it with no other change.
"""

from .exporter import GraphExporter


def create_observer():
    return GraphExporter()
