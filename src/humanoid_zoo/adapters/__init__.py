"""Registry: controller name -> "module:Class". Add a line here for a new adapter."""
from importlib import import_module

from ..controller import Controller

REGISTRY = {
    "playground-g1": "humanoid_zoo.adapters.playground_g1:G1",
    "playground-t1": "humanoid_zoo.adapters.playground_t1:T1",
    "playground-berkeley": "humanoid_zoo.adapters.playground_berkeley:BerkeleyHumanoid",
    "playground-apollo": "humanoid_zoo.adapters.playground_apollo:Apollo",
    "builtin-puck": "humanoid_zoo.adapters.builtin:Puck",
}


def controller_class(name: str) -> type[Controller]:
    if name not in REGISTRY:
        raise KeyError(f"unknown controller {name!r}; choose from {sorted(REGISTRY)}")
    module, cls = REGISTRY[name].split(":")
    return getattr(import_module(module), cls)
