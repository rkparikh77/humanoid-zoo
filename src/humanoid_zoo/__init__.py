"""humanoid-zoo: run released humanoid controllers in CPU MuJoCo and score them on the same tests."""
from .controller import Controller, Spec
from .sim import Episode, Push, Rig, fallen

__version__ = "0.1.0"
__all__ = ["Controller", "Spec", "Rig", "Push", "Episode", "fallen"]
