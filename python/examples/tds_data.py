"""Where tiny-differentiable-simulator's data folder is: next to a checkout's python/examples, or the copy pip
installs with pytinydiffsim (the pytinydiffsim_data package)."""

import os


def data_dir():
    repo = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data"))
    if os.path.isdir(repo):
        return repo
    try:
        import pytinydiffsim_data
        return list(pytinydiffsim_data.__path__)[0]
    except ImportError:
        return repo


def data_path(*parts):
    """A file in the data folder, such as data_path("laikago", "laikago_toes_zup.urdf")."""
    return os.path.join(data_dir(), *parts)
