try:
    from .extension import VirtualOpenCRExtension  # noqa: F401  (inside Kit only)
except ImportError:  # plain Python (tests, kinematic runs): native.py only
    pass
