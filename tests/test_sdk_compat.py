"""Catch viam-sdk API changes before they reach a robot.

A new viam-sdk can add an abstract method to a component API (0.86 added
``PowerSensor.get_properties``) or start passing new keyword arguments to an existing one.
The module installs the newest SDK that requirements.txt allows, so these checks run every
model against the installed SDK rather than trusting a hand-kept list.
"""

import importlib
import inspect
import os
import sys

import pytest
from test_models import ALL
from viam.resource.registry import Registry

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
importlib.import_module("main")  # registers every model exactly as the module does


def _registered():
    """Every model class this module registers, found through the SDK's registry."""
    out = {}
    for key, creator in Registry.REGISTERED_RESOURCE_CREATORS().items():
        cls = getattr(creator.creator, "__self__", None)
        if isinstance(cls, type) and str(cls.MODEL).startswith("viam:agibot:"):
            out[key] = cls
    return out


def test_every_registered_model_is_tested():
    assert set(_registered().values()) == set(ALL)


@pytest.mark.parametrize("cls", ALL, ids=lambda c: str(c.MODEL))
def test_implements_every_abstract_method(cls):
    assert not cls.__abstractmethods__, f"{cls.MODEL} lacks {sorted(cls.__abstractmethods__)}"


def _api_base(cls):
    """The SDK component/service class whose API ``cls`` implements (e.g. PowerSensor)."""
    return next(b for b in cls.__mro__ if b.__dict__.get("API") is not None and b.__module__.startswith("viam."))


@pytest.mark.parametrize("cls", ALL, ids=lambda c: str(c.MODEL))
def test_methods_accept_sdk_arguments(cls):
    """The SDK's gRPC service calls our methods with the arguments its base class declares."""
    base = _api_base(cls)
    problems = []
    for name, sdk_fn in inspect.getmembers(base, inspect.iscoroutinefunction):
        if name.startswith("_") or name not in dir(cls):
            continue
        ours = inspect.signature(getattr(cls, name)).parameters
        if any(p.kind is p.VAR_KEYWORD for p in ours.values()):
            continue
        for pname, p in inspect.signature(sdk_fn).parameters.items():
            if p.kind is p.KEYWORD_ONLY and pname not in ours:
                problems.append(f"{name}() has no {pname!r} or **kwargs")
    assert not problems, f"{cls.MODEL} ({base.__name__}): {problems}"
