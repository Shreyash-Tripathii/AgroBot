#!/usr/bin/env python3
"""
autonomy_emra.launch.py  -  the EMRA stack: exactly `autonomy.launch.py stack:=emra` (same modes and arguments).
Kept as its own command so autonomy_manager, the task scripts and the docs keep working.

EMRA stack = EMRA localizer (no AMCL, no mandatory spin) + EMRA controller + EMRA smoother, all parameters in
config/nav2_params_emra.yaml (see autonomy.launch.py).
"""
import importlib.util
import os

_spec = importlib.util.spec_from_file_location(
    'agrobot_autonomy_launch', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'autonomy.launch.py'))
_base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_base)


def generate_launch_description():
    return _base.generate_launch_description(default_stack='emra')
