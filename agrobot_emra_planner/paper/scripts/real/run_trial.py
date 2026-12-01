#!/usr/bin/env python3
import runpy, os, sys
runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'real_trial.py'), run_name='__main__')
