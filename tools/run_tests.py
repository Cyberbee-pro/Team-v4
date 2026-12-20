#!/usr/bin/env python3
"""Run pure-Python unit checks without ROS or pytest."""
from pathlib import Path
import sys
import runpy
import unittest
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/airmouse_navigation'))
ns=runpy.run_path(str(root/'src/airmouse_navigation/test/test_planner.py'))
suite=unittest.TestSuite(unittest.FunctionTestCase(fn,description=name)
                        for name,fn in ns.items() if name.startswith('test_') and callable(fn))
if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
    sys.exit(1)
