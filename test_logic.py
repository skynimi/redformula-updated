#!/usr/bin/env python3
"""Run hardware-free control, calculation and mocked-output regression tests."""
from pathlib import Path
import unittest

if __name__ == '__main__':
    suite = unittest.defaultTestLoader.discover(str(Path(__file__).parent / 'tests'))
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)
    print('\nALL CHECKS PASSED (software/mocked hardware only)')
