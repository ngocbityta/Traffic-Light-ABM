import cProfile
from importlib.machinery import EXTENSION_SUFFIXES
import os
from pathlib import Path
import pickle
import pstats
import subprocess
import sys
import unittest

from python_simulation import _native, python_sim


@unittest.skipUnless(python_sim.__file__.endswith(tuple(EXTENSION_SUFFIXES)),
                     "optional native extensions are not active")
class NativeBackendTests(unittest.TestCase):
    @unittest.skipUnless(_native.profile_requested(),
                         "profiling hooks are built only with LVL_NATIVE_PROFILE=1")
    def test_profile_visibility(self):
        sim = python_sim.LeVanLuongSimulator(seed=1)
        profile = cProfile.Profile()
        profile.runcall(sim.step, 75)
        calls = {key[2]: value[1] for key, value in pstats.Stats(profile).stats.items()}
        self.assertEqual(calls["_move"], 75)
        self.assertGreater(calls["_neighbors"], 0)

    def test_worker_checkpoint(self):
        sim = python_sim.LeVanLuongSimulator(seed=1)
        sim.step(75)
        resumed = pickle.loads(pickle.dumps(sim))
        self.assertEqual(sim.step(50), resumed.step(50))


class NativeBuildPathTests(unittest.TestCase):
    def test_profile_variant_has_its_own_build_directory(self):
        self.assertNotEqual(_native.build_path(True), _native.build_path(False))


class WithoutCythonTests(unittest.TestCase):
    """The Python sources must run where the ``cython`` package is not installed."""

    def test_import_and_step(self):
        code = """
import sys
class Missing:
    def find_spec(self, name, path=None, target=None):
        if name == "cython" or name.split(".")[0] == "Cython":
            raise ImportError(name)
sys.meta_path.insert(0, Missing())
from python_simulation import python_sim
sim = python_sim.LeVanLuongSimulator(seed=1)
sim.step(10)
print(type(python_sim.cython).__name__, sim.cycle)
"""
        root = Path(__file__).resolve().parents[1] / "simulation"
        done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                              env={**os.environ, "LVL_PURE_PYTHON": "1", "PYTHONPATH": str(root)})
        self.assertEqual(done.returncode, 0, done.stderr[-2000:])
        self.assertEqual(done.stdout.split(), ["_PythonAnnotations", "10"])
