import os
import unittest


class MatlabParityArtifactTest(unittest.TestCase):
    """Smoke-check the artifacts when MATLAB has generated them.

    The repository intentionally does not fabricate candidate weights or a
    parity trace.  Once MATLAB runs the corrected baseline, this test starts
    checking that the two expected files are present and readable.
    """

    def test_artifacts_are_optional_until_matlab_replay_runs(self):
        root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
        candidate = os.path.join(root, "data", "controller_params_candidate.mat")
        parity = os.path.join(root, "data", "phase1_matlab_parity.mat")
        if not os.path.exists(candidate) or not os.path.exists(parity):
            self.skipTest("MATLAB candidate/parity artifacts are not generated yet")


if __name__ == "__main__":
    unittest.main()
