"""Preflight and simulated workflow checks; never download dependencies."""
import os
from pathlib import Path
import platform
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).with_name("bootstrap-rtabmap-macos.sh").resolve()
APPLE_SILICON = platform.system() == "Darwin" and subprocess.run(
    ["/usr/sbin/sysctl", "-n", "hw.optional.arm64"],
    text=True, capture_output=True, timeout=5).stdout.strip() == "1"


class BootstrapTests(unittest.TestCase):
    def run_script(self, *arguments, **environment):
        command = ["bash", str(SCRIPT), *arguments]
        if APPLE_SILICON:
            command = ["/usr/bin/arch", "-arm64", "/bin/bash", str(SCRIPT), *arguments]
        return subprocess.run(command, env={**os.environ, **environment},
                              text=True, capture_output=True, timeout=15)

    def test_help_does_not_require_conda(self):
        result = self.run_script("--help", SLAM_CONDA_EXE="/missing/conda")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Downloads dependencies/source", result.stdout)

    def test_unknown_option_is_rejected(self):
        result = self.run_script("--unknown")
        self.assertEqual(result.returncode, 2)
        self.assertIn("unexpected arguments", result.stderr)

    @unittest.skipUnless(APPLE_SILICON, "Apple Silicon bootstrap preflight")
    def test_invalid_jobs_and_unsafe_roots_fail_before_installing(self):
        for jobs in ("0", "-1", "33", "99999999999999999999999", "4x"):
            result = self.run_script(SLAM_BUILD_JOBS=jobs)
            self.assertIn("SLAM_BUILD_JOBS must be", result.stderr)
            self.assertNotEqual(result.returncode, 0)
        for root in ("/", "/private/tmp", "/tmp/../Users", "/tmp/test;directory"):
            result = self.run_script(SLAM_RTAB_WORK_ROOT=root, SLAM_BUILD_JOBS="1")
            self.assertIn("work root", result.stderr)
            self.assertNotEqual(result.returncode, 0)

    @unittest.skipUnless(APPLE_SILICON, "Apple Silicon bootstrap preflight")
    def test_missing_conda_does_not_create_environment(self):
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="rtab-preflight-") as temporary:
            root = Path(temporary)
            result = self.run_script(SLAM_RTAB_WORK_ROOT=str(root),
                                     SLAM_CONDA_EXE="/missing/conda", SLAM_BUILD_JOBS="1")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("conda executable not found", result.stderr)
            self.assertEqual(list(root.iterdir()), [])

    @unittest.skipUnless(APPLE_SILICON, "Apple Silicon bootstrap preflight")
    def test_existing_non_repository_is_not_overwritten(self):
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="rtab-preflight-") as temporary:
            root = Path(temporary)
            source = root / "rtabmap"
            source.mkdir()
            marker = source / "user-data.txt"
            marker.write_text("keep me")
            result = self.run_script(SLAM_RTAB_WORK_ROOT=str(root),
                                     SLAM_CONDA_EXE="/usr/bin/true", SLAM_BUILD_JOBS="1")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("not a Git checkout", result.stderr)
            self.assertEqual(marker.read_text(), "keep me")
            self.assertFalse((root / "env").exists())

    @unittest.skipUnless(APPLE_SILICON, "Apple Silicon bootstrap preflight")
    def test_symlink_cannot_redirect_dependency_install(self):
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="rtab-preflight-") as temporary:
            root = Path(temporary)
            target = root / "other-environment"
            target.mkdir()
            (root / "env").symlink_to(target)
            result = self.run_script(SLAM_RTAB_WORK_ROOT=str(root),
                                     SLAM_CONDA_EXE="/usr/bin/true", SLAM_BUILD_JOBS="1")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("must not be a symlink", result.stderr)
            self.assertEqual(list(target.iterdir()), [])
            self.assertFalse((root / "rtabmap").exists())


@unittest.skipUnless(platform.system() == "Darwin", "macOS temporary-directory layout")
class BootstrapWorkflowTests(unittest.TestCase):
    def run_workflow(self, no_tests=False):
        # Simulate the external build tools, including a reused tests-OFF cache.
        # Run the actual script to check configuration and failure propagation.
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="rtab-workflow-") as temporary:
            root = Path(temporary).resolve()
            binaries = root / "env" / "bin"
            binaries.mkdir(parents=True)
            (root / "env" / "conda-meta").mkdir()
            (root / "env" / "conda-meta" / "history").touch()
            (root / "rtabmap" / ".git").mkdir(parents=True)
            (root / "sdk" / "usr" / "include").mkdir(parents=True)
            (root / "sdk" / "usr" / "lib").mkdir()
            (root / "sdk" / "usr" / "include" / "pthread.h").touch()
            (root / "sdk" / "usr" / "lib" / "libpthread.tbd").touch()
            (root / "sender").mkdir()
            (root / "sender" / "tests-enabled").write_text("OFF")
            commands = {
                "uname": 'if [[ "$1" == -s ]]; then echo Darwin; else echo arm64; fi',
                "xcrun": 'echo "$SLAM_RTAB_WORK_ROOT/sdk"',
                "git": 'if [[ "$3" == rev-parse ]]; then echo d069becc724905d6465a8758c40dae88e13bb9e8; fi',
                "conda": 'exit 0',
                "cmake": '''for arg in "$@"; do
    if [[ "$arg" == -DSLAM_BUILD_TESTS=ON ]]; then
        echo ON > "$SLAM_RTAB_WORK_ROOT/sender/tests-enabled"
    fi
done''',
                "ctest": '''[[ "$(cat "$SLAM_RTAB_WORK_ROOT/sender/tests-enabled")" == ON ]] || exit 42
if [[ "$SIMULATE_NO_TESTS" == 1 ]]; then
    for arg in "$@"; do
        [[ "$arg" != --no-tests=error ]] || exit 43
    done
fi''',
            }
            for name, body in commands.items():
                executable = binaries / name
                executable.write_text("#!/bin/bash\n" + body + "\n")
                executable.chmod(0o755)
            sender = root / "sender" / "rtabmap_rgbd_sender"
            sender.write_text("#!/bin/bash\nexit 0\n")
            sender.chmod(0o755)
            return subprocess.run(
                ["/bin/bash", str(SCRIPT)], text=True, capture_output=True, timeout=15,
                env={**os.environ, "PATH": str(binaries) + ":/usr/bin:/bin",
                     "SLAM_RTAB_WORK_ROOT": str(root), "SLAM_BUILD_JOBS": "1",
                     "SLAM_CONDA_EXE": str(binaries / "conda"),
                     "SIMULATE_NO_TESTS": "1" if no_tests else "0"})

    def test_reused_build_enables_tests(self):
        result = self.run_workflow()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("RTAB-Map sender ready", result.stdout)

    def test_missing_tests_prevent_success(self):
        result = self.run_workflow(no_tests=True)
        self.assertEqual(result.returncode, 43, result.stderr)
        self.assertNotIn("RTAB-Map sender ready", result.stdout)


if __name__ == "__main__":
    unittest.main()
