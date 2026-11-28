"""Offline release image checks with temporary Ed25519 fixture keys."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


TOOL = Path(__file__).resolve().parents[2] / "tools" / "release_image_signature.py"
PROFILE = "QUAD_X4-STM32H723ZGT6-BENCH"
COMMIT = "0123456789abcdef0123456789abcdef01234567"


class ReleaseImageTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        self.image = root / "Flight.bin"
        self.image.write_bytes(b"deterministic Flight image fixture" * 32)
        self.envelope = root / "release.json"
        self.private_key, self.public_key = self.create_key(root, "test")
        _, self.wrong_public = self.create_key(root, "other")

    def create_key(self, root, name):
        private = root / f"{name}.pem"
        public = root / f"{name}.pub"
        subprocess.run(["openssl", "genpkey", "-algorithm", "ED25519", "-out", str(private)],
                       capture_output=True, check=True)
        subprocess.run(["openssl", "pkey", "-in", str(private), "-pubout", "-out", str(public)],
                       capture_output=True, check=True)
        return private, public

    def run_tool(self, action, key, *extra):
        return subprocess.run(
            [sys.executable, str(TOOL), action, "--image", str(self.image),
             "--envelope", str(self.envelope), "--key", str(key), *extra],
            capture_output=True, text=True,
        )

    def sign(self, version=5):
        result = self.run_tool("sign", self.private_key, "--profile", PROFILE,
                               "--commit", COMMIT, "--security-version", str(version))
        self.assertEqual(result.returncode, 0, result.stderr)

    def verify(self, minimum=5, profile=PROFILE, key=None, commit=COMMIT):
        return self.run_tool("verify", key or self.public_key, "--profile", profile,
                             "--commit", commit, "--min-security-version", str(minimum))

    def test_valid_package(self):
        self.sign()
        self.assertEqual(self.verify().returncode, 0)

    def test_tamper_and_wrong_trust_root(self):
        self.sign()
        self.assertNotEqual(self.verify(key=self.wrong_public).returncode, 0)
        original = self.image.read_bytes()
        self.image.write_bytes(b"a" + original[1:])
        self.assertNotEqual(self.verify().returncode, 0)
        self.image.write_bytes(original)
        data = json.loads(self.envelope.read_text())
        data["manifest"]["security_version"] += 1
        self.envelope.write_text(json.dumps(data))
        self.assertNotEqual(self.verify().returncode, 0)

    def test_reject_downgrade_wrong_profile_and_wrong_commit(self):
        self.sign()
        self.assertNotEqual(self.verify(minimum=6).returncode, 0)
        self.assertNotEqual(self.verify(profile="wrong-profile").returncode, 0)
        self.assertNotEqual(self.verify(commit="0" * 40).returncode, 0)

    def test_reject_duplicate_fields_and_output_replacement(self):
        self.sign()
        original = self.envelope.read_text()
        second = self.run_tool("sign", self.private_key, "--profile", PROFILE,
                               "--commit", COMMIT, "--security-version", "1")
        self.assertNotEqual(second.returncode, 0)
        self.assertEqual(self.envelope.read_text(), original)
        self.envelope.write_text('{"signature":"" ,' + original[1:])
        self.assertNotEqual(self.verify().returncode, 0)

    def test_reject_other_key_types(self):
        wrong = Path(self.temp.name) / "x25519.pem"
        subprocess.run(["openssl", "genpkey", "-algorithm", "X25519", "-out", str(wrong)],
                       capture_output=True, check=True)
        result = self.run_tool("sign", wrong, "--profile", PROFILE,
                               "--commit", COMMIT, "--security-version", "5")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Ed25519 key is required", result.stderr)
        self.assertFalse(self.envelope.exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
