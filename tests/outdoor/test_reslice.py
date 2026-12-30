import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.outdoor import reslice


class LinkedMeasurements(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name).resolve()
        self.old, self.new = self.base/'hs5', self.base/'hs5z22'
        self.old.mkdir()
        self.new.mkdir()
        self.filename = Path("a")/"measurement.json"
        (self.old/"a").mkdir()
        (self.old/self.filename).write_bytes(b"calibrated")
        self.digest = hashlib.sha256(b"calibrated").hexdigest()

    def test_identity(self):
        reslice.link_checked(self.old, self.new, self.filename, self.digest)
        self.assertTrue((self.old/self.filename).samefile(self.new/self.filename))
        with self.assertRaises(FileExistsError):
            reslice.link_checked(self.old, self.new, self.filename, self.digest)
        self.assertEqual((self.old/self.filename).read_bytes(), b"calibrated")

    def test_input_and_escape(self):
        for path, sha in [(self.filename, "0"*64), (self.old/self.filename, self.digest),
                          (Path("..")/self.old.name/self.filename, self.digest)]:
            with self.assertRaises(ValueError):
                reslice.link_checked(self.old, self.new, path, sha)
        self.assertFalse((self.new/self.filename).exists())

    def test_registered_sources_only(self):
        for source, z in [(self.old, 3.2), (self.old, 2.2), (self.old, 1.8), (self.new, 1.9),
                          (self.old, float("nan")), (self.base/"D", 1.9)]:
            with self.assertRaises(ValueError):
                reslice.reproject(source, z)
        self.assertEqual(list(self.new.iterdir()), [])
