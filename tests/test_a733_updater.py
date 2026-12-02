import hashlib
import io
import json
import os
from pathlib import Path
import stat
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import URLError


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import a733_updater as updater


OLD = "1" * 40
NEW = "2" * 40
FINGERPRINT = "3" * 64
MODE = 0o755
DATA_PATHS = (
    "etc/netplan/70-a733-wifi.yaml",
    "etc/mediamtx.yml",
    "etc/a733-camera.env",
    "root/config/chassis.ini",
    "root/cvpilot/cvpilot_config.json",
    "root/cvpilot/runs/recording.mp4",
    "var/lib/pi-tractor/course/map.npz",
    "var/lib/pi-tractor/course/open-line.npz",
    "var/lib/pi-tractor/course/open-line.json",
    "var/lib/pi-tractor/course/speed-calibration.json",
    "var/lib/pi-tractor/course/runs/fixed-recorded/trace.jsonl",
    "var/lib/tailscale/tailscaled.state",
)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def new_contents(path):
    return f"Updated application file {path}\n".encode()


def bundle(revision=NEW, compatibility=FINGERPRINT, override=None, extra=None, manifest_entry=None):
    entries = [
        {"path": path, "mode": MODE, "sha256": sha256(new_contents(path))}
        for path in updater.PAYLOAD_PATHS
    ]
    if manifest_entry is not None:
        entries.append(manifest_entry)
    manifest = {"schema": 1, "revision": revision, "compatibility": compatibility, "files": entries}
    result = io.BytesIO()
    with tarfile.open(fileobj=result, mode="w:xz", format=tarfile.USTAR_FORMAT) as archive:
        add_file(archive, "manifest.json", json.dumps(manifest).encode())
        for path in updater.PAYLOAD_PATHS:
            contents = new_contents(path) if override is None else override.get(path, new_contents(path))
            add_file(archive, f"files/{path}", contents, mode=MODE)
        if extra is not None:
            archive.addfile(extra, io.BytesIO(bytes(extra.size)))
    return result.getvalue()


def add_file(archive, name, data, mode=0o644):
    entry = tarfile.TarInfo(name)
    entry.size = len(data)
    entry.mode = mode
    archive.addfile(entry, io.BytesIO(data))


def asset_metadata(revision, contents, digest=None):
    name = f"pi-tractor-update-{revision}.tar.xz"
    return {
        "name": name,
        "size": len(contents),
        "digest": "sha256:" + (digest or sha256(contents)),
        "state": "uploaded",
        "browser_download_url": updater.ASSET_URL + name,
    }


def release_metadata(*assets):
    return json.dumps({"tag_name": "latest", "draft": False, "prerelease": False, "assets": assets}).encode()


class UpdaterTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.state = self.root / "var/lib/a733-update"
        self.state.parent.mkdir(parents=True)
        for path in (*updater.PAYLOAD_PATHS, *DATA_PATHS):
            target = self.root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(f"Existing file {path}\n".encode())
            target.chmod(0o600)
        (self.root / updater.REVISION_PATH).write_text(OLD + "\n", encoding="ascii")
        (self.root / updater.COMPATIBILITY_PATH).write_text(FINGERPRINT + "\n", encoding="ascii")

    def stage(self, contents=None, revision=NEW, digest=None):
        contents = contents if contents is not None else bundle(revision=revision)
        metadata = asset_metadata(revision, contents, digest)

        def respond(url, accept):
            if url == updater.RELEASE_URL:
                self.assertEqual(accept, "application/vnd.github+json")
                return io.BytesIO(release_metadata(metadata, {"name": "factory.img.xz"}))
            self.assertEqual(url, metadata["browser_download_url"])
            self.assertEqual(accept, "application/octet-stream")
            return io.BytesIO(contents)

        with patch.object(updater, "github_get", side_effect=respond):
            updater.run(updater.check_for_update, self.root, self.state)

    def assert_files(self, paths, updated=False):
        for path in paths:
            target = self.root / path
            expected = new_contents(path) if updated else f"Existing file {path}\n".encode()
            self.assertEqual(target.read_bytes(), expected)
            self.assertEqual(stat.S_IMODE(target.stat().st_mode), MODE if updated else 0o600)

    def assert_revision(self, revision):
        self.assertEqual((self.root / updater.REVISION_PATH).read_text(encoding="ascii"), revision + "\n")

    def test_stage_then_apply_offline_preserves_data(self):
        self.stage()
        self.assertTrue((self.state / "pending").is_file())
        self.assert_files(updater.PAYLOAD_PATHS)
        self.assert_revision(OLD)

        with patch.object(updater, "github_get", side_effect=AssertionError("Boot apply needs no network")):
            updater.run(updater.apply_staged_update, self.root, self.state)
            updater.run(updater.apply_staged_update, self.root, self.state)
        self.assert_files(updater.PAYLOAD_PATHS, updated=True)
        self.assert_files(tuple(f"root/cvpilot/{name}.py" for name in (
            "course_benchmark", "course_map", "course_speed", "course_trial", "lidar_nav", "mapped_course",
        )), updated=True)
        self.assert_files(DATA_PATHS)
        self.assert_revision(NEW)
        self.assertFalse((self.state / "pending").exists())

    def test_rejects_unapproved_manifest_and_tar_paths(self):
        foreign_path = {"path": "etc/netplan/70-a733-wifi.yaml", "mode": 0o644, "sha256": "0" * 64}
        with self.assertRaisesRegex(updater.UpdateError, "unapproved or duplicate path"):
            self.stage(bundle(manifest_entry=foreign_path))
        unexpected = tarfile.TarInfo("files/../etc/netplan/70-a733-wifi.yaml")
        with self.assertRaisesRegex(updater.UpdateError, "Unexpected extra files"):
            self.stage(bundle(extra=unexpected))
        self.assertFalse((self.state / "pending").exists())
        self.assert_files(DATA_PATHS)

    def test_rejects_non_regular_archive_member(self):
        raw = io.BytesIO()
        with tarfile.open(fileobj=raw, mode="w:xz", format=tarfile.USTAR_FORMAT) as archive:
            entry = tarfile.TarInfo("manifest.json")
            entry.type = tarfile.SYMTYPE
            entry.linkname = "outside"
            archive.addfile(entry)
        with self.assertRaisesRegex(updater.UpdateError, "only regular files"):
            self.stage(raw.getvalue())
        self.assertFalse((self.state / "pending").exists())

    def test_rejects_wrong_asset_and_file_digests(self):
        with self.assertRaisesRegex(updater.UpdateError, "GitHub size or SHA-256"):
            self.stage(digest="0" * 64)
        with self.assertRaisesRegex(updater.UpdateError, "File SHA-256 verification failed"):
            self.stage(bundle(override={updater.PAYLOAD_PATHS[0]: b"Corrupt file"}))
        self.assertFalse((self.state / "pending").exists())
        self.assert_files(updater.PAYLOAD_PATHS)

    def test_rejects_ambiguous_release_without_downloading(self):
        contents = bundle()
        assets = [asset_metadata(NEW, contents), asset_metadata("0" * 40, contents)]
        with patch.object(updater, "github_get", return_value=io.BytesIO(release_metadata(*assets))) as get:
            with self.assertRaisesRegex(updater.UpdateError, "Expected one application update asset"):
                updater.run(updater.check_for_update, self.root, self.state)
        get.assert_called_once_with(updater.RELEASE_URL, "application/vnd.github+json")
        self.assertFalse((self.state / "pending").exists())

    def test_download_failure_preserves_previous_verified_update(self):
        self.stage()
        pending = (self.state / "pending").read_bytes()
        another = "4" * 40
        metadata = io.BytesIO(release_metadata(asset_metadata(another, bundle(revision=another))))
        with patch.object(updater, "github_get", side_effect=[metadata, URLError("offline")]):
            with self.assertRaisesRegex(URLError, "offline"):
                updater.run(updater.check_for_update, self.root, self.state)
        self.assertEqual((self.state / "pending").read_bytes(), pending)
        self.assert_files(updater.PAYLOAD_PATHS)
        self.assert_files(DATA_PATHS)
        self.assert_revision(OLD)

    def test_different_image_is_skipped_without_downloading_again(self):
        contents = bundle(compatibility="5" * 64)
        self.stage(contents)
        self.assertFalse((self.state / "pending").exists())
        response = io.BytesIO(release_metadata(asset_metadata(NEW, contents)))
        with patch.object(updater, "github_get", return_value=response) as get:
            updater.run(updater.check_for_update, self.root, self.state)
        get.assert_called_once_with(updater.RELEASE_URL, "application/vnd.github+json")
        self.assert_revision(OLD)

    def test_corrupt_staged_bundle_is_discarded_without_touching_files(self):
        self.stage()
        with (self.state / "pending").open("ab") as stream:
            stream.write(b"unverified data")
        updater.run(updater.apply_staged_update, self.root, self.state)
        self.assert_files(updater.PAYLOAD_PATHS)
        self.assert_files(DATA_PATHS)
        self.assert_revision(OLD)
        self.assertFalse((self.state / "pending").exists())

    def test_target_symlink_leaves_existing_data_in_place(self):
        self.stage()
        target = self.root / updater.PAYLOAD_PATHS[0]
        target.unlink()
        target.symlink_to(self.root / DATA_PATHS[0])
        updater.run(updater.apply_staged_update, self.root, self.state)
        self.assertTrue(target.is_symlink())
        self.assert_files(updater.PAYLOAD_PATHS[1:])
        self.assert_files(DATA_PATHS)
        self.assert_revision(OLD)

    def test_error_partway_through_install_restores_existing_files_and_modes(self):
        self.stage()
        replace = updater.durable_replace
        fail_at = self.root / updater.PAYLOAD_PATHS[1]

        def interrupted(source, target):
            if target == fail_at:
                raise OSError("simulated write failure")
            replace(source, target)

        with patch.object(updater, "durable_replace", side_effect=interrupted):
            updater.run(updater.apply_staged_update, self.root, self.state)
        self.assert_files(updater.PAYLOAD_PATHS)
        self.assert_files(DATA_PATHS)
        self.assert_revision(OLD)
        self.assertFalse((self.state / "rollback").exists())

    def test_interrupted_process_leaves_recoverable_transaction(self):
        self.stage()
        replace = updater.durable_replace
        replaced = self.root / updater.PAYLOAD_PATHS[0]

        def interrupted(source, target):
            replace(source, target)
            if target == replaced:
                os._exit(75)

        child = os.fork()
        if child == 0:
            with patch.object(updater, "durable_replace", side_effect=interrupted):
                updater.run(updater.apply_staged_update, self.root, self.state)
            os._exit(1)
        _, status = os.waitpid(child, 0)
        self.assertEqual(os.waitstatus_to_exitcode(status), 75)
        self.assertTrue((self.state / "rollback").is_dir())
        self.assertEqual(replaced.read_bytes(), new_contents(updater.PAYLOAD_PATHS[0]))
        self.assert_revision(OLD)

        with self.assertLogs(level="WARNING") as messages:
            updater.run(updater.apply_staged_update, self.root, self.state)
        self.assertIn("Restored the previous pi-tractor application", "\n".join(messages.output))
        self.assert_files(updater.PAYLOAD_PATHS, updated=True)
        self.assert_files(DATA_PATHS)
        self.assert_revision(NEW)
        self.assertFalse((self.state / "rollback").exists())
        self.assertFalse(list(self.state.glob("work-*")))


if __name__ == "__main__":
    unittest.main()
