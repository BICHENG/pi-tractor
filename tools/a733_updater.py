#!/usr/bin/env python3
import argparse
import fcntl
import hashlib
import http.client
import json
import logging
import lzma
import os
from pathlib import Path
import re
import shutil
import stat
import tarfile
import tempfile
from contextlib import nullcontext
from typing import NamedTuple
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener


PAYLOAD_PATHS = (
    "root/a733_chassis_ws.py",
    "root/a733_chassis_node.py",
    "root/a733_ros_adapter.sh",
    "root/src/chassisd/chassisd",
    "root/webui/index.html",
    "root/cvpilot/processor.py",
    "root/cvpilot/bev_segmentation.py",
    "root/cvpilot/course_benchmark.py",
    "root/cvpilot/course_map.py",
    "root/cvpilot/course_obstacles.py",
    "root/cvpilot/course_speed.py",
    "root/cvpilot/course_trial.py",
    "root/cvpilot/lidar_nav.py",
    "root/cvpilot/mapped_course.py",
    "root/cvpilot/session.py",
    "root/cvpilot/run.sh",
    "usr/local/bin/a733-camera-stream",
    "usr/local/bin/a733-bev-stream",
    "usr/local/bin/mediamtx",
    "usr/local/lib/a733-wifi/a733_network.py",
    "usr/local/lib/a733-wifi/a733_wifi_ap.py",
    "usr/local/lib/a733-wifi/network.html",
)
REVISION_PATH = "etc/pi-tractor-revision"
COMPATIBILITY_PATH = "etc/pi-tractor-image-compatibility"
STATE_DIRECTORY = Path("/var/lib/a733-update")
RELEASE_URL = "https://api.github.com/repos/BICHENG/pi-tractor/releases/latest"
ASSET_URL = "https://github.com/BICHENG/pi-tractor/releases/download/latest/"
DOWNLOAD_HOSTS = {
    "github.com", "api.github.com", "release-assets.githubusercontent.com", "objects.githubusercontent.com",
}
REVISION_PATTERN = re.compile(r"[0-9a-f]{40}")
DIGEST_PATTERN = re.compile(r"[0-9a-f]{64}")
ASSET_PATTERN = re.compile(r"pi-tractor-update-([0-9a-f]{40})\.tar\.xz")
MIB = 1024 * 1024
MAX_ASSET_SIZE = 96 * MIB
MAX_TAR_SIZE = 192 * MIB
CHUNK_SIZE = 256 * 1024
REGULAR_MODES = {0o644, 0o755}


class UpdateError(Exception):
    pass


class IncompatibleUpdate(UpdateError):
    pass


class Asset(NamedTuple):
    revision: str
    sha256: str
    size: int

    def header(self):
        return f"{self.revision} {self.sha256} {self.size}\n".encode("ascii")


class GitHubRedirects(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        url = urlsplit(newurl)
        if url.scheme != "https" or url.netloc.lower() not in DOWNLOAD_HOSTS:
            raise UpdateError("GitHub redirected the download outside its HTTPS asset hosts")
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def github_get(url, accept):
    request = Request(url, headers={"User-Agent": "pi-tractor-updater/1", "Accept": accept})
    return build_opener(GitHubRedirects()).open(request, timeout=30)


def decode_json(data):
    try:
        result = json.loads(data)
    except (ValueError, RecursionError) as exc:
        raise UpdateError("Invalid JSON in update metadata") from exc
    if not isinstance(result, dict):
        raise UpdateError("Invalid update metadata")
    return result


def release_asset():
    try:
        with github_get(RELEASE_URL, "application/vnd.github+json") as response:
            metadata = response.read(MIB + 1)
    except HTTPError as exc:
        if exc.code == 404:
            return None
        raise
    if len(metadata) > MIB:
        raise UpdateError("GitHub Release metadata exceeded 1 MiB")
    release = decode_json(metadata)
    if release.get("tag_name") != "latest" or release.get("draft") or release.get("prerelease"):
        raise UpdateError("The published GitHub Release must use the latest tag")
    if not isinstance(release.get("assets"), list):
        raise UpdateError("GitHub Release has no asset list")
    candidates = []
    for item in release["assets"]:
        if not isinstance(item, dict):
            raise UpdateError("Invalid GitHub asset metadata")
        name = item.get("name")
        match = ASSET_PATTERN.fullmatch(name) if isinstance(name, str) else None
        if match:
            candidates.append((item, match[1]))
    if not candidates:
        return None
    if len(candidates) != 1:
        raise UpdateError("Expected one application update asset in the latest GitHub Release")

    item, revision = candidates[0]
    size = item.get("size")
    digest = item.get("digest")
    if (
        item.get("state") != "uploaded"
        or item.get("browser_download_url") != ASSET_URL + item["name"]
        or type(size) is not int
        or not 0 < size <= MAX_ASSET_SIZE
        or not isinstance(digest, str)
        or not re.fullmatch(r"sha256:[0-9a-f]{64}", digest)
    ):
        raise UpdateError("GitHub asset has an invalid URL, length, or SHA-256 digest")
    return Asset(revision, digest.removeprefix("sha256:"), size)


def copy_digest(source, size, destination=None):
    digest = hashlib.sha256()
    while size:
        block = source.read(min(size, CHUNK_SIZE))
        if not block:
            raise UpdateError("Unexpected end of update file")
        digest.update(block)
        if destination is not None:
            destination.write(block)
        size -= len(block)
    return digest.hexdigest()


def verify_asset(source, asset, destination=None):
    digest = copy_digest(source, asset.size, destination)
    if source.read(1) or digest != asset.sha256:
        raise UpdateError("Application update failed GitHub size or SHA-256 verification")


def pending_asset(stream):
    match = re.fullmatch(rb"([0-9a-f]{40}) ([0-9a-f]{64}) ([0-9]{1,9})\n", stream.readline(128))
    if not match or not 0 < int(match[3]) <= MAX_ASSET_SIZE:
        raise UpdateError("Invalid staged update metadata")
    return Asset(match[1].decode("ascii"), match[2].decode("ascii"), int(match[3]))


def expand_xz(source, destination):
    decoder = lzma.LZMADecompressor(format=lzma.FORMAT_XZ, memlimit=128 * MIB)
    size = 0
    try:
        while not decoder.eof:
            block = b""
            if decoder.needs_input:
                block = source.read(CHUNK_SIZE)
                if not block:
                    raise UpdateError("Truncated XZ update archive")
            output = decoder.decompress(block, max_length=CHUNK_SIZE)
            size += len(output)
            if size > MAX_TAR_SIZE:
                raise UpdateError("Expanded update archive exceeded 192 MiB")
            destination.write(output)
    except lzma.LZMAError as exc:
        raise UpdateError("Invalid XZ update archive") from exc
    if decoder.unused_data or source.read(1):
        raise UpdateError("Unexpected data after the XZ stream")
    destination.seek(0)


def tar_member(stream):
    # USTAR headers keep metadata bounded and require no interpretation of tar extensions.
    header = stream.read(tarfile.BLOCKSIZE)
    try:
        entry = tarfile.TarInfo.frombuf(header, "utf-8", "strict")
    except (tarfile.HeaderError, UnicodeError) as exc:
        raise UpdateError("Invalid update tar header") from exc
    if entry.type not in (tarfile.REGTYPE, tarfile.AREGTYPE) or not 0 <= entry.size <= MAX_TAR_SIZE:
        raise UpdateError("The update archive must contain only regular files")
    return entry


def read_manifest(data, revision, compatibility):
    manifest = decode_json(data)
    if (
        type(manifest.get("schema")) is not int
        or manifest["schema"] != 1
        or manifest.get("revision") != revision
    ):
        raise UpdateError("Invalid update manifest schema or revision")
    fingerprint = manifest.get("compatibility")
    if not isinstance(fingerprint, str) or not DIGEST_PATTERN.fullmatch(fingerprint):
        raise UpdateError("Invalid update compatibility fingerprint")
    if fingerprint != compatibility:
        raise IncompatibleUpdate("This update requires a different pi-tractor base image")
    if not isinstance(manifest.get("files"), list):
        raise UpdateError("Invalid update manifest file list")
    files = {}
    for entry in manifest["files"]:
        if not isinstance(entry, dict):
            raise UpdateError("Invalid update manifest entry")
        path, mode, digest = entry.get("path"), entry.get("mode"), entry.get("sha256")
        if not isinstance(path, str) or path not in PAYLOAD_PATHS or path in files:
            raise UpdateError("Update manifest contains an unapproved or duplicate path")
        if type(mode) is not int or mode not in REGULAR_MODES:
            raise UpdateError("Update manifest contains an invalid file mode")
        if not isinstance(digest, str) or not DIGEST_PATTERN.fullmatch(digest):
            raise UpdateError("Invalid file SHA-256 in update manifest")
        files[path] = (mode, digest)
    if files.keys() != set(PAYLOAD_PATHS):
        raise UpdateError("Update manifest is missing required application files")
    return files


def unpack_update(source, asset, compatibility, workspace, output=None):
    with tempfile.TemporaryFile(dir=workspace) as raw:
        expand_xz(source, raw)
        entry = tar_member(raw)
        if entry.name != "manifest.json" or not 0 < entry.size <= 64 * 1024:
            raise UpdateError("Update archive must start with a manifest.json of at most 64 KiB")
        files = read_manifest(raw.read(entry.size), asset.revision, compatibility)
        raw.seek(-entry.size % tarfile.BLOCKSIZE, os.SEEK_CUR)
        for _ in range(len(PAYLOAD_PATHS)):
            entry = tar_member(raw)
            path = entry.name.removeprefix("files/")
            if path not in files or entry.name != f"files/{path}":
                raise UpdateError("Update archive contains an unapproved or duplicate file")
            mode, expected = files.pop(path)
            if entry.mode != mode:
                raise UpdateError(f"Archive file mode does not match the manifest for {path}")
            target = None if output is None else output / path
            if target is not None:
                target.parent.mkdir(parents=True, exist_ok=True)
            with nullcontext() if target is None else target.open("xb") as destination:
                digest = copy_digest(raw, entry.size, destination)
                if digest != expected:
                    raise UpdateError(f"File SHA-256 verification failed for {path}")
                if destination is not None:
                    os.fchmod(destination.fileno(), mode)
                    destination.flush()
                    os.fsync(destination.fileno())
            raw.seek(-entry.size % tarfile.BLOCKSIZE, os.SEEK_CUR)
        if raw.read(2 * tarfile.BLOCKSIZE) != bytes(2 * tarfile.BLOCKSIZE):
            raise UpdateError("Unexpected extra files or a truncated update archive")
        while padding := raw.read(CHUNK_SIZE):
            if padding.strip(b"\0"):
                raise UpdateError("Unexpected data after the update tar archive")


def approved_target(root, relative):
    target = root / relative
    for part in Path(relative).parts[:-1]:
        root /= part
        if not stat.S_ISDIR(root.lstat().st_mode):
            raise UpdateError(f"An application path is outside a regular directory: {relative}")
    if not stat.S_ISREG(target.lstat().st_mode):
        raise UpdateError(f"An application path is outside a regular file: {relative}")
    return target


def read_marker(root, relative, pattern):
    with approved_target(root, relative).open(encoding="ascii") as stream:
        value = stream.read(128).strip()
    if not pattern.fullmatch(value):
        raise UpdateError(f"Invalid image marker: {relative}")
    return value


def sync_directory(directory):
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def durable_replace(source, target):
    os.replace(source, target)
    sync_directory(target.parent)
    if source.parent != target.parent:
        sync_directory(source.parent)


def write_marker(path, value):
    with path.open("x", encoding="ascii") as stream:
        os.fchmod(stream.fileno(), 0o644)
        stream.write(value + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def discard_pending(state):
    (state / "pending").unlink(missing_ok=True)
    sync_directory(state)


def check_for_update(root, state, workspace):
    asset = release_asset()
    if asset is None:
        logging.info("No published pi-tractor application update is available")
        return
    revision = read_marker(root, REVISION_PATH, REVISION_PATTERN)
    if asset.revision == revision:
        discard_pending(state)
        logging.info("Application is current at %s", revision)
        return
    compatibility = read_marker(root, COMPATIBILITY_PATH, DIGEST_PATTERN)
    incompatible_marker = f"{compatibility} {asset.sha256}"
    incompatible = state / "incompatible"
    if incompatible.exists() and incompatible.read_text(encoding="ascii").strip() == incompatible_marker:
        logging.info("Application update %s requires a different base image", asset.revision)
        return
    pending = state / "pending"
    if pending.exists():
        with pending.open("rb") as stream:
            try:
                if pending_asset(stream) == asset:
                    logging.info("Application update %s is staged for the next boot", asset.revision)
                    return
            except UpdateError:
                pass

    download = workspace / "download"
    with download.open("x+b") as stream:
        stream.write(asset.header())
        offset = stream.tell()
        name = f"pi-tractor-update-{asset.revision}.tar.xz"
        with github_get(ASSET_URL + name, "application/octet-stream") as response:
            verify_asset(response, asset, stream)
        stream.seek(offset)
        try:
            unpack_update(stream, asset, compatibility, workspace)
        except IncompatibleUpdate as exc:
            discard_pending(state)
            marker = workspace / "incompatible"
            write_marker(marker, incompatible_marker)
            durable_replace(marker, incompatible)
            logging.warning("%s: %s", asset.revision, exc)
            return
        os.fsync(stream.fileno())
    durable_replace(download, pending)
    logging.info("Verified and staged application update %s for the next boot", asset.revision)


def recover_transaction(root, state, workspace):
    rollback = state / "rollback"
    if not rollback.exists():
        return
    restored = workspace / "restore"
    for path in (*PAYLOAD_PATHS, REVISION_PATH):
        original = rollback / path
        target = approved_target(root, path)
        if not target.samefile(original):
            link = restored / path
            link.parent.mkdir(parents=True, exist_ok=True)
            os.link(original, link)
            durable_replace(link, target)
    durable_replace(rollback, workspace / "recovered")
    logging.warning("Restored the previous pi-tractor application after an interrupted update")


def install_update(root, state, workspace, payload, revision):
    rollback = workspace / "backup"
    targets = {path: approved_target(root, path) for path in (*PAYLOAD_PATHS, REVISION_PATH)}
    (payload / REVISION_PATH).parent.mkdir()
    write_marker(payload / REVISION_PATH, revision)
    for path, target in targets.items():
        original = rollback / path
        original.parent.mkdir(parents=True, exist_ok=True)
        os.link(target, original)
    for directory, _, _ in os.walk(rollback, topdown=False):
        sync_directory(Path(directory))
    # The hard links keep all originals available until every replacement is durable.
    durable_replace(rollback, state / "rollback")
    for path, target in targets.items():
        durable_replace(payload / path, target)
    durable_replace(state / "rollback", workspace / "completed")


def apply_staged_update(root, state, workspace):
    recover_transaction(root, state, workspace)
    pending = state / "pending"
    if not pending.exists():
        return
    try:
        with pending.open("rb") as stream:
            asset = pending_asset(stream)
            if asset.revision == read_marker(root, REVISION_PATH, REVISION_PATTERN):
                discard_pending(state)
                return
            compatibility = read_marker(root, COMPATIBILITY_PATH, DIGEST_PATTERN)
            offset = stream.tell()
            verify_asset(stream, asset)
            stream.seek(offset)
            payload = workspace / "payload"
            unpack_update(stream, asset, compatibility, workspace, payload)
        install_update(root, state, workspace, payload, asset.revision)
    except (OSError, UpdateError, UnicodeError) as exc:
        recover_transaction(root, state, workspace)
        discard_pending(state)
        logging.warning("Skipped staged application update: %s", exc)
        return
    discard_pending(state)
    logging.info("Installed pi-tractor application revision %s", asset.revision)


def run(action, root=Path("/"), state=STATE_DIRECTORY):
    state.mkdir(mode=0o700, exist_ok=True)
    info = state.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
        raise UpdateError("The update state directory must be private")
    with (state / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for old_workspace in state.glob("work-*"):
            shutil.rmtree(old_workspace)
        with tempfile.TemporaryDirectory(dir=state, prefix="work-") as workspace:
            action(root, state, Path(workspace))


def main():
    parser = argparse.ArgumentParser(description="Stage or apply a pi-tractor application update")
    parser.add_argument("action", choices=("check", "apply"))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    action = check_for_update if args.action == "check" else apply_staged_update
    try:
        run(action)
    except HTTPError as exc:
        logging.error("GitHub returned HTTP %d. pi-tractor will retry at the next check", exc.code)
        return 1
    except (OSError, URLError, http.client.HTTPException, UpdateError, UnicodeError) as exc:
        logging.error("pi-tractor update %s failed: %s", args.action, exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
