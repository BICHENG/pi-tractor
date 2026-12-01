import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import runpy
import tarfile


def shape(value):
    if isinstance(value, dict):
        return {key: shape(child) for key, child in sorted(value.items())}
    if isinstance(value, list):
        return [shape(child) for child in value]
    return type(value).__name__


def compatibility(repo: Path, base_sha: str) -> str:
    protected = [
        'config/chassis.ini', 'tools/image-packages.txt', 'tools/install_camera.sh',
        'tools/install_chassis_service.sh', 'tools/install_wifi.sh', 'tools/a733_updater.py',
    ]
    for directory in ('kernel', 'systemd'):
        protected.extend(path.relative_to(repo).as_posix() for path in (repo / directory).rglob('*') if path.is_file())
    digest = hashlib.sha256(base_sha.encode('ascii'))
    for name in sorted(protected):
        data = (repo / name).read_bytes()
        digest.update(name.encode() + b'\0' + hashlib.sha256(data).digest())
    cv_config = json.loads((repo / 'cvpilot/cvpilot_config.json').read_text(encoding='utf-8'))
    digest.update(json.dumps(shape(cv_config), separators=(',', ':')).encode())
    return digest.hexdigest()


def regular(name: str, contents: bytes, mode: int):
    info = tarfile.TarInfo(name)
    info.size = len(contents)
    info.mode = mode
    return info, io.BytesIO(contents)


def bundle(root: Path, revision: str, image_id: str, output: Path) -> None:
    if not re.fullmatch(r'[0-9a-f]{40}', revision) or not re.fullmatch(r'[0-9a-f]{64}', image_id):
        raise ValueError('Invalid release revision or image compatibility ID')
    updater = Path(__file__).with_name('a733_updater.py')
    paths = sorted(runpy.run_path(str(updater))['PAYLOAD_PATHS'])
    files, members = [], []
    for path in paths:
        source = root / path
        if source.is_symlink() or not source.is_file():
            raise ValueError(f'Missing regular runtime file {path}')
        contents = source.read_bytes()
        mode = 0o755 if source.stat().st_mode & 0o111 else 0o644
        files.append({'path': path, 'mode': mode, 'sha256': hashlib.sha256(contents).hexdigest()})
        members.append(regular(f'files/{path}', contents, mode))
    manifest = {'schema': 1, 'revision': revision, 'compatibility': image_id, 'files': files}
    with tarfile.open(output / f'pi-tractor-update-{revision}.tar.xz', 'w:xz', format=tarfile.USTAR_FORMAT, preset=3) as release:
        release.addfile(*regular('manifest.json', json.dumps(manifest, separators=(',', ':')).encode(), 0o644))
        for member in members:
            release.addfile(*member)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    actions = parser.add_subparsers(dest='action', required=True)
    identity = actions.add_parser('compatibility')
    identity.add_argument('repo', type=Path)
    identity.add_argument('base_sha')
    payload = actions.add_parser('bundle')
    payload.add_argument('root', type=Path)
    payload.add_argument('revision')
    payload.add_argument('image_id')
    payload.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.action == 'compatibility':
        print(compatibility(args.repo, args.base_sha))
    else:
        bundle(args.root, args.revision, args.image_id, args.output)
