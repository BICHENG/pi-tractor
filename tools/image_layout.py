import argparse
import hashlib
import lzma
from pathlib import Path
import struct
import subprocess


SECTOR_BYTES = 512
PARTITION_OFFSET = 65_536 * SECTOR_BYTES
PARTITION_ENTRY = 446
CHUNK = 8 * 1024 * 1024


def partition_length(boot: bytes) -> int:
    sector, length = struct.unpack_from('<II', boot, PARTITION_ENTRY + 8)
    if (boot[510:512] != b'\x55\xaa' or boot[PARTITION_ENTRY + 4] != 0x83
            or len(boot) != PARTITION_OFFSET or sector * SECTOR_BYTES != PARTITION_OFFSET
            or any(boot[PARTITION_ENTRY + 16:510]) or not length):
        raise ValueError('Unexpected Orange Pi MBR or partition layout')
    return length * SECTOR_BYTES


def split(archive: Path, expected_sha256: str, staging: Path) -> None:
    with archive.open('rb') as compressed:
        if hashlib.file_digest(compressed, 'sha256').hexdigest() != expected_sha256:
            raise ValueError('Base image SHA-256 mismatch')
    with lzma.open(archive, 'rb') as source, (staging / 'root.ext4').open('wb') as root:
        boot = source.read(PARTITION_OFFSET)
        remaining = partition_length(boot)
        (staging / 'boot.bin').write_bytes(boot)
        while remaining:
            data = source.read(min(CHUNK, remaining))
            if not data:
                raise ValueError('Base image ended before the root partition')
            root.write(data)
            remaining -= len(data)
        if source.read(1):
            raise ValueError('Unexpected data after the base root partition')
    with (staging / 'root.ext4').open('rb') as root:
        root.seek(1024 + 56)
        if root.read(2) != b'\x53\xef':
            raise ValueError('Base image does not contain an ext4 root filesystem')


def pack(staging: Path, output: Path) -> None:
    boot = bytearray((staging / 'boot.bin').read_bytes())
    partition_length(boot)
    partition = staging / 'root.ext4'
    size = partition.stat().st_size
    if size % SECTOR_BYTES or size + PARTITION_OFFSET > 15_635_841_024:
        raise ValueError('Built image does not fit a 16 GB microSD')
    struct.pack_into('<I', boot, PARTITION_ENTRY + 12, size // SECTOR_BYTES)

    temporary = output.with_suffix('.xz.partial')
    digest = hashlib.sha256(boot)
    try:
        with temporary.open('wb') as compressed, subprocess.Popen(
            ['xz', '-T4', '-1', '-c'], stdin=subprocess.PIPE, stdout=compressed,
        ) as xz:
            xz.stdin.write(boot)
            with partition.open('rb') as root:
                while data := root.read(CHUNK):
                    digest.update(data)
                    xz.stdin.write(data)
            xz.stdin.close()
            if xz.wait():
                raise RuntimeError('Image compression failed')

        print('Verifying the complete decompressed image', flush=True)
        with subprocess.Popen(['xz', '-dc', str(temporary)], stdout=subprocess.PIPE) as decoded:
            readback = hashlib.file_digest(decoded.stdout, 'sha256')
            if decoded.wait() or readback.digest() != digest.digest():
                raise RuntimeError('Compressed image did not match the generated media')
        with temporary.open('rb') as compressed:
            checksum = hashlib.file_digest(compressed, 'sha256').hexdigest()
        temporary.replace(output)
        output.with_suffix('.xz.sha256').write_text(f'{checksum}  {output.name}\n', encoding='utf-8')
        print(f'{output.name}  SHA-256 {checksum}', flush=True)
    finally:
        temporary.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Split or pack the Orange Pi Zero 3W boot and root partitions')
    modes = parser.add_subparsers(dest='mode', required=True)
    unpacker = modes.add_parser('split')
    unpacker.add_argument('archive', type=Path)
    unpacker.add_argument('expected_sha256')
    unpacker.add_argument('staging', type=Path)
    packer = modes.add_parser('pack')
    packer.add_argument('staging', type=Path)
    packer.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.mode == 'split':
        split(args.archive, args.expected_sha256, args.staging)
    else:
        pack(args.staging, args.output)
