"""manifest.txt of the package: one line per file, 'sha256 size path'. The laptop script uploads to the Jetson the
files whose line differs from the manifest the Jetson received last time."""
import hashlib
import sys
from pathlib import Path

SKIP = ('.venv/', 'logs/', 'state/', 'laptop/', 'field_data/', 'third_party/llama.cpp/', '.pytest_cache/')


def main(root):
    root = Path(root)
    lines = []
    for path in sorted(p for p in root.rglob('*') if p.is_file()):
        rel = path.relative_to(root).as_posix()
        if rel == 'manifest.txt' or rel.startswith(SKIP) or '__pycache__' in rel:
            continue
        digest = hashlib.sha256()
        with open(path, 'rb') as f:
            for block in iter(lambda: f.read(1 << 20), b''):
                digest.update(block)
        lines.append(f'{digest.hexdigest()} {path.stat().st_size} {rel}')
    (root/'manifest.txt').write_text('\n'.join(lines)+'\n')
    print(f'{len(lines)} files, {sum(int(l.split()[1]) for l in lines)/2**20:.1f} MiB')


if __name__ == '__main__':
    main(sys.argv[1])
