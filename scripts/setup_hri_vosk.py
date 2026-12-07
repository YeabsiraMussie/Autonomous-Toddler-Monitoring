#!/usr/bin/env python3
"""Extract pinned user-space Vosk assets without pip or system changes."""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import shutil
from tempfile import TemporaryDirectory
from urllib.request import urlopen
import zipfile


def fetch(url,path,digest):
    with urlopen(url,timeout=45) as response,path.open('wb') as output:
        shutil.copyfileobj(response,output)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
        raise RuntimeError('Download did not match its SHA-256 digest')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-archive',type=Path)
    args=parser.parse_args()
    root=Path('/tmp/jethexa-phase8-vosk')
    architecture=platform.machine()
    if architecture not in ('x86_64','aarch64'):
        raise RuntimeError('No selected wheel for '+architecture)
    with urlopen('https://pypi.org/pypi/vosk/0.3.45/json',timeout=20) as response:
        files=json.load(response)['urls']
    wheel=next(f for f in files if 'manylinux' in f['filename'] and architecture in f['filename'])
    root.mkdir(exist_ok=True)
    with TemporaryDirectory() as staging:
        staging=Path(staging)
        fetch(wheel['url'],staging/'lib.zip',wheel['digests']['sha256'])
        with zipfile.ZipFile(str(staging/'lib.zip')) as archive:
            (root/'libvosk.so').write_bytes(archive.read('vosk/libvosk.so'))
        checksum='30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498'
        model=args.model_archive or staging/'model.zip'
        if args.model_archive:
            if hashlib.sha256(model.read_bytes()).hexdigest()!=checksum:
                raise RuntimeError('Model archive SHA-256 mismatch')
        else:
            fetch('https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip',model,checksum)
        with zipfile.ZipFile(str(model)) as archive:
            for entry in archive.infolist():
                path=Path(entry.filename)
                if path.is_absolute() or '..' in path.parts or path.parts[0]!='vosk-model-small-en-us-0.15':
                    raise RuntimeError('Unexpected model archive entry')
            archive.extractall(str(root))
    print(root,wheel['filename'])


if __name__=='__main__':
    main()
