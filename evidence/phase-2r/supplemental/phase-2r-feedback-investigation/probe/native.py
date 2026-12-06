#!/usr/bin/env python3
import json
import subprocess
import time
p = subprocess.Popen(['stdbuf','-oL','gz','stats','-p'],stdout=subprocess.PIPE,universal_newlines=True)
last = None
try:
    for line in p.stdout:
        now = time.monotonic()
        print(json.dumps(dict(wall=now,gap=(now-last) if last else None,
                              stats=line.strip())),flush=True)
        last = now
finally:
    p.terminate()
