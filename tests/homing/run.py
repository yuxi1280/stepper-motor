"""Run from anywhere with Python 3 and a native GCC. No board access."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
src = here.parents[1] / 'source'
with tempfile.TemporaryDirectory(prefix='eps-homing-') as tmp:
    exe = Path(tmp) / 'homing.exe'
    subprocess.run(['gcc', '-std=c11', '-O1', '-Wall', '-Wextra', '-Wno-unused-parameter',
                    '-I', here, '-I', src, here / 'homing.c', src / 'motor.c',
                    src / 'can_proto_v3.c', here / 'mock_lc.c', '-o', exe], check=True)
    count = int(subprocess.check_output([exe], timeout=5))
    for i in range(count):
        subprocess.run([exe, str(i)], timeout=8, check=True)
    print(f'homing: {count} cases passed')
