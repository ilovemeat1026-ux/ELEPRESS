"""Start only the optimized vision service; never start robot motion."""
from pathlib import Path
import subprocess, os
root = Path('/home/lxy/GuideBot_vision_fast_20261213b')
for proc in Path('/proc').iterdir():
    try:
        args = [s.decode() for s in (proc/'cmdline').read_bytes().split(b'\0') if s]
    except (OSError, UnicodeError):
        continue
    if len(args) > 1 and Path(args[1]).name == 'panel_web.py':
        raise SystemExit('A camera service is already running; no second instance started.')
vision_env = os.environ.copy()
for key in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']:
    vision_env[key] = '1'
with (root/'preview.log').open('ab') as log:
    p = subprocess.Popen(['/usr/bin/python3', str(root/'panel_web.py'), '--host', '0.0.0.0',
                          '--port', '8765', '--data-root', '/home/lxy/.local/state/guidebot/hand_tracking_05/panel_ui'],
                         stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True, env=vision_env)
print('vision pid', p.pid)
