"""Run production firmware behavior tests and shared networking regressions."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parent.parent
SHARED = ROOT.parent / 'shared/rp2040-usb-web'
sys.path.insert(0, str(SHARED / 'tools'))
from native_runner import compile_and_run
sys.path.insert(0, str(SHARED / 'tests'))
from run_network import run as test_network

with TemporaryDirectory() as temp:
    compile_and_run('lantern-tests', ['tests/native.c', 'flame.c', 'storage.c', 'lantern.c', 'web_routes.c'],
                    temp, root=ROOT, include_dirs=[ROOT / 'tests/fakes', ROOT,
                                                 SHARED, SHARED / 'tests/fakes'])
test_network()
