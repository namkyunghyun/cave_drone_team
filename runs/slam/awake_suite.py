"""suite.py with the items of a file, keeping Windows awake only while it runs (no power setting is changed).
    SUITE_N=3 python -X utf8 runs/slam/awake_suite.py <queue name> <items file>"""
import ctypes, subprocess, sys
from pathlib import Path
if sys.platform == "win32":
    ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | 0x00000001)   # ES_CONTINUOUS | ES_SYSTEM_REQUIRED
sys.exit(subprocess.call([sys.executable, "-X", "utf8", str(Path(__file__).with_name("suite.py")), sys.argv[1],
                          *Path(sys.argv[2]).read_text().split()]))
