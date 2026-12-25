"""Exercise offline listener analysis across both 32-bit and 8-bit wrap."""
from pathlib import Path
import subprocess
import sys

tool = Path(__file__).resolve().parents[2] / "tools/listener.py"
capture = """host_s,number,device_us,id,type,seq,rssi_dbm,body_bytes,motion
0,4294967295,4294960000,3,1,255,-23,17,1
0.02,0,2704,3,1,0,-25,17,1
0.02,1,4704,3,240,0,-20,13,0
0.02,2,5704,3,241,0,-20,13,0
0.02,3,12704,3,254,2,-24,25,1
"""


def summarize(text):
    return subprocess.run(
        [sys.executable, "-I", tool, "--summary", "-"],
        input=text, capture_output=True, text=True,
    )


result = summarize(capture)
assert result.returncode == 0, result.stderr
assert result.stdout.splitlines()[-1].split() == "3 150.00 10.00 10.00 3 1 -24 1 0 -20 1".split()
result = summarize(capture.replace("0.02,0,", "0.02,1,"))
assert result.returncode and "discontinuity" in result.stderr
print("Listener clock wrap, sequence spaces, batching and capture loss passed")
