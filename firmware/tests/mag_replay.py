"""Run packed-history and calibration tests, optionally comparing a pre-change Git revision."""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
src = Path("firmware/fork/tracker/src/sensor")
cal = root / src / "calibration"
flags = ["cc", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined"]


def baseline(tmp, revision):
    files = ["calibration/mag_fit.c", "calibration/mag_fit.h",
             "magneto/magneto1_4.c", "magneto/magneto1_4.h",
             "magneto/mymathlib_matrix.c", "magneto/mymathlib_matrix.h"]
    for name in files:
        dest = tmp / "sensor" / name
        dest.parent.mkdir(exist_ok=True, parents=True)
        dest.write_bytes(subprocess.check_output(
            ["git", "show", f"{revision}:port/fork/tracker/src/sensor/{name}"], cwd=root))
    # Only the previous solver uses Zephyr heap functions.
    (tmp / "zephyr").mkdir()
    (tmp / "zephyr/kernel.h").write_text(
        "#include <stdlib.h>\n#define k_malloc malloc\n#define k_free free\n")
    (tmp / "workspace.c").write_text(
        '#include "sensor/calibration/mag_fit.h"\nunion mag_cal_workspace mag_cal_workspace;\n')
    subprocess.run([*flags, "-I.", "-Dmagneto_robust_fit=original_fit", "-c", "workspace.c",
                    *["sensor/" + f for f in files if f.endswith(".c")]], cwd=tmp, check=True)
    return ["-DMAG_COMPARE", *sorted(tmp.glob("*.o"))]


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        other = baseline(work, sys.argv[1]) if len(sys.argv) > 1 else []
        binary = work / "mag_fit_test"
        subprocess.run([*flags, "-I", cal, root / "firmware/tests/mag_fit_test.c",
                        cal / "mag_fit.c", cal / "ellipsoid.c", *other, "-lm", "-o", binary],
                       cwd=work, check=True)
        subprocess.run([binary], check=True)
