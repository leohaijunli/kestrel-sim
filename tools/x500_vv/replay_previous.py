"""Re-run the 0.2.1 bridge using the new harness, without modifying either checkout."""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import sys

from common import digest, save

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("exe", type=Path)
    parser.add_argument("--revision", default="6bdfec3")
    parser.add_argument("--remote-base", action="store_true")
    args = parser.parse_args()
    root = args.out.resolve()
    exe = args.exe.resolve()
    dest = root/("director" if args.remote_base else "previous")
    dest.mkdir(exist_ok=False)
    rev = subprocess.check_output(["git","rev-parse","--verify",args.revision+"^{commit}"],text=True).strip()
    for file in ("jsbsim_bridge.py", "quad_profiles.py"):
        (dest/file).write_bytes(subprocess.check_output(["git","show",rev+":python/"+file]))
    for case in ("D04","D05","D06","D07","D08","D09","D10","D11","D12","D13"):
        raw = root/"raw"/case
        d = dest/case
        d.mkdir()
        for file in ("scenario.json","commands.csv","wind.json","variant.json"):
            if (raw/file).exists():
                shutil.copyfile(raw/file,d/file)
        subprocess.run([exe], cwd=d, check=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1",
                       FLIGHT_SIM_PYTHON=sys.executable,FLIGHT_SIM_BRIDGE=str(dest/"jsbsim_bridge.py")))
        if digest(d/"request.json") != digest(raw/"request.json"):
            raise ValueError(f"{case} initial config differs")
    save(dest/"baseline.json",dict(revision=rev,exe=digest(exe),
         hashes={str(f.relative_to(dest)):digest(f) for f in dest.rglob("*") if f.is_file()}))
