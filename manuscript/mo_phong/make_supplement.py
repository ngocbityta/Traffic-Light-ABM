"""Assemble the paper and the simulator revision used in its replay audit."""
import argparse
import hashlib
import io
from pathlib import Path
import subprocess
import tarfile
from zipfile import ZipFile, ZIP_DEFLATED

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
REV = "27286d775915ea4a8407da18b592087fe580f18e"

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    paths = ["python-simulation/simulation", "python-simulation/scripts/build_native.py",
             "python-simulation/tests", "validation"]
    snapshot = subprocess.check_output(["git", "-C", str(ROOT), "archive", REV, *paths])
    files = {"SIMULATOR_REVISION": (REV + "\n").encode()}
    with tarfile.open(fileobj=io.BytesIO(snapshot)) as archive:
        for item in archive:
            if item.isfile():
                files[item.name] = archive.extractfile(item).read()
    for pattern in ("*.py", "prepare_replay.sh", "REPRODUCE.txt", "FIELD_RESULTS.txt",
                    "replay_provenance.txt", "field_blocks.csv", "exp*.csv", "exp*.json",
                    "behavioral_stress.csv", "signal_split.csv", "horizon_check.csv",
                    "paired_runs.csv", "left_turn_factorial.csv", "manuscript.tex",
                    "manuscript.pdf", "huong_dan_phan_bien.tex", "huong_dan_phan_bien.pdf", "highlights.txt", "references.bib", "elsarticle.cls",
                    "elsarticle-num.bst", "table_*.tex", "fig[1-7]_*.pdf", "local_validation.tex"):
        for path in HERE.glob(pattern):
            if path.name != "table_rows.tex":
                files[str(path.relative_to(ROOT))] = path.read_bytes()
    files["README.txt"] = (
        "Paper replication supplement. Run from the extracted root.\n"
        "The pinned simulator is already included; no Git checkout is needed.\n"
        "Use CPython 3.11.11 with numpy, scipy, matplotlib, Cython==3.3.1 and setuptools.\n"
        "python3 python-simulation/scripts/build_native.py\n"
        "python3 manuscript/elsevier/check_replay.py\n"
        "python3 manuscript/elsevier/figures.py\n"
        "python3 manuscript/elsevier/field_results.py\n"
        "cd manuscript/elsevier\nlatexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex\n"
        "REPRODUCE.txt describes full simulation reruns in a fresh copy.\n"
    ).encode()
    files["SHA256SUMS"] = "".join(
        f"{hashlib.sha256(data).hexdigest()}  {name}\n" for name, data in sorted(files.items())
    ).encode()
    with ZipFile(args.output, "w", ZIP_DEFLATED) as archive:
        for name, data in sorted(files.items()):
            archive.writestr(name, data)
