"""python tho_sumo.py <goc> <tep npz>...: do moi luot SUMO bang bo do chung (danh_gia.tho + chi_so_nhin.tho_them), ghi <tep>.tho.json (co khoa 'them')."""
import json, sys, warnings
from pathlib import Path
warnings.filterwarnings("ignore"); sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import do_chi_so_tu_quy_dao as Q, danh_gia as DG, chi_so_nhin as CS, kichban, chay_mo_phong as CMP
goc = sys.argv[1]
for tep in sys.argv[2:]:
    p = Path(tep).stem.split("_"); v, sd = "_".join(p[-3:-1]), int(p[-1]); X = Q.doc_mo_phong(tep); kb = kichban.kich_ban(CMP, goc, v, sd); den = [[(a - kb["t0"], b - kb["t0"]) for a, b in x] for x in kb["den"]]
    r = DG.tho(X, True); r["them"] = CS.tho_them(X, den); z = np.load(tep)
    r["phu"] = dict(mang=None, L=float(z["t_end"]) - float(z["t_off"]), t_ket=None, audit=json.loads(str(z["audit"])), vong=0, phut=float(z["t_end"]) / 60)
    json.dump(r, open(tep + ".tho.json", "w")); print(Path(tep).name, flush=True)
