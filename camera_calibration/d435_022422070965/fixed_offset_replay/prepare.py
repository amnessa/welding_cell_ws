"""Leave-one-out: for each experiment, an extrinsic corrected by the mean camera offset d of the
OTHER four experiments, and the one-view prior moved as a save with that extrinsic would have
given it (t - R_scan d). Everything is written to the scratch folder only."""
import json, sys
from pathlib import Path
import numpy as np
PKG = Path('.').resolve(); OUT = Path(sys.argv[1])
sys.path[:0] = [str(PKG)]
from admittance_control.selfcal import corrected_extrinsic
names = ['20261203-130517_sp3_on_base','20261203-144947_e2_on_base','20261207-141057_rr1_on_base','20261207-154313_c1_on_base','20261203-141556_s3_on_r2']
d_all = {n: np.array(json.load(open(PKG/'experiments'/n/'view_study.json'))['all_views']['on']['d_mm']) for n in names}
X = np.load(PKG/'notebooks'/'T_tcp_to_cam.npy')
plan = {}
for n in names:
    d = np.mean([d_all[m] for m in names if m != n], axis=0)
    np.save(OUT/f'X_{n}.npy', corrected_extrinsic(X, d))
    prior = json.loads((PKG/'experiments'/n/'assembly_single_view.json').read_text())
    for o in prior['objects']:
        Ts = np.asarray(o['T_static_camera'], float).reshape(4, 4)
        shift = Ts[:3, :3] @ (d / 1000.0)
        P = np.asarray(o['pose_static'], float).reshape(4, 4); P[:3, 3] -= shift
        Ts = Ts.copy(); Ts[:3, 3] -= shift
        o['pose_static'] = P.tolist(); o['T_static_camera'] = Ts.tolist()
    (OUT/f'prior_{n}.json').write_text(json.dumps(prior))
    man = json.loads((PKG/'experiments'/n/'manifest.json').read_text())
    marks = sorted((PKG/'experiments'/n).glob('tack_marks_*[0-9].json'))[-1]
    plan[n] = {'d_mm': d.tolist(), 'own_d_mm': d_all[n].tolist(), 'capture': man['captures'][-1]['path'], 'marks': str(marks)}
    print(n, 'd from the other four', np.round(d, 2).tolist(), ' own', np.round(d_all[n], 2).tolist())
(OUT/'plan.json').write_text(json.dumps(plan, indent=1))
