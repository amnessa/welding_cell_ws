"""Leave-one-out replay with a FIXED camera offset: the same planned subsets as the original
study, refined with the extrinsic corrected by the other four tests' mean d and the one-view
prior moved accordingly. Modes: off = no online estimate on top; on = online estimate on top.
Reads the captures and marks; writes only into the scratch folder."""
import json, os, sys, time
from multiprocessing import get_context
from pathlib import Path
import numpy as np
PKG = Path('.').resolve(); S = Path(sys.argv[1]); MAXK_EXTRA = 4
sys.path[:0] = [str(PKG), str(PKG / 'scripts')]
import multiview_view_study as vs
from admittance_control import multiview_capture as mc

LIMIT = os.environ.get('LIMIT'); NOFIX = bool(os.environ.get('NOFIX'))
if LIMIT:
    for m in vs.MODES.values():
        m['max_correction_mm'] = float(LIMIT)
vs.use_kinematics(str(PKG / 'config' / 'ur5e_calibration.yaml'))
plan = json.loads((S / 'plan.json').read_text())
only = sys.argv[2:] or list(plan)
for n in only:
    t0 = time.time()
    orig = json.loads((PKG / 'experiments' / n / 'view_study.json').read_text())
    cap = mc.load_capture(plan[n]['capture'])
    if NOFIX:
        vs.use_prior(cap.assembly, json.loads((PKG / 'experiments' / n / 'assembly_single_view.json').read_text()))
    else:
        X = np.load(S / f'X_{n}.npy')
        for v in cap.views:
            v.T_base_cam = vs.ur5e_fk(np.asarray(v.meta['q'], float)) @ X
        vs.use_prior(cap.assembly, json.loads((S / f'prior_{n}.json').read_text()))
    parts = mc.parts_from_assembly(cap.assembly, str(PKG / 'models'))
    plane = mc.table_plane(cap.meta.get('ground_plane_file'))
    views = [mc.preprocess_view(raw, parts, None, plane) for raw in cap.views]
    vs._G.update(parts=parts, views=views)
    marks = [plan[n]['marks']]
    hand, loose = vs.hand_rows(marks, parts)
    C = np.vstack(loose) if loose else np.zeros((0, 3))
    residuals, angles, n_truth = vs.truth_scorer(parts, C, hand)
    CP = vs.contact_points(marks, None)
    walls = vs.contact_walls(marks, parts)
    pairs = vs.opposite_pairs(walls)
    n_planned = max(r['K'] for r in orig['rows'] if r['policy'] == 'planned')
    subs = {}                                # the original study's own subsets, in its order
    for r in orig['rows']:
        if r['selfcal'] == 'on' and r['policy'] in ('planned', 'planned+') and r['K'] <= n_planned + MAXK_EXTRA:
            subs[(r['policy'], r['K'], tuple(r['views']))] = None
    everything = tuple(range(len(views)))
    jobs = [(m, everything) for m in ('off', 'on')] + [(m, s) for m in ('off', 'on') for (_, _, s) in subs]
    uniq = list(dict.fromkeys(jobs))
    with get_context('fork').Pool(4) as pool:
        done = pool.map(vs._run, uniq, chunksize=1)
    by = {(r['mode'], tuple(r['views'])): r for r in done}

    def score(r):
        if 'error' in r:
            return {'error': r['error']}
        poses = [np.asarray(T) for T in r['poses']]
        e = residuals(poses)
        pv = vs.pair_shift_mm(poses, CP, pairs, walls) if pairs else np.zeros(0)
        return {'truth_median_abs_mm': float(np.median(np.abs(e))), 'truth_signed_mm': float(e.mean()),
                'truth_worst_mm': float(np.abs(e).max()), 'pair_shift_mm': pv.tolist(),
                'pair_mean_abs_mm': float(np.abs(pv).mean()) if len(pv) else None,
                'accepted': bool(all(r['accepted'])), 'reasons': r['reasons'], 'd_mm': r['d_mm']}
    saved = [np.asarray(p.T_saved, float) for p in parts]
    e = residuals(saved); pv = vs.pair_shift_mm(saved, CP, pairs, walls)
    out = {'name': n, 'd_fixed_mm': plan[n]['d_mm'], 'own_d_mm': plan[n]['own_d_mm'],
           'saved': {'truth_median_abs_mm': float(np.median(np.abs(e))), 'truth_signed_mm': float(e.mean()),
                     'pair_shift_mm': pv.tolist(), 'pair_mean_abs_mm': float(np.abs(pv).mean())},
           'all_views': {m: score(by[(m, everything)]) for m in ('off', 'on')}, 'rows': []}
    for (policy, K, s) in subs:
        for m in ('off', 'on'):
            out['rows'].append({'mode': m, 'policy': policy, 'K': K, 'views': list(s), **score(by[(m, s)])})
    (S / f"replay_{n}{'_nofix' if NOFIX else ''}{'_lim' + LIMIT if LIMIT else ''}.json").write_text(json.dumps(out, indent=1))
    print(f'{n}: {len(uniq)} refinements in {time.time() - t0:.0f} s', flush=True)
