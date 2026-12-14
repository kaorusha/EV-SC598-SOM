"""Replay the divergence guard 2 (and the transient gate) on a lab recording, with the guard's baseline fixed (the
Release build) or scaled with the fan speed as (f0 / f0 at the baseline)^P, two-sided or up-only (the Tach build:
ANC_TRIP_ERR_F0, up-only, P = ANC_TRIP_ERR_F0_EXP = 5.5 since 2026-12-11 (5 before); FxNLMS tach_sim.py --base-f0-exp).

Guard 2 only looks at the Err in the ref band (400-4000 Hz) against the speaker-silent baseline, and the recording
(US205 on J17 L) is the core's Err, so the guard can be replayed on any anc_labtest run, also on runs whose fan speed
changed with ANC on (2026-12-01 .. 12-08: 100 % <-> 50 %), which tach_sim cannot use (no Ref, no tach, ANC already on).

  python tools/guard_replay.py <run.wav> [--exps 0,5,5u] [--no-gate] [--to S]
      baseline = the run's own wait phase, replay from the ANC start
  python tools/guard_replay.py <run.wav> --base-wav <other run.wav> --from S
      baseline = the wait phase of another run (same day and setup, e.g. a 50 % run), replay from S s after this run's
      ANC start: as if ANC had started at the other run's fan duty
  python tools/guard_replay.py --check-tach <FxNLMS tach recording.npz> [t_from t_to]
      checks the f0 tracker against the tach of an NIDAQ recording

--exps: comma list of P (0 = fixed baseline = the current firmware); a trailing u = up-only (the baseline is only
scaled up when the fan runs faster than when it was taken). --no-gate: firmware before f0747e9 (2026-12-09).

How:
- The 400-4000 Hz Err power is averaged over 1 ms blocks and fed to tach_sim.FwGuards (the firmware's guard 2 and
  gate) run at 1 kHz, so the gate's 5 ms fast average spans 5 blocks. Guards 1 and 3 stay idle (no y in a recording).
  The baseline is the guard's 2 s average over the last 12 s of the wait phase, print freezes of J17 L left out.
- f0 comes from the recording's blade lines above 4.2 kHz (orders 6, 12, 18, 24, 30 under 19.5 kHz; ANC changes
  nothing there; a fixed 20.0 kHz line is in the lab). Each 1024-sample frame (every 10 ms) scores a comb; the path
  is found by dynamic programming (Viterbi) with f0 moving at most 2 % per frame, because a single frame can score a
  subharmonic as high as f0. With the run's `speed.npz` (anc_labtest speed) the path is held within 2 % of each
  stretch's f0 except from 0.3 s before a duty change to 0.5 s after the speed tool sees the new duty: at 50 % only
  18 f0 stands out in a short frame, and 1.5 f0 fits it too.
  Checked against the tach (2026-12-11, 11/25 NIDAQ 50 -> 100 % step): error median -0.14 %, at most -1.3 % (0.25 s
  mean) in the fastest part of the step; (f0)^5 through the guard's 1 s average within 0.22 dB.
- The replay stops at the first of: 2.5 s before the speed tool's first "output off" (it marks SW4 about 2 s late;
  SW4 is not modelled), the first [ANC TRIP] + 1 s, the ANC_AUTO_OFF_S switch-off, 1 s before the end of the
  recording (ANC runs on after the runner exits); or at --to.
- Check (2026-12-11): 12/07 15:20 (firmware without the gate) tripped 32.3 s after the ANC start; the replay with
  --no-gate trips at +32.25 s.

Writes <run> guard2[ <tag>].txt and .png next to the recording.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.ndimage import maximum_filter1d, uniform_filter1d

import anc_labtest as lt

FS = lt.FS
BLK = 48                      # 1 ms blocks for the replay
F0_STEP = 0.001               # tracker candidate grid, log steps (0.1 %)
LINES_FROM_HZ = 4200.0        # blade lines above the ANC band only
FX_DEFAULT = Path(__file__).resolve().parents[3] / 'FxNLMS'   # ANC/FxNLMS next to ANC/EV-SC598-SOM


# ---------------------------------------------------------------- f0 tracker

def frame_scores(x, fs, lo, hi, centres, n=1024, orders=(6, 12, 18, 24, 30), min_hz=0.0, max_hz=35.0, chunk=400):
    """Comb score per frame (rows) and candidate f0 (columns, log grid lo..hi): log power over its +-200 Hz running
    mean, max-filtered over +-max_hz (a line sweeping during the frame still counts), summed at k * candidate."""
    w = np.hanning(n)
    pad = 8 * n
    f = np.fft.rfftfreq(pad, 1 / fs)
    df = f[1] - f[0]
    cand = np.exp(np.arange(np.log(lo), np.log(hi), F0_STEP))
    idx = []
    for k in orders:
        fk = k * cand
        ok = (fk >= min_hz) & (fk < min(0.95 * fs / 2, 19500.0))
        idx.append((np.where(ok, np.round(fk / df), 0).astype(int), ok))
    starts = np.round(centres * fs).astype(int) - n // 2
    good = (starts >= 0) & (starts + n <= x.size)
    S = np.zeros((centres.size, cand.size), dtype=np.float32)
    for c0 in range(0, centres.size, chunk):
        sel = np.flatnonzero(good[c0:c0 + chunk]) + c0
        if not sel.size:
            continue
        L = np.log(np.abs(np.fft.rfft(x[starts[sel][:, None] + np.arange(n)] * w, pad, axis=1)) ** 2 + 1e-30)
        L = L - uniform_filter1d(L, int(400 / df) | 1, axis=1, mode='nearest')
        L = maximum_filter1d(L, 2 * int(max_hz / df) + 1, axis=1, mode='nearest')
        sc = np.zeros((sel.size, cand.size))
        for ii, ok in idx:
            sc[:, ok] += L[:, ii[ok]]
        S[sel] = sc
    return S, cand


def viterbi(S, cand, f_init, max_rel=0.02, init_rel=0.03, anchor=None, anchor_rel=0.02):
    """Best path through S, f0 moving at most max_rel per frame, starting within init_rel of f_init; where `anchor` is
    finite the path stays within anchor_rel of it."""
    T, C = S.shape
    wdt = int(np.ceil(np.log(1 + max_rel) / F0_STEP))
    lc = np.log(cand)
    DP = np.empty((T, C), dtype=np.float32)
    DP[0] = S[0] + np.where(np.abs(lc - np.log(f_init)) <= init_rel, 0.0, -1e9)
    for t in range(1, T):
        DP[t] = S[t] + maximum_filter1d(DP[t - 1], 2 * wdt + 1, mode='constant', cval=-1e30)
        if anchor is not None and np.isfinite(anchor[t]):
            DP[t][np.abs(lc - np.log(anchor[t])) > anchor_rel] = -1e30
    path = np.empty(T, dtype=int)
    path[-1] = int(np.argmax(DP[-1]))
    for t in range(T - 1, 0, -1):
        j = path[t]
        lo = max(j - wdt, 0)
        path[t - 1] = lo + int(np.argmax(DP[t - 1, lo:min(j + wdt + 1, C)]))
    return cand[path]


def track_f0(x, fs, f_init, a, b, hop=0.01, anchor_fn=None, min_hz=LINES_FROM_HZ):
    """Frame centres a, a + hop, ... < b (s in x) and the fan f0 (Hz) there; f_init = f0 at a."""
    centres = np.arange(a, b, hop)
    S, cand = frame_scores(x, fs, 150.0, 700.0, centres, min_hz=min_hz)
    return centres, viterbi(S, cand, f_init, anchor=None if anchor_fn is None else anchor_fn(centres))


def speed_anchor(sp, ta):
    """anchor_fn from a run's `speed.npz` (times re the ANC start): free (NaN) from 0.3 s before each duty change
    to 0.5 s after its first frame at the new duty; elsewhere the median f0 of the stretch's frames at its duty.
    (Holding only frames whose duty is the same for +-1 s left 2 s gaps around single unclassified frames, where the
    path went to 1.5 f0: 12/01 D' +136 s; freeing 1 s before a change let it go there for 0.7 s: 12/11 Tach run.)"""
    z = np.load(sp)
    st, sd, sf = z['t'], z['duty'], z['f0']
    ev = [(float(t), str(k)) for t, k in zip(z['ev_t0'], z['ev_kind'])]
    chg = [(t, int(j)) for (t, k), j in zip(ev, z['ev_to']) if k.startswith('duty')]
    free = []
    for t0, to in chg:
        after = np.flatnonzero((st > t0) & (sd == to))
        free.append((t0 - 0.3, (st[after[0]] if after.size else t0 + 5.0) + 0.5))
    bounds = [-np.inf] + [t for t, _ in chg] + [np.inf]
    f_st = []
    for b0, b1 in zip(bounds[:-1], bounds[1:]):
        sel = (st >= b0) & (st < b1) & (sd >= 0) & np.isfinite(sf)
        sel &= ~np.any([(st >= f0_) & (st < f1_) for f0_, f1_ in free], axis=0) if free else True
        if sel.any():
            dm = np.bincount(sd[sel]).argmax()
            f_st.append(float(np.median(sf[sel & (sd == dm)])))
        else:
            f_st.append(np.nan)

    def fn(c):
        rel = np.asarray(c) - ta
        out = np.asarray(f_st)[np.searchsorted(bounds, rel, side='right') - 1]
        for f0_, f1_ in free:
            out = np.where((rel >= f0_) & (rel < f1_), np.nan, out)
        return out
    return fn, [(t, k) for t, k in ev]


def check_tach(fx, npz, a=None, b=None):
    sys.path.insert(0, str(fx))
    import tach_lock
    z = np.load(npz)
    fs, d = float(z['fs']), z['d']
    a = 1.0 if a is None else a
    b = d.size / fs - 1.0 if b is None else b
    t_e, ph_e = tach_lock.rotation_phase(z['tach'], fs)
    tt = np.arange(a, b, 0.01)
    f_t = np.gradient(np.interp(tt, t_e, ph_e), tt) / (2 * np.pi)
    t, f_mic = track_f0(d, fs, float(np.median(f_t[:20])), a, b)
    err = 100 * (f_mic - f_t) / f_t
    q = lambda v: signal.lfilter([0.01], [1, -0.99], (v / 600.0) ** 5, zi=[(v[0] / 600.0) ** 5 * 0.99])[0]  # noqa
    print(f'{Path(npz).name}: {a:g}-{b:g} s, blade lines from {LINES_FROM_HZ:g} Hz; mic f0 vs tach: error median '
          f'{np.median(err):+.3f} %, 1-99 pct {np.percentile(err, 1):+.2f} / {np.percentile(err, 99):+.2f} %, '
          f'worst 0.25 s mean {min(np.mean(err[i:i + 25]) for i in range(0, err.size - 24, 25)):+.2f} %; '
          f'(f0)^5 through a 1 s average: max |error| {np.max(np.abs(10 * np.log10(q(f_mic) / q(f_t)))):.2f} dB')


# ---------------------------------------------------------------- replay

def band_blocks(x):
    """400-4000 Hz power (the firmware's ref band, 4th-order Butterworth) per 1 ms block."""
    e = signal.sosfilt(signal.butter(4, (400, 4000), 'bandpass', fs=FS, output='sos'), x)
    m = e.size // BLK
    return np.mean(e[:m * BLK].reshape(m, BLK) ** 2, axis=1)


def wait_blocks(x, ta, t0, secs=12.0):
    """Block range of the last `secs` before ta and a mask leaving out print freezes (+-20 ms)."""
    a = max(ta - secs, t0)
    fr = lt.print_freezes(x, a - 2.0, ta)
    i0, i1 = int(a * FS) // BLK, int(ta * FS) // BLK
    ok = np.ones(i1 - i0, bool)
    for s, e in fr:
        ok[max(int(s * FS) // BLK - i0 - 20, 0):max(int(e * FS) // BLK - i0 + 20, 0)] = False
    return i0, i1, ok, fr


def anc_start(x, meta, log):
    return meta['anc_start_s'] if 'anc_start_s' in meta else lt.find_anc_start(x, log, meta['runner_start_s'],
                                                                               meta['runner_exit_s'])[0]


def replay(a):
    sys.path.insert(0, str(a.fx))
    import tach_sim as ts
    base, x, meta, log = lt.load_run(a.wav)
    ta = anc_start(x, meta, log)
    sp = Path(str(base) + ' speed.npz')
    anchor_fn, ev = speed_anchor(sp, ta) if sp.exists() else (None, [])
    t_end = a.to
    if t_end is None:      # the first of: SW4 off, a trip, ANC_AUTO_OFF_S, the end (ANC runs on after the runner)
        ends = [t - 2.5 for t, k in ev if k == 'output off'][:1] + [x.size / FS - ta - 1.0]
        ends += [log['trip_s'] + 1.0] if log['trip_s'] else []
        ends += [log['off_s'] - 0.5] if log['off_s'] else []
        t_end = min(ends)
    if a.base_wav:
        _, bx, bmeta, blog = lt.load_run(a.base_wav)
        f_base = lt.duty_ref(a.base_wav)['f0']
        bi0, bi1, bok, bfr = wait_blocks(bx, anc_start(bx, bmeta, blog), bmeta['runner_start_s'])
        p_src = band_blocks(bx)
        base_txt = f'baseline: wait phase of {Path(a.base_wav).stem} (f0 {f_base:.2f} Hz)'
    else:
        f_base = lt.duty_ref(a.wav)['f0']
        bi0, bi1, bok, bfr = wait_blocks(x, ta, meta['runner_start_s'])
        p_src = None
        base_txt = f'baseline: this run\'s wait phase (f0 {f_base:.2f} Hz)'
    p = band_blocks(x)
    p_pre = (p if p_src is None else p_src)[bi0:bi1][bok]
    r0, r1 = ta + a.t_from, ta + t_end
    f_init = f_base if not a.base_wav else float(np.median(track_f0(x, FS, f_base, r0 - 0.5, r0 + 0.5,
                                                                    anchor_fn=anchor_fn)[1]))
    tc, f0 = track_f0(x, FS, f_init, r0 - 0.2, r1 + 0.2, anchor_fn=anchor_fn)
    i_a, i_b = int(r0 * FS) // BLK, int(r1 * FS) // BLK
    tb = (np.arange(i_a, i_b) + 0.5) * BLK / FS
    f0b = np.interp(tb, tc, f0)
    ts.FW_FS = 1000                            # FwGuards' time constants per 1 ms block
    rows = []
    for spec in a.exps.split(','):
        up = spec.endswith('u')
        P = float(spec.rstrip('u'))
        q_pre = None if P == 0 else np.full(p_pre.size, (f_base / ts.BASE_F0_REF) ** P)
        q = None if P == 0 else (f0b / ts.BASE_F0_REF) ** P
        gd = ts.FwGuards(np.sqrt(p_pre), gate=not a.no_gate, q_pre=q_pre, q_up=up)
        tr, trip = np.full(tb.size, np.nan), None
        for j in range(tb.size):
            r = gd.step(False, p[i_a + j], 0.0, None if q is None else q[j])
            tr[j] = gd.err_db()
            if r:
                trip = tb[j] - ta
                break
        name = 'fixed (now)' if P == 0 else f'f0^{P:g} ' + ('up-only' if up else 'two-sided')
        rows.append((name, tr, trip, gd.gate_stats()))
    # table
    rel = tb - ta
    edges = [a.t_from] + [t for t, k in ev if a.t_from < t < t_end] + [t_end]
    kinds = ['start'] + [k.replace('duty ', '') for t, k in ev if a.t_from < t < t_end]
    L = [f'{Path(a.wav).name}: ANC start {ta:.2f} s; replay +{a.t_from:.1f} .. +{t_end:.1f} s re the ANC start'
         + ('; no transient gate' if a.no_gate else ''),
         f'  {base_txt}, {bok.sum()} ms of wait blocks ({len(bfr)} print freezes left out); '
         f'f0 {np.min(f0b):.1f}-{np.max(f0b):.1f} Hz' + ('' if anchor_fn is None else
                                                         f', held to the speed tool in '
                                                         f'{np.mean(np.isfinite(anchor_fn(tc))) * 100:.0f} % of the frames'),
         '  Guard 2, dB re the baseline (trips at +2.0). Per stretch: max = highest from 0.5 s before to 5 s after its '
         'start (the speed change; the replay start from +3 s), steady = median from +5 s to its end:',
         '    ' + f'{"":18s}' + ''.join(f'{f"{k} +{e0:.0f} s":>24s}' for k, e0 in zip(kinds, edges[:-1]))]
    for name, tr, trip, gs in rows:
        cells = []
        for j, (e0, e1) in enumerate(zip(edges[:-1], edges[1:])):
            sm = (rel >= (e0 + 3.0 if j == 0 else e0 - 0.5)) & (rel < min(e0 + 5.0, e1)) & np.isfinite(tr)
            ss = (rel >= e0 + 5.0) & (rel < e1) & np.isfinite(tr)
            cells.append(f'max {np.max(tr[sm]):+5.1f}' if sm.any() else 'max   -- ')
            cells[-1] = f'{cells[-1] + (f" steady {np.median(tr[ss]):+5.1f}" if ss.sum() > 2000 else " steady   -- "):>24s}'
        fin = np.isfinite(tr) & (rel >= a.t_from + 3.0)
        jm = int(np.argmax(np.where(fin, tr, -np.inf)))
        res = f'TRIP at +{trip:.2f} s' if trip is not None else f'no trip (max {tr[jm]:+.1f} dB at +{rel[jm]:.2f} s)'
        if gs is not None and gs[0]:
            res += f'; gate {gs[0]}x {gs[1]:.0f} ms'
        L.append(f'    {name:18s}' + ''.join(cells) + '   ' + res)
    txt = '\n'.join(L)
    print(txt)
    out = Path(str(base) + ' guard2' + (f' {a.tag}' if a.tag else ''))
    Path(str(out) + '.txt').write_text(txt + '\n', encoding='utf-8')
    # plot
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True, gridspec_kw={'height_ratios': [1, 2]})
    ax1.plot(tc - ta, f0, color='#4a4a4a', lw=1.2)
    ax1.axhline(f_base, color='#9a9a9a', lw=0.8, ls='--')
    ax1.set_ylabel('f0 (Hz)')
    ax1.set_title(f'{Path(a.wav).stem}{" — " + a.tag if a.tag else ""}\n{base_txt}', fontsize=10)
    cols = {'fixed (now)': '#2f6db5', 'f0^5 two-sided': '#d9822b', 'f0^5 up-only': '#3a9a5b'}
    spare = ['#8e44ad', '#17a2b8', '#b5651d', '#e377c2', '#7f7f7f']   # other curves (e.g. f0^5.5 up-only) get the next
    for name, *_ in rows:                                            # colour not yet given out: no two curves match
        if name not in cols:
            cols[name] = next((c for c in spare if c not in cols.values()), None)
    for name, tr, trip, gs in rows:
        ax2.plot(rel, tr, lw=1.2, label=name + (f' (trip +{trip:.1f} s)' if trip is not None else ''),
                 color=cols.get(name))
    ax2.axhline(2.0, color='#c0392b', lw=1.0, ls='--', label='trip at +2 dB')
    for t, k in ev:
        if a.t_from < t < t_end:
            for ax in (ax1, ax2):
                ax.axvline(t, color='#bbbbbb', lw=0.8)
            ax1.text(t, ax1.get_ylim()[1], ' ' + k, fontsize=8, va='top', color='#555555')
    ax2.set_ylabel('guard 2 (dB re baseline)')
    ax2.set_xlabel('s re the ANC start')
    ax2.set_ylim(max(np.nanmin([np.nanmin(r[1]) for r in rows]) - 1, -25), 6)
    ax2.legend(loc='lower left', fontsize=8, frameon=False)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(str(out) + '.png', dpi=110)
    print(f'  wrote {out.name}.txt / .png')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0], formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('wav', nargs='?', help='anc_labtest run (.wav)')
    ap.add_argument('--base-wav', help='take the baseline from this run\'s wait phase (with --from)')
    ap.add_argument('--from', dest='t_from', type=float, default=0.0, help='replay start, s re the ANC start')
    ap.add_argument('--to', type=float, help='replay end, s re the ANC start')
    ap.add_argument('--exps', default='0,5,5u', help='baseline exponents P; trailing u = up-only (default 0,5,5u)')
    ap.add_argument('--no-gate', action='store_true', help='no transient gate (firmware before 2026-12-09)')
    ap.add_argument('--tag', default='', help='added to the output names')
    ap.add_argument('--fx', default=str(FX_DEFAULT), help='FxNLMS folder (tach_sim.py, tach_lock.py)')
    ap.add_argument('--check-tach', nargs='+', metavar=('NPZ', 'T'), help='check the f0 tracker: npz [t_from t_to]')
    a = ap.parse_args()
    if a.check_tach:
        v = a.check_tach
        check_tach(a.fx, v[0], *(float(s) for s in v[1:3]))
    elif a.wav:
        replay(a)
    else:
        ap.error('give a run .wav or --check-tach')


if __name__ == '__main__':
    main()
