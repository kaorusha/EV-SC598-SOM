#!/usr/bin/env python3
"""Write the step table of the tach build (ANC_TACH, anc_tach.h): measurements/anc_paths/tach_table.bin.

The tach build cancels the fan orders k f0 with one complex weight per order (narrowband FxLMS on the rotor angle
from the tach edges). Its update is w_k -= e C_k exp(-j k phi) with

    C_k(f0) = s(f0) mu conj(S_k) / (|S_k|^2 + floor(k f0)),   S_k = S-hat(k f0),   mu = 2 / (tau fs)

the same steps as run_tach in the FxNLMS repo's tach_sim.py (functions copied from f4d308d):
- mu / |S_k|^2 makes every order converge with the time constant tau. The floor (FLOOR_DB under the largest
  |S-hat|^2 within FLOOR_HZ of k f0) keeps orders in a notch of S-hat from getting huge steps.
- s(f0) scales all steps down until the loop's largest amplification (Glover's equivalent linear controller,
  sensitivity_peak) is at most --max-db. Without it 30 % and 50 % duty diverged in the sim at tau 5-10 ms.
- An order is on only where k f0 lies in --band; C_k = 0 elsewhere.

The table has one row per --step Hz of f0 over --f0 (s from a 4 Hz grid, as in tach_sim, linearly interpolated);
the firmware interpolates between rows. It is computed from the S-hat the firmware will load: by default
measurements/anc_paths/second_path.bin when it passes the firmware's checks (Load_Path_File), else the compiled-in
second_path.h. The file stores that S-hat's FNV-1a hash and the firmware refuses a table made for another S-hat, so
run this again after every new S-hat (export_paths.py S ... --runtime, or a new second_path.h).

  python tools/tach_table.py [--orders 1,5,6,12] [--tau 0.02] [--max-db 3] [--band 150-4000] [--f0 125-625] [--step 0.5]
                             [--s-hat FILE] [--out FILE]

File format: anc_tach.h. The printout gives, every --every Hz of f0, the step scale s, the predicted largest
amplification and where, and per order |S-hat(k f0)| and the time constant 2 / (|C_k| |S_k| fs).
"""
import argparse
import re
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import maximum_filter1d

sys.path.insert(0, str(Path(__file__).resolve().parent))
import export_paths as ep  # noqa: E402  REPO, RUNTIME, TAPS, header_taps

FS = 48000                       # ANC_CORE_FS
OUT = ep.REPO / 'measurements' / 'anc_paths' / 'tach_table.bin'
MAX_ORDERS, MAX_K, TABLE_MAX = 8, 64, 8192   # ANC_TACH_MAX_ORDERS, ANC_TACH_MAX_K, ANC_TACH_TABLE_MAX
NOTE_BYTES = 48                  # ANC_TACH_TABLE_NOTE
FLOOR_DB, FLOOR_HZ = -20.0, 400.0
SENS_MAX_DB = 3.0
SCHED_STEP = 4.0                 # f0 grid of the step scale s (tach_sim: 4 Hz)


def s_hat_hash(h):
    """FNV-1a 32 over the float32 taps as little-endian bytes (anc_tach.c path_hash)."""
    v = 2166136261
    for b in np.asarray(h, '<f4').tobytes():
        v = ((v ^ b) * 16777619) & 0xFFFFFFFF
    return v


def firmware_s_hat(path=None):
    """(taps float32, description): the S-hat the ANC firmware uses. Without path: measurements/anc_paths/
    second_path.bin if it passes the firmware's checks (Audio_Talkthrough_I2S.c Load_Path_File), else second_path.h."""
    rel, code = ep.RUNTIME['S']
    p = Path(path) if path else ep.REPO / rel
    if p.suffix.lower() == '.h':
        src = p.read_text(encoding='utf-8')
        body = src[src.index('SECOND_PATH[SECOND_PATH_TAPS] = {'):]
        h = np.array([float(v) for v in re.findall(r'([-+]?\d\.\d+e[-+]\d+)f', body[:body.index('};')])], np.float32)
        if h.size != ep.TAPS:
            sys.exit(f'{p}: {h.size} taps, expected {ep.TAPS}')
        return h, f'{p.name} (compiled in)'
    if p.exists():
        raw = p.read_bytes()
        head = np.frombuffer(raw[4:20], '<u4') if len(raw) >= 128 else None
        ok = (head is not None and raw[:4] == b'ANCP' and list(head) == [1, code, FS, ep.TAPS]
              and len(raw) >= 128 + 4 * ep.TAPS)
        if ok:
            h = np.frombuffer(raw[128:128 + 4 * ep.TAPS], '<f4').copy()
            ok = bool(np.all(np.isfinite(h)) and np.all(np.abs(h) < 1.0))
        if ok:
            note = raw[20:128].rstrip(b'\0').decode('ascii', 'replace')
            return h, f'{p.relative_to(ep.REPO) if p.is_relative_to(ep.REPO) else p} ({note})'
        if path:
            sys.exit(f'{p}: fails the firmware checks')
        print(f'{rel} fails the firmware checks: the firmware uses second_path.h')
    elif path:
        sys.exit(f'Not found: {p}')
    return ep.header_taps('S'), 'second_path.h (compiled in; no runtime S-hat)'


# ---- from tach_sim.py (FxNLMS f4d308d), unchanged apart from the comments

def s_response(s_hat, floor_db=FLOOR_DB, floor_hz=FLOOR_HZ, band=None):
    """S-hat's response (0.37 Hz grid) and the step floor: floor_db under the largest |S-hat|^2 within +-floor_hz."""
    NF = 1 << 17
    H = np.fft.rfft(np.asarray(s_hat, np.float64), NF)
    fg = np.arange(len(H)) * FS / NF
    P = np.abs(H) ** 2
    if floor_hz > 0:
        floor = maximum_filter1d(P, 2 * int(floor_hz / fg[1]) + 1, mode='nearest')
    else:
        floor = np.full_like(P, P[(fg >= band[0]) & (fg <= band[1])].max())
    return H, fg, 10 ** (floor_db / 10) * floor


def interp_c(f, fg, H):
    return np.interp(f, fg, H.real) + 1j * np.interp(f, fg, H.imag)


def sensitivity_peak(H, fg, f0, ks, Sk, g, fmax=6000.0):
    """Largest |1 / (1 - S C)| (dB) and where (Hz), C = -sum_k g_k / 2 [conj(Sk) / (z e^{-j w_k} - 1)
    + Sk / (z e^{j w_k} - 1)]: the per-order NB-FxLMS at a fixed speed as a linear controller (Glover 1977); S = S-hat.
    Over 20 Hz-fmax, 2 Hz or more from every order. 2026-11-26 sims: +12 dB or more diverged, 6 dB or less stable."""
    sel = (fg > 20) & (fg < fmax)
    z = np.exp(2j * np.pi * fg[sel] / FS)[:, None]
    wk = (2 * np.pi * f0 / FS) * ks[None, :]
    C = -np.sum(g / 2 * (np.conj(Sk) / (z * np.exp(-1j * wk) - 1) + Sk / (z * np.exp(1j * wk) - 1)), axis=1)
    sens = np.abs(1 / (1 - H[sel] * C))
    sens *= np.min(np.abs(fg[sel][:, None] - f0 * ks[None, :]), axis=1) > 2.0
    i = int(np.argmax(sens))
    return 20 * np.log10(sens[i]), float(fg[sel][i])


def step_schedule(H, fg, floor, f0_grid, K, band, mu, max_db):
    """Per f0: the largest s (<= 1) with sensitivity_peak <= max_db for the steps s mu / (|Sk|^2 + floor).
    Returns (s, peak dB, at Hz) arrays."""
    out = []
    for f in f0_grid:
        ks = K[(K * f >= band[0]) & (K * f <= band[1])]
        if not len(ks):
            out.append((1.0, 0.0, 0.0))
            continue
        Sk = interp_c(ks * f, fg, H)[None, :]
        g = (mu / (np.abs(Sk) ** 2 + np.interp(ks * f, fg, floor)))
        p, fp = sensitivity_peak(H, fg, f, ks, Sk, g)
        s = 1.0
        if max_db is not None and p > max_db:
            lo, hi = 1e-4, 1.0
            for _ in range(16):
                mid = np.sqrt(lo * hi)
                if sensitivity_peak(H, fg, f, ks, Sk, g * mid)[0] > max_db:
                    hi = mid
                else:
                    lo = mid
            s = lo
            p, fp = sensitivity_peak(H, fg, f, ks, Sk, g * s)
        out.append((s, p, fp))
    return tuple(np.array(v) for v in zip(*out))

# ----


def table(s_hat, orders, tau, max_db, band, f0_lo, f0_hi, step):
    """(rows f0, C [rows, orders] complex, schedule (grid, s, peak, at), H, fg)"""
    K = np.asarray(orders, np.float64)
    mu = 2.0 / (tau * FS)
    H, fg, floor = s_response(s_hat)
    grid = np.arange(np.floor(f0_lo / SCHED_STEP) * SCHED_STEP, f0_hi + SCHED_STEP, SCHED_STEP)
    s_grid, p_grid, fp_grid = step_schedule(H, fg, floor, grid, K, band, mu, max_db)
    f0 = f0_lo + step * np.arange(int(round((f0_hi - f0_lo) / step)) + 1)
    fk = f0[:, None] * K[None, :]
    Sk = interp_c(fk, fg, H)
    s = np.interp(f0, grid, s_grid)[:, None]
    C = s * mu * np.conj(Sk) / (np.abs(Sk) ** 2 + np.interp(fk, fg, floor))
    C[(fk < band[0]) | (fk > band[1])] = 0
    return f0, C, (grid, s_grid, p_grid, fp_grid), H, fg


def write(path, f0, C, orders, tau, max_db, band, h, note):
    n = len(orders)
    head = (b'ANCT' + np.array([1, FS, n, len(f0)], '<u4').tobytes()
            + np.array([f0[0], f0[1] - f0[0]], '<f4').tobytes()
            + np.array([s_hat_hash(h)], '<u4').tobytes()
            + np.array(list(orders) + [0] * (MAX_ORDERS - n), '<u4').tobytes()
            + np.array([tau, max_db, band[0], band[1]], '<f4').tobytes()
            + note.encode('ascii', 'replace')[:NOTE_BYTES - 1].ljust(NOTE_BYTES, b'\0'))
    assert len(head) == 128
    data = np.stack([C.real, C.imag], axis=-1).astype('<f4')   # [rows][orders][re, im]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(head + data.tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--orders', default='1,5,6,12',
                    help='fan orders k, comma separated (default 1,5,6,12: 5 f0 left out in 1,6 was the loudest fan '
                         'tone left with the tach build, 2026-12-10; 12 f0 is the strongest line in the 400-4000 Hz band '
                         'at 50 %% duty and is on only while 12 f0 lies in --band, i.e. f0 <= 333 Hz, 2026-12-11)')
    ap.add_argument('--tau', type=float, default=0.02, help='time constant of every order before the scaling, s '
                                                           '(default 0.02, as tach_sim)')
    ap.add_argument('--max-db', type=float, default=SENS_MAX_DB,
                    help=f'largest amplification allowed anywhere, dB (default {SENS_MAX_DB:g})')
    ap.add_argument('--band', default='150-4000', help='an order is on while k f0 lies in this band, Hz')
    ap.add_argument('--f0', default='125-625',
                    help='f0 range of the table, Hz (default 125-625: 20 %% duty, 133 Hz, to 100 %%, up to 604 Hz seen; '
                         'outside it every order fades off. 4 orders over 100-700 Hz at 0.5 Hz would be 9608 floats, '
                         'over the firmware\'s 8192)')
    ap.add_argument('--step', type=float, default=0.5,
                    help='f0 step between rows, Hz (default 0.5: with the firmware\'s linear interpolation order 12 stays '
                         'within 17 deg of the exact step at any f0, the worst next to the S-hat notch near 1.54 kHz, and '
                         'order 6 within 6 deg; 1 Hz leaves up to 37 deg on order 12, 2026-12-11)')
    ap.add_argument('--every', type=float, default=50.0, help='print a row every this many Hz of f0')
    ap.add_argument('--s-hat', help='S-hat file (.bin or .h); default: what the firmware loads. The firmware refuses a '
                                    'table made for any other S-hat, so this is for offline checks')
    ap.add_argument('--out', default=str(OUT), help='output file (default measurements/anc_paths/tach_table.bin)')
    a = ap.parse_args()

    orders = [int(v) for v in a.orders.split(',') if v]
    band = tuple(float(v) for v in a.band.split('-'))
    f0_lo, f0_hi = (float(v) for v in a.f0.split('-'))
    if not (1 <= len(orders) <= MAX_ORDERS) or any(k < 1 or k > MAX_K for k in orders):
        sys.exit(f'1 to {MAX_ORDERS} orders, each 1..{MAX_K}')
    n_rows = int(round((f0_hi - f0_lo) / a.step)) + 1
    if n_rows < 2 or n_rows * len(orders) * 2 > TABLE_MAX:
        sys.exit(f'{n_rows} rows x {len(orders)} orders do not fit the firmware table ({TABLE_MAX} floats)')

    t0 = time.time()
    h, desc = firmware_s_hat(a.s_hat)
    f0, C, (grid, s_grid, p_grid, fp_grid), H, fg = table(h, orders, a.tau, a.max_db, band, f0_lo, f0_hi, a.step)
    name = desc.split(' (')[-1].rstrip(')').split(',')[0] if '(' in desc else desc
    note = f'{name[:30]} {time.strftime("%Y-%m-%d %H:%M")}'
    out = Path(a.out)
    write(out, f0, C, orders, a.tau, a.max_db, band, h, note)

    print(f'S-hat: {desc}, hash {s_hat_hash(h):08x}')
    print(f'Orders {",".join(map(str, orders))}, tau {1e3 * a.tau:g} ms, largest amplification {a.max_db:g} dB, '
          f'orders on for k f0 in {band[0]:g}-{band[1]:g} Hz; f0 {f0[0]:g}-{f0[-1]:g} Hz every {a.step:g} Hz '
          f'({len(f0)} rows), s from a {SCHED_STEP:g} Hz grid')
    print(f'Wrote {out} ({out.stat().st_size} bytes, note "{note}") in {time.time() - t0:.1f} s')
    print()
    print('   f0 Hz    s     peak dB at Hz   ' + '   '.join(f'k={k}: |S| dB  tau ms' for k in orders))
    for f in np.arange(np.ceil(f0[0] / a.every) * a.every, f0[-1] + 1e-9, a.every):
        r = int(round((f - f0[0]) / a.step))
        i = int(np.argmin(np.abs(grid - f)))
        cells = []
        for j, k in enumerate(orders):
            c = C[r, j]
            if c == 0:
                cells.append(f'k={k}:    off         ')
                continue
            sk = abs(interp_c(k * f0[r], fg, H))
            cells.append(f'k={k}: {20 * np.log10(sk):7.1f} {1e3 * 2 / (abs(c) * sk * FS):7.1f}')
        print(f'  {f0[r]:6.1f}  {s_grid[i]:5.3f}  {p_grid[i]:6.1f} {fp_grid[i]:7.0f}   ' + '   '.join(cells))


if __name__ == '__main__':
    main()
