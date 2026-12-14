#!/usr/bin/env python3
"""Demo video of a lab ANC run: the Err spectrum over time, with the Err mic recording as the sound track.

Why: at a demo the audience cannot hear the ANC, because the Err mic sits at the fan outlet, far from their ears.
A video made from a recording (anc_labtest.py run, best with --buttons and SW4 / SW3 presses) shows two things:
- The spectrum. Gray is ANC off: the 10 s before the ANC start, without the status-print freezes. Blue is the
  0.75 s around each frame.
- The target tones, marked with their frequency and their reduction in dB: f0 and the blade-pass tone 6 f0, plus
  12 f0 when it lies inside the firmware's band (at 50 % and 30 % with 400-4000 Hz; tones_shown).
The sound track is what the Err mic picked up, so viewers with headphones hear the tones go away.

  python tools/anc_video.py <wav> [--from S] [--to S] [--fps 15] [--level DBFS] [--out FILE] [--stills S ...]
                                  [--ref WAV ... [--duties NAME ...]] [--off a:b,c:d]

--from and --to are seconds from the ANC start. Default: 3 s before the first pushbutton edge (or speed change) to
5 s after the last one, or 2-40 s when there are none. Keep the clip out of stretches where J17 L was frozen: the
wait-phase prints before the ANC start, and the diagnostics dump after a trip or the timed switch-off. There the
recording is not the Err mic, and a frozen stretch clicks. Check with "anc_labtest.py track".

Fan speed changes during the run (2026-12-04): give the runs at the other duties with --ref, as for
"anc_labtest.py speed". The wait phase of each is the ANC off at its duty. The gray curve, the tone marks and the
dB numbers then follow the duty the fan is at (anc_labtest.speed_frames: the 7-12 kHz level tells the duty, a fan
line above the ANC band follows f0); while the fan is between duties the numbers are hidden. Output off (SW4) comes
from the tones, as in "speed", so such a run needs no --buttons (and should not have them: a speed change looks
like a switch to the pushbutton search). --duties names the duties, the run's own first (e.g. --duties 100% 50%);
default: their f0.

ANC off from stretches of the run (2026-12-14): --off a:b,c:d (s re the ANC start) takes the gray curve and the dB
numbers from those stretches instead of the 10 s before the start, e.g. the SW4-off stretches of a pushbutton run. The
fan tones at the Err mic change with where people sit or stand: in 1214 fan100 the wait had 6 f0 5-7 dB louder than
the SW4-off stretches, so against the wait the numbers were off by that much, even while the output was off. Not with
--ref. The sound gain still comes from the wait.

The sound keeps one gain for the whole clip, so on and off keep their real difference. The ANC-off rms (of the
run's own duty) is brought to --level (default -24 dBFS) and peaks are soft-limited.

Output: "<name> video.mp4" next to the wav (measurements/ is gitignored). --stills writes PNG frames at those times
(s from the ANC start) for a quick look, without the video.

Needs ffmpeg from the imageio-ffmpeg package (pip install imageio-ffmpeg).
"""
import argparse
import subprocess
import sys
import tempfile
import warnings
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import welch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import anc_labtest as lt  # noqa: E402

FS = lt.FS
WIN_S = 0.75          # spectrum of each frame: this many seconds around it
NPER = 8192           # Welch segment (5.9 Hz bins), 50% overlap
F_LO, F_HI = 100.0, 12000.0
TONES = ((1, '轉速音'), (6, '葉片通過音'), (12, '葉片通過音 2 倍頻'))   # (multiple of f0, what it is), labelled
                                                                  # with its frequency (hz_text); see tones_shown
CAPTION_S = 2.5       # a caption stays this long after its event
C_OFF, C_ON, INK, GRID = '#7a7a7a', '#2a6fdb', '#222222', '#e3e3e3'
STATE_AFTER = {'ANC start': True, 'output on': True, 'restart (SW3)': True,
               'output off': False, 'guard trip': False, 'timed switch-off': False}
CAPTION = {'ANC start': 'ANC 啟動', 'output on': 'ANC 輸出打開', 'restart (SW3)': 'SW3：重新開始（W 歸零）',
           'output off': 'SW4：關閉 ANC 輸出', 'guard trip': '發散保護：靜音', 'timed switch-off': '定時關閉'}


def masked_welch(x, a, b):
    """Welch PSD (NPER, 50% overlap) over [a, b) s, without segments that touch a frozen stretch of J17 L; returns
    (f, psd, number of segments)."""
    i0 = max(int(a * FS), 0)
    seg = x[i0:int(b * FS)]
    ok = lt.frozen_free(x, a, b)
    w = np.hanning(NPER)
    norm = FS * np.sum(w ** 2)
    acc, n = np.zeros(NPER // 2 + 1), 0
    for i in range(0, seg.size - NPER + 1, NPER // 2):
        if ok[i:i + NPER].all():
            acc += 2 * np.abs(np.fft.rfft(seg[i:i + NPER] * w)) ** 2 / norm
            n += 1
    if n == 0:
        sys.exit(f'No clean {NPER}-sample segment in {a:.1f}-{b:.1f} s.')
    return np.fft.rfftfreq(NPER, 1 / FS), acc / n, n


def tone_power(f, p, fc):
    return float(np.sum(p[np.abs(f - fc) <= lt.TONE_HW + 1e-9]) * (f[1] - f[0]))


def hz_text(f):
    """A tone's label: 596 Hz below 1 kHz, 3.6 kHz above."""
    return f'{f:.0f} Hz' if f < 1000 else f'{f / 1000:.1f} kHz'


def tones_shown(f0, band):
    """The tones shown at one duty: f0 and 6 f0 always, 12 f0 when it lies inside the firmware's band (from the log;
    400-4000 Hz: at 50 % and 30 %, where it is one of the strongest lines ANC takes away, not at 100 %)."""
    hi = band[1] if band else 4000.0
    return [k for k, _ in TONES if k in (1, 6) or k * f0 <= hi]


def off_reference(x, ta, f0, name, band, spans=None):
    """ANC off of one duty: the spectrum of the 10 s before the ANC start, or of the stretches (a, b) in s re the ANC
    start (--off, pooled by their segment counts), f0, the tones shown and their powers."""
    parts = [masked_welch(x, ta + a, ta + b) for a, b in (spans or [(-10.5, -0.5)])]
    n = sum(k for _, _, k in parts)
    f, p = parts[0][0], sum(q * k for _, q, k in parts) / n
    return dict(f=f, p=p, f0=f0, name=name, shown=tones_shown(f0, band),
                tone={k: tone_power(f, p, k * f0) for k, _ in TONES})


def speed_track(wav, x, ta, refs, names, band):
    """Fan speed changes (--ref): the duties' ANC-off references (the run's own first, then each --ref run's wait
    phase), and per anc_labtest.speed_frames frame the duty (-1 between duties) and f0; the duty changes
    [(time, from, to)] and the output-off stretches [(start, end)], in s of the recording."""
    duties = [lt.duty_ref(wav)] + [lt.duty_ref(r) for r in refs]
    if names and len(names) != len(duties):
        sys.exit(f'--duties needs {len(duties)} names: the run itself first, then one per --ref.')
    t, duty, f0, _, att = lt.speed_frames(x, ta, duties)
    _, offs = lt.speed_offs(t, duty, att)
    out = [off_reference(x, ta, duties[0]['f0'], names[0] if names else None, band)]
    for i, r in enumerate(refs, 1):
        _, xr, meta, log = lt.load_run(r)
        tr = meta['anc_start_s'] if 'anc_start_s' in meta else lt.find_anc_start(xr, log, meta['runner_start_s'],
                                                                                 meta['runner_exit_s'])[0]
        out.append(off_reference(xr, tr, duties[i]['f0'], names[i] if names else None, band))
    for d in out:
        d['name'] = d['name'] or f'f0 {d["f0"]:.0f} Hz'
    changes, cur, last = [], None, None   # a change sits midway between the last frame at the old duty and the next
    for i in np.flatnonzero(duty >= 0):
        if cur is not None and duty[i] != cur:
            changes.append((ta + 0.5 * (t[last] + t[last + 1]), cur, int(duty[i])))
        cur, last = int(duty[i]), i
    return dict(refs=out, t=t + ta, duty=duty, f0=f0, changes=changes, offs=[(ta + a, ta + b) for a, b in offs])


def timeline(m, sp=None):
    """[(time in the recording, output on?, event kind)] from the ANC start and the pushbutton edges. With speed
    changes (sp) the output-off stretches found from the tones replace the pushbutton edges."""
    evs = m['sw'].get('events') or [dict(kind='ANC start', t=m['ta'])]
    tl = [(ev['t'], STATE_AFTER.get(ev['kind'], True), ev['kind']) for ev in evs]
    if sp is not None:
        tl = [e for e in tl if e[2] not in lt.SW_KINDS]
        stops = [te for te, _, k in tl if k in ('guard trip', 'timed switch-off')]
        for a, b in sp['offs']:
            if any(abs(a - s) < 1.5 for s in stops):   # the mute after a trip is no SW4
                continue
            tl.append((a, False, 'output off'))
            if b < sp['t'][-1]:
                tl.append((b, True, 'output on'))
        tl.sort()
    return tl


def state_at(tl, t):
    on, kind, t_ev = False, None, None
    for te, st, k in tl:
        if te <= t:
            on, kind, t_ev = st, k, te
    return on, kind, t_ev


def caption_at(tl, changes, refs, t):
    """The caption of the latest event (ANC start, pushbutton, trip, speed change) less than CAPTION_S before t."""
    evs = [(te, CAPTION[k]) for te, _, k in tl if k in CAPTION]
    evs += [(te, f'風扇 {refs[a]["name"]} → {refs[b]["name"]}') for te, a, b in changes]
    past = [e for e in evs if e[0] <= t]
    if not past:
        return ''
    te, text = max(past, key=lambda e: e[0])
    return text if t - te < CAPTION_S else ''


def make_audio(x, m, a, b, level_db, path):
    """The clip a-b s at one gain: the ANC-off rms (frozen stretches left out) to level_db, soft-limited, 20 ms fades."""
    ta = m['ta']
    ref = x[int((ta - 10.5) * FS):int((ta - 0.5) * FS)][lt.frozen_free(x, ta - 10.5, ta - 0.5)]
    gain = 10 ** (level_db / 20) / max(float(np.sqrt(np.mean(ref ** 2))), 1e-12)
    y = x[int(a * FS):int(b * FS)] * gain
    y = 0.95 * np.tanh(y / 0.95)
    n = int(0.02 * FS)
    y[:n] *= np.linspace(0, 1, n)
    y[-n:] *= np.linspace(1, 0, n)
    wavfile.write(str(path), FS, (y * 32767).astype(np.int16))
    return 20 * np.log10(gain)


def set_marks(marks, ref):
    """Move the tone marks to the multiples of the duty's f0, label them with their frequency, hide the others."""
    for (line, text), (k, what) in zip(marks, TONES):
        fk = k * ref['f0']
        line.set_xdata([fk, fk])
        text.set_x(fk)
        text.set_text(f' {hz_text(fk)}\n {what}')
        line.set_visible(k in ref['shown'])
        text.set_visible(k in ref['shown'])


def build_figure(refs, sel, speed_mode, off_label=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': ['Microsoft JhengHei', 'DejaVu Sans'], 'axes.unicode_minus': False,
                         'font.size': 15, 'axes.edgecolor': '#999999', 'axes.labelcolor': INK,
                         'xtick.color': INK, 'ytick.color': INK})
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    gs = fig.add_gridspec(3, 1, height_ratios=[1.15, 5.0, 0.42], hspace=0.42, left=0.08, right=0.97, top=0.98,
                          bottom=0.1)
    head, ax, bar = fig.add_subplot(gs[0]), fig.add_subplot(gs[1]), fig.add_subplot(gs[2])
    head.axis('off')
    f = refs[0]['f'][sel]
    dbs = [10 * np.log10(r['p'][sel] + 1e-30) for r in refs]
    label = off_label or ('ANC 關（同一轉速，啟動前 10 秒平均）' if speed_mode else 'ANC 關（啟動前 10 秒平均）')
    (ref_line,) = ax.plot(f, dbs[0], color=C_OFF, lw=1.2, label=label)
    (live,) = ax.plot(f, dbs[0], color=C_ON, lw=1.0, label='現在')
    marks = []
    for k, _ in TONES:
        marks.append((ax.axvline(k * refs[0]['f0'], color='#555555', lw=0.9, ls=':', zorder=0),
                      ax.text(k * refs[0]['f0'], 0.98, '', transform=ax.get_xaxis_transform(), va='top', ha='left',
                              fontsize=13, color='#444444')))
    set_marks(marks, refs[0])
    ax.set_xscale('log')
    ax.set_xlim(F_LO, F_HI)
    ticks = (100, 200, 500, 1000, 2000, 5000, 10000)
    ax.set_xticks(ticks)
    ax.set_xticklabels([f'{t // 1000}k' if t >= 1000 else str(t) for t in ticks])
    ax.minorticks_off()
    ax.set_ylim(min(float(np.percentile(v, 1)) for v in dbs) - 8, max(float(v.max()) for v in dbs) + 6)
    ax.set_xlabel('頻率 (Hz)')
    ax.set_ylabel('誤差麥克風 (dB)')
    ax.grid(True, lw=0.6, color=GRID)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.legend(loc='lower left', frameon=False, fontsize=14)
    state = head.text(0.0, 0.72 if speed_mode else 0.5, '', fontsize=32, fontweight='bold', va='center', ha='left')
    duty = head.text(0.0, 0.1, '', fontsize=19, va='center', ha='left', color=INK) if speed_mode else None
    nums = head.text(0.24, 0.78, '', fontsize=24, va='center', ha='left', color=INK)
    cap = head.text(0.24, 0.18, '', fontsize=19, va='center', ha='left', color='#b03a2e')
    return dict(fig=fig, bar=bar, ref=ref_line, live=live, dbs=dbs, marks=marks, state=state, duty=duty, nums=nums,
                cap=cap)


def duty_stretches(changes, refs, a, b):
    """[(start, end, name)] of the fan duties within a-b s of the recording, split at the speed changes."""
    d = 0
    for te, _, to in changes:
        if te <= a:
            d = to
    out, t0 = [], a
    for te, _, to in changes:
        if a < te < b:
            out.append((t0, te, refs[d]['name']))
            t0, d = te, to
    return out + [(t0, b, refs[d]['name'])]


def draw_bar(bar, tl, a, b, ta, stretches=()):
    """Timeline under the spectrum: blue while the output is on, gray while off, the fan duty written in it with
    speed changes; returns the cursor line."""
    edges = [a] + [te for te, _, _ in tl if a < te < b] + [b]
    for t0, t1 in zip(edges[:-1], edges[1:]):
        on = state_at(tl, 0.5 * (t0 + t1))[0]
        bar.axvspan(t0 - ta, t1 - ta, color=C_ON if on else '#c9c9c9', lw=0)
    for t0, t1, name in stretches:
        if t1 - t0 < 0.07 * (b - a):   # too short for the name
            continue
        mid = 0.5 * (t0 + t1)
        bar.text(mid - ta, 0.5, f'風扇 {name}', ha='center', va='center', fontsize=11,
                 color='white' if state_at(tl, mid)[0] else INK, transform=bar.get_xaxis_transform())
    bar.set_xlim(a - ta, b - ta)
    bar.set_yticks([])
    bar.set_xlabel('ANC 啟動後的時間 (s)　藍 = ANC 開、灰 = 關', fontsize=12)
    for s in ('top', 'right', 'left'):
        bar.spines[s].set_visible(False)
    return bar.axvline(a - ta, color=INK, lw=2.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('wav')
    ap.add_argument('--from', dest='t_from', type=float, help='clip start, s from the ANC start')
    ap.add_argument('--to', dest='t_to', type=float, help='clip end, s from the ANC start')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--level', type=float, default=-24.0, help='ANC-off rms of the sound track, dBFS')
    ap.add_argument('--out', help='output .mp4 (default: "<name> video.mp4" next to the wav)')
    ap.add_argument('--stills', type=float, nargs='+', help='only write PNG frames at these times (s from the start)')
    ap.add_argument('--ref', nargs='+', default=[],
                    help='speed changes: runs at the other fan duties (their wait phase is the ANC off there)')
    ap.add_argument('--duties', nargs='+', help='with --ref: names of the duties, the run itself first (100%% 50%%)')
    ap.add_argument('--off', help='ANC off for the gray curve and the dB numbers: these stretches of the run, s re the '
                                  'ANC start, as a:b,c:d (e.g. the SW4-off stretches), instead of the 10 s before the '
                                  'start; not with --ref')
    a = ap.parse_args()
    if a.duties and not a.ref:
        sys.exit('--duties goes with --ref.')
    if a.off and a.ref:
        sys.exit('--off goes without --ref: with --ref, each duty\'s ANC off is its wait phase.')
    spans = [tuple(float(v) for v in s.split(':')) for s in a.off.split(',')] if a.off else None

    m = lt.measure(a.wav)
    base, ta = m['base'], m['ta']
    _, x, _, _ = lt.load_run(a.wav)
    band = m['log']['band']
    sp = speed_track(a.wav, x, ta, a.ref, a.duties, band) if a.ref else None
    refs = sp['refs'] if sp else [off_reference(x, ta, m['f0'], None, band, spans)]
    changes = sp['changes'] if sp else []
    tl = timeline(m, sp)
    marks_t = sorted([te - ta for te, _, k in tl if k != 'ANC start'] + [te - ta for te, _, _ in changes])
    t_from = a.t_from if a.t_from is not None else (marks_t[0] - 3.0 if marks_t else 2.0)
    t_to = a.t_to if a.t_to is not None else (marks_t[-1] + 5.0 if marks_t else 40.0)
    t_to = min(t_to, x.size / FS - ta - WIN_S)
    ca, cb = ta + t_from, ta + t_to
    sel = (refs[0]['f'] >= F_LO) & (refs[0]['f'] <= F_HI)

    g = build_figure(refs, sel, sp is not None, 'ANC 關（同一段錄音 SW4 關的時段平均）' if spans else None)
    cursor = draw_bar(g['bar'], tl, ca, cb, ta, duty_stretches(changes, refs, ca, cb) if sp else ())
    shown = [0]   # the duty whose reference and tone marks are drawn (kept while the fan is between duties)

    def update(t):
        """Draw the frame of time t (s in the recording)."""
        seg = x[int((t - WIN_S / 2) * FS):int((t + WIN_S / 2) * FS)]
        f, p = welch(seg, FS, window='hann', nperseg=NPER, noverlap=NPER // 2)
        g['live'].set_ydata(10 * np.log10(p[sel] + 1e-30))
        d, f0 = 0, refs[0]['f0']
        if sp is not None and t >= sp['t'][0]:
            i = min(int(round((t - sp['t'][0]) / lt.SPEED_HOP)), sp['t'].size - 1)
            d = int(sp['duty'][i])
            if d >= 0:
                f0 = float(sp['f0'][i]) if np.isfinite(sp['f0'][i]) else refs[d]['f0']
        if d >= 0 and d != shown[0]:
            shown[0] = d
            g['ref'].set_ydata(g['dbs'][d])
            set_marks(g['marks'], refs[d])
        r = refs[shown[0]]
        on = state_at(tl, t)[0]
        g['state'].set_text('ANC 開' if on else 'ANC 關')
        g['state'].set_color(C_ON if on else '#666666')
        if g['duty'] is not None:
            g['duty'].set_text(f'風扇 {r["name"]}' if d >= 0 else '風扇轉速改變中')
        parts = []
        for k in r['shown'] if d >= 0 else ():
            db = 10 * np.log10(r['tone'][k] / max(tone_power(f, p, k * f0), 1e-30))
            parts.append(f'{hz_text(k * r["f0"])} {"降" if db >= 0 else "升"} {abs(db):4.1f} dB')
        g['nums'].set_text('　　'.join(parts))
        g['nums'].set_fontsize(24 if len(parts) <= 2 else 20)   # three tones: smaller, to fit the width
        g['cap'].set_text(caption_at(tl, changes, refs, t))
        cursor.set_xdata([t - ta, t - ta])

    fig = g['fig']
    if a.stills:
        for s in a.stills:
            update(ta + s)
            p = Path(f'{base} still {s:+.1f}s.png')
            fig.savefig(p, dpi=100)
            print('wrote', p.name)
        return

    import imageio_ffmpeg
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    plt.rcParams['animation.ffmpeg_path'] = ffmpeg
    out = Path(a.out) if a.out else Path(f'{base} video.mp4')
    n = int((cb - ca) * a.fps)
    with tempfile.TemporaryDirectory() as tmp:
        silent, audio = Path(tmp) / 'video.mp4', Path(tmp) / 'audio.wav'
        gain_db = make_audio(x, m, ca, ca + n / a.fps, a.level, audio)
        writer = FFMpegWriter(fps=a.fps, codec='libx264', extra_args=['-pix_fmt', 'yuv420p', '-crf', '20'])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', UserWarning)
            with writer.saving(fig, str(silent), dpi=100):
                for i in range(n):
                    update(ca + i / a.fps)
                    writer.grab_frame()
        subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-i', str(silent), '-i', str(audio), '-c:v', 'copy',
                        '-c:a', 'aac', '-b:a', '192k', '-shortest', str(out)], check=True)
    print(f'wrote {out} ({n / a.fps:.1f} s, {t_from:+.1f} to {t_from + n / a.fps:+.1f} s from the ANC start, '
          f'{a.fps:g} fps; sound gain {gain_db:+.1f} dB, ANC off at {a.level:g} dBFS rms)')


if __name__ == '__main__':
    main()
