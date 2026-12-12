#!/usr/bin/env python3
"""Exercise app/sea_state.py on synthetic logs: the IMU-only headline, the GPS + IMU swell figure, its receiver
choice, lag estimate, coherence gate and calm floor.

numpy only. Optional extras run when available: the Butterworth response against scipy, the DataFlash reader against
pymavlink and a real log (set SEA_STATE_LOG=/path/to/log.BIN).

Run with: python3 tests/test_sea_state.py
"""
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
import sea_state as ss  # noqa: E402

FS_IMU, FS_GPS = 50.0, 5.0
DURATION_S = 35 * 60
AUTO_FROM_S = 60.0
GPS_WEEK = 2448
failures = []


def check(name, ok, detail=''):
    print(f"  {'ok  ' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}")
    if not ok:
        failures.append(name)


def random_sea(t, f_lo, f_hi, hs, rng, n=60):
    """Heave (m, down-positive) and its second derivative: random-phase components spread over f_lo..f_hi."""
    f = np.linspace(f_lo, f_hi, n)
    amp = np.full(n, 1.0)
    phase = rng.uniform(0, 2 * np.pi, n)
    z = (amp[:, None] * np.sin(2 * np.pi * f[:, None] * t + phase[:, None])).sum(0)
    acc = (-(2 * np.pi * f[:, None]) ** 2 * amp[:, None] * np.sin(2 * np.pi * f[:, None] * t + phase[:, None])).sum(0)
    k = hs / (4 * np.std(z))
    return z * k, acc * k


def synthetic_log(z_fn, gps_alt_fn, rng, imu_noise=0.02, imu_bias=0.05, gps_instances=1):
    """A minimal ArduRover log dict as dataflash.read_messages would return it: AUTO from AUTO_FROM_S to the end."""
    ti = np.arange(0, DURATION_S, 1 / FS_IMU)
    _, acc = z_fn(ti)
    accz = -ss.G + acc + imu_bias + rng.normal(0, imu_noise, len(ti))  # FRD: -g at rest, down-positive motion
    tg = np.arange(0, DURATION_S, 1 / FS_GPS)
    gps = {'TimeUS': [], 'I': [], 'Status': [], 'GWk': [], 'GMS': [], 'Alt': []}
    for inst in range(gps_instances):
        alt = gps_alt_fn(tg, inst)
        gps['TimeUS'] += list(tg * 1e6)
        gps['I'] += [inst] * len(tg)
        gps['Status'] += [4] * len(tg)
        gps['GWk'] += [GPS_WEEK] * len(tg)
        gps['GMS'] += list(100_000_000 + tg * 1000)
        gps['Alt'] += list(alt)
    return {
        'IMU': {'TimeUS': ti * 1e6, 'I': np.zeros(len(ti)), 'AccX': np.zeros(len(ti)), 'AccY': np.zeros(len(ti)),
                'AccZ': accz},
        'ATT': {'TimeUS': ti[::5] * 1e6, 'Roll': np.zeros(len(ti[::5])), 'Pitch': np.zeros(len(ti[::5]))},
        'GPS': {k: np.asarray(v, dtype=float) for k, v in gps.items()},
        'GPA': {},
        'MODE': {'TimeUS': [0.0, AUTO_FROM_S * 1e6], 'ModeNum': [0.0, 10.0]},
        'MSG': {'Message': ['ArduRover V4.7.3 (test)']},
    }


def gps_height(z_fn, lag, rng, white=0.03, walk=0.01):
    """GPS height (m, up): the heave delayed by lag, plus white noise and a random walk (m / sqrt(s))."""
    def alt(tg, inst):
        z, _ = z_fn(tg - lag)
        drift = np.cumsum(rng.normal(0, walk * np.sqrt(1 / FS_GPS), len(tg)))
        return 30.0 - z + rng.normal(0, white, len(tg)) + drift
    return alt


def run_stats(result):
    """Median headline Hs, swell Hs and the first run's GPS info over the log's AUTO minutes."""
    run = result.runs[0]
    est = [result.at(t) for t in np.arange(run.start, run.end, 60)]
    est = [e for e in est if e is not None]
    hs = float(np.median([e.hs for e in est]))
    swell = [e.hs_swell for e in est if e.hs_swell is not None]
    return hs, (float(np.median(swell)) if swell else None), run.gps, est


def truth_hs(z_fn, result):
    run = result.runs[0]
    z, _ = z_fn(np.arange(run.start, run.end, 1 / FS_IMU) - result.runs[0].start + AUTO_FROM_S + ss.TRIM_S)
    return 4 * float(np.std(z))


def main():
    rng = np.random.default_rng(7)

    print("1. Wind sea in the wave band, GPS 0.2 s late")
    sea = lambda t: random_sea(t, 0.12, 0.45, 0.5, np.random.default_rng(1))
    res = ss.analyse(synthetic_log(sea, gps_height(sea, 0.2, rng), rng))
    hs, swell, gps, _ = run_stats(res)
    true = truth_hs(sea, res)
    check("blend used", gps['method'] == 'blend', str(gps))
    check("lag recovered", abs(gps['lag_s'] - 0.2) <= 0.04, f"{gps['lag_s']} s")
    check("swell Hs within 5% of truth", abs(swell / true - 1) <= 0.05, f"{swell:.3f} vs {true:.3f} m")
    check("headline Hs within 10% of truth", abs(hs / true - 1) <= 0.10, f"{hs:.3f} vs {true:.3f} m")
    hs_no_gps, *_ = run_stats(ss.analyse({**synthetic_log(sea, gps_height(sea, 0.2, rng), np.random.default_rng(7)),
                                          'GPS': {**synthetic_log(sea, gps_height(sea, 0.2, rng), rng)['GPS']}}))
    check("headline doesn't depend on GPS", abs(hs - hs_no_gps) < 0.005, f"{hs:.3f} vs {hs_no_gps:.3f} m")

    print("2. Plus a long swell at 16.7 s")
    swell_fn = lambda t: random_sea(t, 0.055, 0.065, 0.42, np.random.default_rng(2), n=5)
    both = lambda t: tuple(a + b for a, b in zip(sea(t), swell_fn(t)))
    res = ss.analyse(synthetic_log(both, gps_height(both, 0.2, rng), rng))
    hs, swell, gps, est = run_stats(res)
    true = truth_hs(both, res)
    check("blend used", gps['method'] == 'blend', str(gps))
    check("swell Hs within 7% of truth", abs(swell / true - 1) <= 0.07, f"{swell:.3f} vs {true:.3f} m")
    check("headline misses most of the swell", hs < 0.85 * true, f"{hs:.3f} vs {true:.3f} m")
    tp_swell = float(np.median([e.tp_swell for e in est if e.tp_swell]))
    check("swell peak period is the swell's", 14 <= tp_swell <= 20, f"{tp_swell:.1f} s")

    print("3. Calm: GPS noise alone")
    flat = lambda t: (np.zeros_like(t), np.zeros_like(t))
    res = ss.analyse(synthetic_log(flat, gps_height(flat, 0.2, rng, white=0.05, walk=0.02), rng))
    hs, swell, gps, _ = run_stats(res)
    check("headline reads calm", hs == 0.0, f"{hs:.3f} m")
    check("gate refuses GPS that doesn't track the IMU", gps['method'] == 'imu' and swell is None, str(gps))
    # And if a noisy blend did get through, the calm floor still reads it as 0
    t = np.arange(0, 1800, 1 / FS_IMU)
    gps_noise = rng.normal(0, 0.05, len(t)) + np.cumsum(rng.normal(0, 0.02 * np.sqrt(1 / FS_IMU), len(t)))
    z_noise = ss.blended_heave(rng.normal(0, 0.02, len(t)), np.interp(t, t[::10], gps_noise[::10]), FS_IMU)
    raw = 4 * float(np.std(z_noise[1500:-1500]))
    keep = slice(None, None, 10)
    run = ss.Run(t[keep], np.zeros(len(t[keep])), FS_IMU / 10, t[keep], np.zeros(len(t[keep])), z_swell=z_noise[keep])
    est = ss.window_stats(run, 900.0)
    check("GPS noise through the blend is a few cm", 0.03 <= raw < ss.BLEND_CALM_HS_M, f"{raw:.3f} m")
    check("calm floor reads it as 0", est.hs_swell == 0.0, f"{est.hs_swell}")

    print("4. GPS that doesn't see the same waves")
    other = lambda t: random_sea(t, 0.12, 0.45, 0.5, np.random.default_rng(99))
    res = ss.analyse(synthetic_log(sea, gps_height(other, 0.2, rng), rng))
    hs, swell, gps, _ = run_stats(res)
    check("gate falls back to IMU only", gps['method'] == 'imu' and swell is None, str(gps))

    print("5. Two receivers: the one that tracks the waves is chosen")
    def two_receivers(tg, inst):
        return gps_height(sea, 0.2, rng)(tg, 0) if inst == 1 else gps_height(other, 0.2, rng)(tg, 0)
    res = ss.analyse(synthetic_log(sea, two_receivers, rng, gps_instances=2))
    check("receiver 1 chosen", res.runs[0].gps.get('instance') == 1, str(res.runs[0].gps))

    print("6. Complementarity: identical, noise-free inputs give the single-pass IMU heave for any crossover")
    t = np.arange(0, 1800, 1 / FS_IMU)
    z, acc = random_sea(t, 0.05, 0.6, 0.6, np.random.default_rng(3))
    x, pad = ss._mirrored(acc, FS_IMU)
    nfft = 1 << (len(x) - 1).bit_length()
    f = np.fft.rfftfreq(nfft, 1 / FS_IMU)
    imu_once = np.fft.irfft(np.fft.rfft(x, nfft) * ss.butter_bandpass_gain(f, FS_IMU, ss.BLEND_BAND_HZ, ss.BLEND_BAND_ORDER) ** 2
                            * ss._integrate2(f), nfft)[pad:pad + len(t)]
    for fc in (0.08, 0.15, 0.3):
        diff = ss.blended_heave(acc, z, FS_IMU, fc=fc) - imu_once
        rms = float(np.sqrt(np.mean(diff[3000:-3000] ** 2)))
        check(f"fc {fc} Hz", rms < 1e-3, f"{rms * 1000:.2f} mm rms")

    print("7. Optional checks")
    try:
        from scipy.signal import butter, sosfreqz
        for band, order in ((ss.BAND_HZ, ss.BUTTER_ORDER), (ss.BLEND_BAND_HZ, ss.BLEND_BAND_ORDER)):
            # Second-order sections: a high-order (b, a) polynomial with a 0.045 Hz edge at 50 Hz is ill-conditioned
            sos = butter(order, [band[0] / (FS_IMU / 2), band[1] / (FS_IMU / 2)], 'band', output='sos')
            w, h = sosfreqz(sos, worN=np.linspace(0.001, 20, 400), fs=FS_IMU)
            err = float(np.max(np.abs(np.abs(h) - ss.butter_bandpass_gain(w, FS_IMU, band, order))))
            check(f"Butterworth response matches scipy {band} order {order}", err < 1e-6, f"{err:.1e}")
    except ImportError:
        print("  skip scipy not installed")
    log = os.environ.get('SEA_STATE_LOG')
    if log:
        res = ss.analyse_file(Path(log))
        for run in res.runs:
            est = [res.at(t) for t in np.arange(run.start, run.end, 60)]
            print(f"  {Path(log).name}: {len(est)} min, Hs {np.median([e.hs for e in est]):.2f} m, "
                  f"Tm02 {np.median([e.tm02 for e in est]):.1f} s, GPS {run.gps}")
        try:
            from pymavlink import DFReader
            import dataflash
            ours = dataflash.read_messages(Path(log), {'IMU': ('TimeUS', 'AccZ'), 'GPS': ('TimeUS', 'Alt')})
            ref = {'IMU': [], 'GPS': []}
            r = DFReader.DFReader_binary(log)
            while (m := r.recv_match(type=['IMU', 'GPS'])) is not None:
                ref[m.get_type()].append((m.TimeUS, m.AccZ if m.get_type() == 'IMU' else m.Alt))
            for k, field in (('IMU', 'AccZ'), ('GPS', 'Alt')):
                same = np.allclose(ours[k][field], [v for _, v in ref[k]]) and len(ours[k]['TimeUS']) == len(ref[k])
                check(f"DataFlash reader matches pymavlink ({k}.{field})", same)
        except ImportError:
            print("  skip pymavlink not installed")

    print(f"\n{'FAILED: ' + ', '.join(failures) if failures else 'all passed'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
