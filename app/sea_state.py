"""Sea state estimated from a boat's own autopilot log: significant wave height and peak period from IMU heave.

Method (developed on the SubReels tow-boat logs): earth-frame vertical specific force from the IMU, rotated with the
logged roll and pitch, gravity removed, band-passed (2nd-order Butterworth, zero phase), integrated twice to heave with
the band-pass applied after each integration;
Hs = 4 x std(heave) over a 20-minute window, Tp = peak of the heave spectrum. Only the parts of a log in AUTO are
used: a boat running a mission holds a steady course and speed, so pilot manoeuvres, docking and handling ashore
don't read as waves.

The rotation matters: body-frame AccZ alone reads g(1 - cos roll cos pitch) whenever the boat rolls, always positive,
and that term's slow envelope integrates into false heave (on a 4-5 deg rms rolling day off Kawaihae, 8 Dec 2026, it
added up to a quarter to Hs).

The band's low edge stays at 0.08 Hz (12.5 s), where the SubReels estimates matched conditions seen on the water.
Double integration amplifies anything slower by 1/f^2: widening the band to 0.05 Hz or below kept raising Hs, with an
apparent 15-17 s "swell" that wasn't there (attitude and drift error, not waves).

This is an estimate, not a wave buoy. Swell longer than 1 / BAND_HZ[0] seconds is filtered out, and while the boat is
moving Tp is the encounter period (the rate it meets the waves), not the true wave period.

Swell, as an extra figure: GPS height doesn't drift at 10-30 s periods the way doubly integrated acceleration does,
but is noisy at short ones. Where the GPS receiver's height tracks the IMU heave in the wave band (coherence gate),
the two are blended: GPS below BLEND_FC_HZ, IMU above, over BLEND_BAND_HZ, giving a swell-inclusive Hs alongside the
IMU-only headline. The headline stays IMU-only: it is the figure that has matched conditions seen on the water.
On a stationary boat GPS noise alone reads up to ~0.09 m through the blend, hence its own calm floor.

numpy only: the filtering is done in the frequency domain with the digital Butterworth's magnitude response, which is
exactly what forward-backward (filtfilt) filtering applies.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

import dataflash

G = 9.80665
BAND_HZ = (0.08, 1.0)  # Wave band: 12.5 s to 1 s periods
BUTTER_ORDER = 2
WINDOW_S = 1200.0  # Hs/Tp window centred on each odometer minute
MIN_WINDOW_S = 300.0  # Less AUTO data than this around a minute gives no estimate
TRIM_S = 30.0  # Dropped from each end of an AUTO run: filter edge effects, and getting onto the first leg
MAX_IMU_GAP_S = 2.0  # A longer gap in IMU data splits a run
OUT_RATE_HZ = 5.0  # Heave is kept at this rate once filtered (waves are below 1 Hz)
WELCH_SEG_S = 256.0  # Spectrum segments for Tp
CALM_HS_M = 0.03  # Below this, report 0 (flat calm, or IMU noise)
ROVER_MODE_AUTO = 10

# GPS + IMU blend for the swell-inclusive figure
BLEND_BAND_HZ = (0.045, 1.0)  # 22 s to 1 s: GPS height keeps the long end trustworthy; below ~0.04 Hz it drifts
BLEND_FC_HZ = 0.15  # Crossover: GPS below, IMU above
BLEND_ORDER = 2  # The IMU branch falls as (f/fc)^4 below fc, outpacing double integration's 1/f^2
BLEND_BAND_ORDER = 4  # Band-pass order for the blend: a 2nd-order edge at 0.045 Hz still took 21% off a 16.7 s swell
BLEND_CALM_HS_M = 0.10  # GPS noise on a stationary boat read 0.06-0.09 m through the blend (log 136)
GPS_LAG_S = 0.2  # GPS height latency behind the IMU when it can't be measured
MAX_GPS_LAG_S = 0.5
MIN_GPS_FIX_SHARE = 0.95  # A receiver needs a 3D fix for this share of a run
COHERENCE_SEG_S = 128.0
COHERENCE_WAVE_HZ = (0.15, 0.4)  # Gate band: both sensors should see the same waves here
COHERENCE_SWELL_HZ = (0.045, 0.08)  # Recorded only, for checking long-period readings against observations
MIN_COHERENCE = 0.7

GPS_EPOCH_UNIX = 315964800  # 1980-01-06T00:00:00Z
GPS_LEAP_SECONDS = 18  # GPS - UTC since 2017

LOG_FIELDS = {
    'IMU': ('TimeUS', 'I', 'AccX', 'AccY', 'AccZ'),
    'ATT': ('TimeUS', 'Roll', 'Pitch'),
    'GPS': ('TimeUS', 'I', 'Status', 'GWk', 'GMS', 'Alt'),
    'GPA': ('TimeUS', 'I', 'VAcc'),
    'MODE': ('TimeUS', 'ModeNum'),
    'MSG': ('Message',),
}


@dataclass
class Estimate:
    """Sea state around one moment. Periods are encounter periods while under way."""
    hs: float  # Significant wave height (m), IMU only: the headline
    tp: float  # Peak period (s)
    tm02: float  # Mean zero-crossing period (s), sqrt(m0/m2): steadier than Tp
    roll_rms: float  # deg
    hs_swell: Optional[float] = None  # Hs including long swell (m), GPS + IMU; None where GPS didn't pass the gate
    tp_swell: Optional[float] = None  # Peak period of that blend (s)


@dataclass
class Run:
    """One continuous stretch of AUTO, heave on a uniform grid (UTC seconds)."""
    t: np.ndarray
    z: np.ndarray
    fs: float
    roll_t: np.ndarray
    roll: np.ndarray
    z_swell: Optional[np.ndarray] = None  # GPS + IMU heave over BLEND_BAND_HZ, on the same grid
    gps: Optional[dict] = None  # How the blend went: method, instance, lag_s, coherence_wave, coherence_swell, reason

    @property
    def start(self) -> float:
        return float(self.t[0])

    @property
    def end(self) -> float:
        return float(self.t[-1])


@dataclass
class LogSeaState:
    status: str  # ok | no_gps | no_imu | not_rover | no_auto | error (unreadable)
    utc_start: Optional[float] = None  # Span of the whole log in UTC (seconds), when it has GPS time
    utc_end: Optional[float] = None
    runs: Tuple[Run, ...] = ()

    @property
    def auto_minutes(self) -> float:
        return sum(r.end - r.start for r in self.runs) / 60.0

    def at(self, t_utc: float) -> Optional[Estimate]:
        """Sea state for the moment t_utc, or None outside AUTO."""
        for run in self.runs:
            if run.start <= t_utc <= run.end:
                return window_stats(run, t_utc)
        return None


def butter_bandpass_gain(f: np.ndarray, fs: float, band=BAND_HZ, order=BUTTER_ORDER) -> np.ndarray:
    """|H(f)| of the digital Butterworth band-pass scipy's butter(order, band, 'band', fs=fs) designs."""
    warp = lambda hz: 2 * fs * np.tan(np.pi * np.asarray(hz) / fs)  # Bilinear-transform frequency warping
    w1, w2 = warp(band[0]), warp(band[1])
    w = warp(np.clip(f, 0, fs / 2 * 0.999999))
    with np.errstate(divide='ignore', invalid='ignore'):
        lp = (w ** 2 - w1 * w2) / ((w2 - w1) * w)  # Band-pass -> low-pass prototype frequency
        gain = 1 / np.sqrt(1 + lp ** (2 * order))
    return np.nan_to_num(gain)


def heave(acc: np.ndarray, fs: float, band=BAND_HZ) -> np.ndarray:
    """Heave (m) from vertical acceleration (m/s^2, gravity removed) on a uniform grid.

    Equivalent to filtfilt -> integrate -> filtfilt -> integrate -> filtfilt: the zero-phase band-pass applied three
    times (|H|^6) and two integrations (-1 / (2 pi f)^2). The record is mirrored at both ends first so the FFT's
    wrap-around doesn't join its end to its start.
    """
    x, pad = _mirrored(acc, fs)
    nfft = 1 << (len(x) - 1).bit_length()
    f = np.fft.rfftfreq(nfft, 1 / fs)
    z = np.fft.irfft(np.fft.rfft(x, nfft) * butter_bandpass_gain(f, fs, band) ** 6 * _integrate2(f), nfft)
    return z[pad:pad + len(acc)]


def blended_heave(acc: np.ndarray, gps_down: np.ndarray, fs: float, fc: float = BLEND_FC_HZ,
                  order: int = BLEND_ORDER, band=BLEND_BAND_HZ) -> np.ndarray:
    """Heave (m, down-positive) from IMU vertical acceleration and GPS height (down-positive), on the same grid.

    A complementary split in the frequency domain: GPS through L = 1 / (1 + (f/fc)^2n), the doubly integrated IMU
    through 1 - L. The two weights sum to 1, so where the sensors agree the signal passes unchanged. The band-pass is
    applied once (|H|^2), over the wider BLEND_BAND_HZ, at BLEND_BAND_ORDER so its low edge keeps 14-20 s swell
    (97% at 16.7 s) while cutting GPS drift below 0.04 Hz.
    """
    a, pad = _mirrored(acc, fs)
    g, _ = _mirrored(gps_down, fs)
    nfft = 1 << (len(a) - 1).bit_length()
    f = np.fft.rfftfreq(nfft, 1 / fs)
    with np.errstate(over='ignore'):
        low = 1.0 / (1.0 + (f / fc) ** (2 * order))
    spec = (low * np.fft.rfft(g, nfft) + (1 - low) * _integrate2(f) * np.fft.rfft(a, nfft)) \
        * butter_bandpass_gain(f, fs, band, BLEND_BAND_ORDER) ** 2
    return np.fft.irfft(spec, nfft)[pad:pad + len(acc)]


def _mirrored(x: np.ndarray, fs: float) -> Tuple[np.ndarray, int]:
    """x with up to 60 s mirrored onto each end (so the FFT's wrap-around doesn't join end to start), mean removed."""
    pad = min(len(x) - 1, int(60 * fs))
    y = np.concatenate([x[pad:0:-1], x, x[-2:-pad - 2:-1]]) if pad > 0 else np.asarray(x, dtype=float)
    return y - y.mean(), pad


def _integrate2(f: np.ndarray) -> np.ndarray:
    """Double integration in the frequency domain, -1 / (2 pi f)^2 (0 at DC)."""
    with np.errstate(divide='ignore'):
        return np.where(f > 0, -1.0 / (2 * np.pi * f) ** 2, 0.0)


def _bandpassed(x: np.ndarray, fs: float, band=BAND_HZ, passes: int = 3) -> np.ndarray:
    """x through the zero-phase band-pass `passes` times, shaped like heave() (for comparing GPS height with it)."""
    y, pad = _mirrored(x, fs)
    nfft = 1 << (len(y) - 1).bit_length()
    f = np.fft.rfftfreq(nfft, 1 / fs)
    return np.fft.irfft(np.fft.rfft(y, nfft) * butter_bandpass_gain(f, fs, band) ** (2 * passes), nfft)[pad:pad + len(x)]


def coherence(x: np.ndarray, y: np.ndarray, fs: float, band: Tuple[float, float],
              seg_s: float = COHERENCE_SEG_S) -> Optional[float]:
    """Mean magnitude-squared coherence of x and y over band (Welch, Hann, 50% overlap). A linear filter on either
    doesn't change it, so IMU heave can be compared with raw GPS height."""
    seg = int(seg_s * fs)
    if seg < 16 or len(x) < 2 * seg:
        return None
    win = np.hanning(seg)
    sxx = syy = sxy = 0
    for s in range(0, len(x) - seg + 1, seg // 2):
        fx = np.fft.rfft((x[s:s + seg] - x[s:s + seg].mean()) * win)
        fy = np.fft.rfft((y[s:s + seg] - y[s:s + seg].mean()) * win)
        sxx, syy, sxy = sxx + np.abs(fx) ** 2, syy + np.abs(fy) ** 2, sxy + fx * np.conj(fy)
    f = np.fft.rfftfreq(seg, 1 / fs)
    sel = (f >= band[0]) & (f <= band[1])
    with np.errstate(divide='ignore', invalid='ignore'):
        msc = np.abs(sxy[sel]) ** 2 / (sxx[sel] * syy[sel])
    msc = msc[np.isfinite(msc)]
    return float(msc.mean()) if len(msc) else None


def _welch(z: np.ndarray, fs: float, band) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """(f, psd) of z within band (Welch, Hann, 50% overlap), or None if too short or flat."""
    seg = min(len(z), int(WELCH_SEG_S * fs))
    if seg < 16:
        return None
    win = np.hanning(seg)
    starts = range(0, len(z) - seg + 1, max(1, seg // 2))
    psd = sum(np.abs(np.fft.rfft((z[s:s + seg] - z[s:s + seg].mean()) * win)) ** 2 for s in starts)
    f = np.fft.rfftfreq(seg, 1 / fs)
    in_band = (f >= band[0]) & (f <= band[1])
    if not in_band.any() or psd[in_band].max() <= 0:
        return None
    return f[in_band], psd[in_band]


def peak_period(z: np.ndarray, fs: float, band=BAND_HZ) -> Optional[float]:
    """Period (s) at the peak of the heave spectrum in the band."""
    spec = _welch(z, fs, band)
    return float(1 / spec[0][np.argmax(spec[1])]) if spec else None


def mean_period(z: np.ndarray, fs: float, band=BAND_HZ) -> Optional[float]:
    """Mean zero-crossing period Tm02 = sqrt(m0 / m2) (s) of the heave spectrum in the band."""
    spec = _welch(z, fs, band)
    if not spec:
        return None
    f, psd = spec
    return float(np.sqrt(psd.sum() / (psd * f ** 2).sum()))


def window_stats(run: Run, t_utc: float) -> Optional[Estimate]:
    lo, hi = max(run.start, t_utc - WINDOW_S / 2), min(run.end, t_utc + WINDOW_S / 2)
    if hi - lo < MIN_WINDOW_S:
        return None
    i0, i1 = np.searchsorted(run.t, [lo, hi])
    z = run.z[i0:i1]
    hs = 4 * float(np.std(z))
    j0, j1 = np.searchsorted(run.roll_t, [lo, hi])
    roll = run.roll[j0:j1]
    est = Estimate(hs=hs if hs >= CALM_HS_M else 0.0, tp=peak_period(z, run.fs) or 0.0,
                   tm02=mean_period(z, run.fs) or 0.0, roll_rms=float(np.std(roll)) if len(roll) > 1 else 0.0)
    if run.z_swell is not None:
        zs = run.z_swell[i0:i1]
        hs_swell = 4 * float(np.std(zs))
        if hs_swell >= BLEND_CALM_HS_M:
            est.hs_swell, est.tp_swell = hs_swell, peak_period(zs, run.fs, BLEND_BAND_HZ) or 0.0
        else:
            est.hs_swell, est.tp_swell = 0.0, 0.0
    return est


def _gps_tracks(gps: Dict[str, list], gpa: Dict[str, list]) -> Dict[int, dict]:
    """Per receiver instance: boot time (s), height (m, up), 3D-fix flag, and median vertical accuracy (m)."""
    if not len(gps.get('Alt', ())):
        return {}
    t = np.asarray(gps['TimeUS'], dtype=float) / 1e6
    inst = np.asarray(gps['I']) if 'I' in gps else np.zeros(len(t))
    tracks = {}
    for i in np.unique(inst):
        m = inst == i
        vacc = None
        if len(gpa.get('VAcc', ())):
            gi = np.asarray(gpa['I']) if 'I' in gpa else np.zeros(len(gpa['VAcc']))
            v = np.asarray(gpa['VAcc'], dtype=float)[gi == i]
            vacc = float(np.median(v)) if len(v) else None
        tracks[int(i)] = {'t': t[m], 'alt': np.asarray(gps['Alt'], dtype=float)[m],
                          'fix': np.asarray(gps['Status'])[m] >= 3, 'vacc': vacc}
    return tracks


def _gps_lag(z_imu: np.ndarray, gps_up: np.ndarray, fs: float) -> Optional[float]:
    """Seconds the GPS height runs behind the IMU heave, from their cross-correlation over 0..MAX_GPS_LAG_S, or None
    if the peak is at the edge of that range (no clear lag)."""
    zg = -_bandpassed(gps_up, fs)  # Same shaping as heave(), down-positive
    lags = np.arange(0, int(MAX_GPS_LAG_S * fs) + 1)
    n = len(z_imu) - lags[-1]
    if n < fs * MIN_WINDOW_S:
        return None
    corr = [float(np.dot(z_imu[:n], zg[k:k + n])) for k in lags]
    best = int(np.argmax(corr))
    return None if best in (0, len(lags) - 1) and len(lags) > 2 else best / fs


def _blend_run(grid: np.ndarray, acc: np.ndarray, z_imu: np.ndarray, fs: float, keep: np.ndarray,
               tracks: Dict[int, dict]) -> Tuple[Optional[np.ndarray], dict]:
    """GPS + IMU heave for one run (on grid), and how it went. Picks the receiver whose height best tracks the IMU
    heave, measures its lag, and blends only if the coherence gate passes."""
    t0, t1 = grid[0], grid[-1]
    step = max(1, int(round(fs / OUT_RATE_HZ)))
    candidates = []
    for inst, trk in tracks.items():
        m = (trk['t'] >= t0 - 1) & (trk['t'] <= t1 + 1)
        tt = trk['t'][m]
        if len(tt) < 2 or tt[0] > t0 + MAX_IMU_GAP_S or tt[-1] < t1 - MAX_IMU_GAP_S:
            continue
        if trk['fix'][m].mean() < MIN_GPS_FIX_SHARE or np.diff(tt).max() > MAX_IMU_GAP_S:
            continue
        ok = trk['fix'][m]
        up = np.interp(grid + GPS_LAG_S, tt[ok], trk['alt'][m][ok])
        coh = coherence(z_imu[keep][::step], up[keep][::step], fs / step, COHERENCE_WAVE_HZ)
        if coh is not None:
            candidates.append((coh, -(trk['vacc'] if trk['vacc'] is not None else 99.0), inst, tt[ok], trk['alt'][m][ok]))
    if not candidates:
        return None, {'method': 'imu', 'reason': 'no receiver with a steady 3D fix'}
    coh, _, inst, tt, alt = max(candidates, key=lambda c: (round(c[0], 2), c[1]))
    lag = _gps_lag(z_imu[keep], np.interp(grid, tt, alt)[keep], fs)
    up = np.interp(grid + (GPS_LAG_S if lag is None else lag), tt, alt)
    info = {'instance': inst, 'lag_s': round(GPS_LAG_S if lag is None else lag, 3), 'lag_measured': lag is not None,
            'coherence_wave': round(coh, 3),
            'coherence_swell': _round(coherence(z_imu[keep][::step], up[keep][::step], fs / step, COHERENCE_SWELL_HZ))}
    if coh < MIN_COHERENCE:
        return None, {'method': 'imu', 'reason': f'coherence {coh:.2f} < {MIN_COHERENCE}', **info}
    return blended_heave(acc, -up, fs), {'method': 'blend', **info}


def _round(x: Optional[float], nd: int = 3) -> Optional[float]:
    return None if x is None else round(x, nd)


def gps_utc_offset(gps: Dict[str, list]) -> Optional[float]:
    """UTC minus boot time (s): GPS week/ms against the log's TimeUS, median over 3D fixes."""
    if not len(gps.get('TimeUS', ())):
        return None
    t = np.asarray(gps['TimeUS'], dtype=float) / 1e6
    week = np.asarray(gps['GWk'], dtype=float)
    ms = np.asarray(gps['GMS'], dtype=float)
    ok = (np.asarray(gps['Status']) >= 3) & (week > 0)
    if 'I' in gps:
        ok &= np.asarray(gps['I']) == 0
    if ok.sum() < 10:
        return None
    utc = GPS_EPOCH_UNIX + week[ok] * 604800 + ms[ok] / 1000 - GPS_LEAP_SECONDS
    return float(np.median(utc - t[ok]))


def auto_spans(modes: Dict[str, list], t_end: float) -> List[Tuple[float, float]]:
    """(start, end) boot-time seconds of each stretch in AUTO."""
    spans, start = [], None
    for t_us, mode in zip(modes.get('TimeUS', []), modes.get('ModeNum', [])):
        t = t_us / 1e6
        if mode == ROVER_MODE_AUTO and start is None:
            start = t
        elif mode != ROVER_MODE_AUTO and start is not None:
            spans.append((start, t))
            start = None
    if start is not None:
        spans.append((start, t_end))
    return spans


def analyse(log: Dict[str, Dict[str, list]], band=BAND_HZ) -> LogSeaState:
    """Sea state for every AUTO stretch of an ArduRover log read with dataflash.read_messages(path, LOG_FIELDS)."""
    firmware = next((m for m in log['MSG'].get('Message', []) if m.startswith('Ardu')), '')
    if firmware and not firmware.startswith('ArduRover'):
        return LogSeaState('not_rover')
    offset = gps_utc_offset(log['GPS'])
    if offset is None:
        return LogSeaState('no_gps')
    imu = log['IMU']
    if len(imu.get('TimeUS', [])) < 100:
        return LogSeaState('no_imu')
    att = log['ATT']
    if len(att.get('TimeUS', [])) < 2:
        return LogSeaState('no_imu')
    t = np.asarray(imu['TimeUS'], dtype=float) / 1e6
    ax, ay, az = (np.asarray(imu[k], dtype=float) for k in ('AccX', 'AccY', 'AccZ'))
    if 'I' in imu:
        primary = np.asarray(imu['I']) == 0
        t, ax, ay, az = t[primary], ax[primary], ay[primary], az[primary]
    roll_t = np.asarray(att['TimeUS'], dtype=float) / 1e6
    roll = np.asarray(att['Roll'], dtype=float)
    phi = np.radians(np.interp(t, roll_t, roll))
    theta = np.radians(np.interp(t, roll_t, np.asarray(att['Pitch'], dtype=float)))
    # Earth-frame down component of specific force (FRD body axes), + g so a boat at rest reads 0
    acc = -np.sin(theta) * ax + np.sin(phi) * np.cos(theta) * ay + np.cos(phi) * np.cos(theta) * az + G
    result = LogSeaState('no_auto', utc_start=float(t[0] + offset), utc_end=float(t[-1] + offset))
    tracks = _gps_tracks(log['GPS'], log.get('GPA', {}))

    runs = []
    for a, b in auto_spans(log['MODE'], float(t[-1])):
        sel = np.flatnonzero((t >= a) & (t <= b))
        if len(sel) < 2:
            continue
        # Split at gaps in the IMU data
        breaks = np.flatnonzero(np.diff(t[sel]) > MAX_IMU_GAP_S) + 1
        for piece in np.split(sel, breaks):
            ts, accs = t[piece], acc[piece]
            if ts[-1] - ts[0] < MIN_WINDOW_S + 2 * TRIM_S:
                continue
            fs = 1 / float(np.median(np.diff(ts)))
            grid = np.arange(ts[0], ts[-1], 1 / fs)
            acc_g = np.interp(grid, ts, accs)
            z = heave(acc_g, fs, band)
            step = max(1, int(round(fs / OUT_RATE_HZ)))
            trimmed = (grid >= ts[0] + TRIM_S) & (grid <= ts[-1] - TRIM_S)
            keep = trimmed & (np.arange(len(grid)) % step == 0)
            z_swell, gps_info = _blend_run(grid, acc_g, z, fs, trimmed, tracks)
            rsel = (roll_t >= ts[0] + TRIM_S) & (roll_t <= ts[-1] - TRIM_S)
            runs.append(Run(grid[keep] + offset, z[keep], fs / step, roll_t[rsel] + offset, roll[rsel],
                            z_swell=None if z_swell is None else z_swell[keep], gps=gps_info))
    if runs:
        result.status = 'ok'
        result.runs = tuple(runs)
    return result


def analyse_file(path: Path, band=BAND_HZ) -> LogSeaState:
    return analyse(dataflash.read_messages(path, LOG_FIELDS), band)
