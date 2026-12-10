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

GPS_EPOCH_UNIX = 315964800  # 1980-01-06T00:00:00Z
GPS_LEAP_SECONDS = 18  # GPS - UTC since 2017

LOG_FIELDS = {
    'IMU': ('TimeUS', 'I', 'AccX', 'AccY', 'AccZ'),
    'ATT': ('TimeUS', 'Roll', 'Pitch'),
    'GPS': ('TimeUS', 'I', 'Status', 'GWk', 'GMS'),
    'MODE': ('TimeUS', 'ModeNum'),
    'MSG': ('Message',),
}


@dataclass
class Run:
    """One continuous stretch of AUTO, heave on a uniform grid (UTC seconds)."""
    t: np.ndarray
    z: np.ndarray
    fs: float
    roll_t: np.ndarray
    roll: np.ndarray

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

    def at(self, t_utc: float) -> Optional[Tuple[float, float, float]]:
        """(Hs m, Tp s, roll rms deg) for the moment t_utc, or None outside AUTO."""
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
    n = len(acc)
    pad = min(n - 1, int(60 * fs))
    x = np.concatenate([acc[pad:0:-1], acc, acc[-2:-pad - 2:-1]]) if pad > 0 else acc
    x = x - x.mean()
    nfft = 1 << (len(x) - 1).bit_length()
    f = np.fft.rfftfreq(nfft, 1 / fs)
    with np.errstate(divide='ignore'):
        integrate2 = np.where(f > 0, -1.0 / (2 * np.pi * f) ** 2, 0.0)
    z = np.fft.irfft(np.fft.rfft(x, nfft) * butter_bandpass_gain(f, fs, band) ** 6 * integrate2, nfft)
    return z[pad:pad + n]


def peak_period(z: np.ndarray, fs: float, band=BAND_HZ) -> Optional[float]:
    """Period (s) at the peak of the heave spectrum in the wave band (Welch, Hann, 50% overlap)."""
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
    return float(1 / f[in_band][np.argmax(psd[in_band])])


def window_stats(run: Run, t_utc: float) -> Optional[Tuple[float, float, float]]:
    lo, hi = max(run.start, t_utc - WINDOW_S / 2), min(run.end, t_utc + WINDOW_S / 2)
    if hi - lo < MIN_WINDOW_S:
        return None
    i0, i1 = np.searchsorted(run.t, [lo, hi])
    z = run.z[i0:i1]
    hs = 4 * float(np.std(z))
    tp = peak_period(z, run.fs)
    j0, j1 = np.searchsorted(run.roll_t, [lo, hi])
    roll = run.roll[j0:j1]
    roll_rms = float(np.std(roll)) if len(roll) > 1 else 0.0
    if hs < CALM_HS_M:
        hs = 0.0
    return hs, (tp or 0.0), roll_rms


def gps_utc_offset(gps: Dict[str, list]) -> Optional[float]:
    """UTC minus boot time (s): GPS week/ms against the log's TimeUS, median over 3D fixes."""
    if not gps.get('TimeUS'):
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
            z = heave(np.interp(grid, ts, accs), fs, band)
            step = max(1, int(round(fs / OUT_RATE_HZ)))
            keep = (grid >= ts[0] + TRIM_S) & (grid <= ts[-1] - TRIM_S)
            keep[np.arange(len(keep)) % step != 0] = False
            rsel = (roll_t >= ts[0] + TRIM_S) & (roll_t <= ts[-1] - TRIM_S)
            runs.append(Run(grid[keep] + offset, z[keep], fs / step, roll_t[rsel] + offset, roll[rsel]))
    if runs:
        result.status = 'ok'
        result.runs = tuple(runs)
    return result


def analyse_file(path: Path, band=BAND_HZ) -> LogSeaState:
    return analyse(dataflash.read_messages(path, LOG_FIELDS), band)
