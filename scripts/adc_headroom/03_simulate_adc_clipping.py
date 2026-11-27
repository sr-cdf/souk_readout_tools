#!/usr/bin/env python
"""How hard can the ADC be driven?  Simulated clipping noise on every tone.

The RX level is set so the ADC snapshot peak stays a few dB under full scale.
A comb of a few hundred tones is close to Gaussian at the ADC, so that peak is
a rare excursion and the RMS sits ~13 dB below it.  Newman phases flatten only
an exactly evenly spaced comb: a tone d off the grid drifts 2 pi d t against
its neighbours, so fabrication scatter dephases them within ~1/(2 pi rms d) --
microseconds for a real array -- and the waveform then samples random phases
for good.  Measured on 6a: snapshot peak/RMS 4.32-5.00, the random-phase value.  Driving harder lowers the
ADC's own floor relative to every carrier by 1 dB per dB, but starts clipping
the tails.  This script finds where that trade balances, per tone, through to
the accumulator output -- the ADC's noise-power-ratio (NPR) loading curve for
this comb.

Chain simulated, all at the real 4915.2 MSPS ADC rate:

    comb (N_TONES at irregular frequencies, Newman phases)
      + analog noise that rides the RX gain     (sets epsilon, see below)
      + ADC-fixed noise at ADC_FLOOR_DBFS_HZ    (measured, not datasheet)
      -> 14-bit ADC: round, saturate at full scale   <- the only nonlinearity
      -> one 600 kHz channel per tone, tone at DC
      -> accumulator: sum of ACC_LEN channel samples

The waveform is exactly periodic over N_PERIOD samples (every tone on an FFT
bin), so the spectrum has no leakage and every clipping product lands on a bin:
the floor between the tones *is* the distortion, read straight off.  Each level
is run three ways:

    clip      comb alone -- pure clipping (+ quantisation) distortion
    full      comb + both noises -- what the readout sees
    aligned   'full' with every tone snapped to a multiple of the accumulation
              rate (ALIGN_TO_FS in scripts/quantisation).  Every product of a
              static comb is then a multiple of that rate and the accumulator
              nulls it, so whatever clipping floor survives here is genuinely
              random; the rest of 'full' is deterministic intermodulation that
              only looks like noise because the tones are incommensurate.

Measured inputs (change them if the chain changes):

    ADC_FLOOR_DBFS_HZ  -152.3 dBFS/Hz: the part of the off-resonance floor
                       fixed at the ADC (ADC + anything after the attenuator),
                       from fitting n/c = A + B*fill**-1 per tone on the
                       2026-08-11 attenuation ladders (DSA 0, pfb_fftshift 63);
                       two ladders 9 dB apart agree, 16-84% spread +-0.4 dB.
    EPSILON_REF        0.055 = that floor's share of the off-resonance noise at
                       SIGMA_REF (the hottest step of the same ladder).
    SIGMA_OPERATING    0.098 FS: the reference every gain is quoted against,
                       labelled "operating point" in the plots.  The ADC RMS of
                       the 2026-10 SAT cooldown 4 streams (timed_pulse_5b/6a_run3,
                       snapshot peaks 0.41-0.49 FS), using a 380-tone comb's
                       25-snapshot peak of ~4.6 sigma (4.55 measured on 6a).

Not modelled -- the hardware ladder has to find these, and any one of them can
set the real limit before clipping noise does:

  * the RFDC over-voltage trip.  It latches and holds the DSA at 15 dB until
    the flag is cleared (memory: adc-overvoltage-hidden-dsa).  The input is
    Gaussian, so a level that clips ~1e-4 of samples also reaches a few dB
    above full scale every second or so.
  * per-channel digital overflow after the ADC: the 2026-08-09 08:52 ladder
    (pfb_fftshift 3) wrapped every tone above ~2**18 counts per sample, and
    that, not the ADC, is what wrecked its hot steps.
  * analog compression in the RX amplifier, soft compression of the ADC front
    end near full scale, and the ADC's own intermodulation (INL, interleaving).

    PYTHONPATH=src .venv/bin/python scripts/adc_headroom/03_simulate_adc_clipping.py \\
        --outdir adc_clipping_sim

Takes ~6 minutes and ~5 GB of RAM at the default N_PERIOD.  Writes
``clipping_sim.npz`` and four PNGs into the output directory.
"""
import argparse
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import scipy.fft as sfft
from scipy.special import erfc

FS_ADC = 4915.2e6          # real ADC sample rate (the DDC to 2457.6 MSPS complex
                           # follows; it does not change any density)
CHANNEL_RATE = 600e3       # PFB channel output rate (300 kHz bins, 2x oversampled)
ACC_LEN = 256              # 2344 Hz; the SAT streams use 240 (2500 Hz)
N_PERIOD = 2**26           # simulated period: 13.7 ms, 73 Hz bins, 32 accumulations
ADC_BITS = 14

N_TONES = 380
BAND_HZ = (0.48e9, 1.70e9)
TONE_SPREAD_DB = 0.0       # rms of a random per-tone level spread; 0 = flat comb

ADC_FLOOR_DBFS_HZ = -152.3
EPSILON_REF, SIGMA_REF = 0.055, 0.184
SIGMA_OPERATING = 0.098

SNAPSHOT_SAMPLES = 8192    # one 4096-sample complex snapshot = 8192 real samples
SNAPSHOT_COUNT = 25        # check_input_saturation's default iterations
SATURATION_THRESHOLD = 0.9 # the saturation detector's trip level

LEVELS_DBFS = np.arange(-20.0, -4.9, 0.5)   # RMS of the ADC input, re a full-scale sine
FLOOR_HALF_WIDTH_HZ = 150e3                 # floor measured within this of each tone
SPECTRUM_LEVELS_DBFS = (-17.0, -12.0, -10.0, -9.0, -8.0, -7.0)   # for the spectra figure
EPSILON_EXAMPLES = (0.03, 0.10, None, 0.50)  # epsilon at SIGMA_OPERATING; None = from EPSILON_REF
SEED = 1
WORKERS = 8

DF = FS_ADC / N_PERIOD
CHAN_BINS = int(round(CHANNEL_RATE / DF))   # one channel = 8192 bins
ACC_BINS = CHAN_BINS // ACC_LEN             # accumulation rate in bins
ACC_RATE = CHANNEL_RATE / ACC_LEN
N_ACC = N_PERIOD * ACC_RATE / FS_ADC        # accumulations per period

# Chart colours (categorical slots in fixed order, sequential blue ramp).
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
C1, C2, C3, C4 = '#2a78d6', '#eb6834', '#1baf7a', '#eda100'
BLUES = ['#b7d3f6', '#86b6ef', '#5598e7', '#2a78d6', '#1c5cab', '#104281', '#0d366b']


def rms_dbfs(sigma):
    """RMS of the real ADC input as a power relative to a full-scale sine."""
    return 20 * np.log10(np.asarray(sigma) * np.sqrt(2))


def sigma_of(level_dbfs):
    return 10**(np.asarray(level_dbfs) / 20) / np.sqrt(2)


def db_mean(db, axis=None):
    """Mean in linear power, back in dB: a median of log-chi2 estimates is biased."""
    return 10 * np.log10(np.mean(10**(np.asarray(db) / 10), axis=axis))


def white_variance(dbfs_hz):
    """Per-sample variance of white noise at a one-sided density in dBFS/Hz.

    dBFS/Hz is relative to a full-scale sine's power (1/2 in FS units), the same
    reference as the measured ADC floor.
    """
    return 10**(dbfs_hz / 10) * 0.5 * FS_ADC / 2


def adc_enob(dbfs_hz):
    """ENOB equivalent to a white floor at dbfs_hz over the whole 0..FS/2 band.

    SNR of a full-scale sine = -dbfs_hz - 10 log10(FS/2); ENOB = (SNR - 1.76) / 6.02.
    """
    snr = -dbfs_hz - 10 * np.log10(FS_ADC / 2)
    return (snr - 1.76) / 6.02, snr


def analog_floor_dbfs_hz(sigma):
    """Analog floor at the ADC: EPSILON_REF of the total at SIGMA_REF, riding the RX gain."""
    return ADC_FLOOR_DBFS_HZ + 10 * np.log10((1 - EPSILON_REF) / EPSILON_REF
                                             * (np.asarray(sigma) / SIGMA_REF)**2)


def density_dbfs_hz(bin_power):
    """Mean rfft bin power of a real signal -> one-sided density in dBFS/Hz."""
    return 10 * np.log10(4 * np.asarray(bin_power) / (N_PERIOD * FS_ADC))


def gaussian_clip_floor(sigma):
    """Clipping distortion of a Gaussian input at +-1, as a white density (dBFS/Hz).

    Bussgang: clip(x) = alpha*x + d with d uncorrelated with x, alpha = P(|x|<1).
    Writing clip(x) = x + e, E[d^2] = E[e^2] - (1 - alpha)^2 sigma^2, with
    E[e^2] = 2 sigma^2 [(1 + g^2) Q(g) - g phi(g)] and g = 1/sigma.  Returns the
    density assuming d spreads evenly over 0..FS/2, and alpha.
    """
    sigma = np.asarray(sigma, float)
    g = 1 / sigma
    q = erfc(g / np.sqrt(2)) / 2
    phi = np.exp(-g**2 / 2) / np.sqrt(2 * np.pi)
    d = 2 * sigma**2 * ((1 + g**2) * q - g * phi) - (2 * q * sigma)**2
    return 10 * np.log10(np.maximum(d, 1e-300) / (FS_ADC / 2) / 0.5), 1 - 2 * q


def make_comb(rng):
    """Unit-RMS comb on FFT bins, irregular and accumulation-rate-aligned copies."""
    lo, hi = (int(f / DF) for f in BAND_HZ)
    while True:
        bins = np.sort(rng.choice(np.arange(lo, hi), N_TONES, replace=False))
        aligned = np.round(bins / ACC_BINS).astype(int) * ACC_BINS
        if len(np.unique(aligned)) == N_TONES and np.all(np.diff(bins) > 3):
            break
    amps = 10**(rng.normal(0, TONE_SPREAD_DB, N_TONES) / 20)
    amps *= np.sqrt(2 / np.sum(amps**2))                  # sum a^2/2 = 1
    phases = np.pi * np.arange(N_TONES)**2 / N_TONES      # generate_newman_phases
    waves = []
    for b in (bins, aligned):
        spec = np.zeros(N_PERIOD // 2 + 1, complex)
        spec[b] = amps * N_PERIOD / 2 * np.exp(1j * phases)
        waves.append(sfft.irfft(spec, n=N_PERIOD, workers=WORKERS))
    return waves, (bins, aligned), amps


def adc(x):
    """14-bit ADC, in place: round to the nearest code, saturate at full scale."""
    q = 2.0**(ADC_BITS - 1)
    x *= q
    np.rint(x, out=x)
    np.clip(x, -q, q - 1, out=x)
    x /= q
    return x


def tone_floors(spec, bins, is_tone):
    """Carrier bin power and mean floor bin power around each tone."""
    w = int(FLOOR_HALF_WIDTH_HZ / DF)
    off = np.r_[np.arange(-w, -2), np.arange(3, w + 1)]
    idx = bins[:, None] + off
    p = np.abs(spec[idx])**2
    p[is_tone[idx]] = np.nan
    return np.abs(spec[bins])**2, np.nanmean(p, axis=1)


def tone_spectrum(spec, b, block=256):
    """dBc/Hz around one tone out to +-300 kHz, averaged over `block` bins."""
    off = np.arange(-CHAN_BINS // 2, CHAN_BINS // 2)
    p = np.abs(spec[b + off])**2 / np.abs(spec[b])**2 / DF
    p[np.abs(off) <= 2] = np.nan
    p = np.nanmean(p.reshape(-1, block), axis=1)
    return off.reshape(-1, block).mean(axis=1) * DF, 10 * np.log10(p)


def accumulate(spec, bins, is_tone):
    """Accumulator output per tone: its 600 kHz channel (tone at DC), summed ACC_LEN at a time.

    A neighbouring tone inside the channel is blanked: it leaks into the
    accumulator as crosstalk, which is real but is not what is measured here.
    """
    off = np.arange(-CHAN_BINS // 2, CHAN_BINS // 2)
    idx = bins[:, None] + off
    chan = spec[idx]
    chan[is_tone[idx] & (off != 0)] = 0
    chan = sfft.ifft(sfft.ifftshift(chan, axes=1), axis=1, workers=WORKERS)
    return chan.reshape(len(bins), -1, ACC_LEN).sum(axis=2)


def accumulator_stats(acc):
    """n/c (dBc/Hz), excess kurtosis and amplitude/phase split of the accumulated residual.

    The residual is rotated onto each tone's carrier, so its real part is the
    amplitude (dissipation-like) direction and its imaginary part the phase
    (frequency-like) direction.
    """
    c = acc.mean(axis=1)
    r = (acc - c[:, None]) * np.exp(-1j * np.angle(c))[:, None]
    n = acc.shape[1]
    var = np.mean(np.abs(r)**2, axis=1) * n / (n - 1)
    nc = 10 * np.log10(var / np.abs(c)**2 / ACC_RATE)
    u = r / np.abs(c)[:, None]          # pooled over tones: per-tone variances from 32
    u = np.r_[u.real.ravel(), u.imag.ravel()]   # samples would bias the kurtosis low
    kurt = np.mean(u**4) / np.mean(u**2)**2 - 3
    amp_phase_db = 10 * np.log10(np.mean(r.real.var(axis=1)) / np.mean(r.imag.var(axis=1)))
    return nc, kurt, amp_phase_db


def snapshot_peak_per_sigma(x, rng, n_windows=2000, n_boot=2000):
    """Median of check_input_saturation's peak (max over SNAPSHOT_COUNT snapshots), unit-RMS comb."""
    starts = rng.integers(0, N_PERIOD - SNAPSHOT_SAMPLES, n_windows)
    win_max = np.array([np.abs(x[s:s + SNAPSHOT_SAMPLES]).max() for s in starts])
    return float(np.median(rng.choice(win_max, (n_boot, SNAPSHOT_COUNT)).max(axis=1)))


def run_level(sigma, comb, noises, bins, is_tone, buf, tmp, noise='all', keep_spectrum=None):
    """One ADC conversion at RMS level sigma; returns everything measured from it.

    noise: 'all' (analog + ADC-fixed), 'adc' (ADC-fixed only, as if epsilon
    were 1) or 'none' (the comb alone, so the floor is pure distortion).
    """
    g_an, g_adc = noises
    np.multiply(comb, sigma, out=buf)
    if noise == 'all':
        buf += np.multiply(g_an, np.sqrt(white_variance(analog_floor_dbfs_hz(sigma))), out=tmp)
    if noise in ('all', 'adc'):
        buf += np.multiply(g_adc, np.sqrt(white_variance(ADC_FLOOR_DBFS_HZ)), out=tmp)
    np.abs(buf, out=tmp)
    clipped = tmp >= 1 - 2.0**-ADC_BITS
    out = {'clip_fraction': clipped.mean(),
           'events_per_acc': (np.count_nonzero(clipped[1:] & ~clipped[:-1]) + clipped[0]) / N_ACC}
    spec = sfft.rfft(adc(buf), workers=WORKERS)
    car, floor = tone_floors(spec, bins, is_tone)
    out['floor_dbfs_hz'] = density_dbfs_hz(floor)
    out['nc_dbc_hz'] = 10 * np.log10(floor / car / DF)
    out['acc_nc'], out['kurtosis'], out['amp_phase_db'] = accumulator_stats(accumulate(spec, bins, is_tone))
    if keep_spectrum is not None:
        out['spectra'] = [tone_spectrum(spec, b) for b in keep_spectrum]
    return out


def simulate(outdir):
    rng = np.random.default_rng(SEED)
    t0 = time.time()
    (x_irr, x_aln), (bins, bins_aln), amps = make_comb(rng)
    freqs = bins * DF
    is_tone = np.zeros(N_PERIOD // 2 + 1, bool)
    is_tone[bins] = True
    is_tone_aln = np.zeros_like(is_tone)
    is_tone_aln[bins_aln] = True
    noises = (rng.standard_normal(N_PERIOD), rng.standard_normal(N_PERIOD))
    buf, tmp = np.empty(N_PERIOD), np.empty(N_PERIOD)
    peak_per_sigma = snapshot_peak_per_sigma(x_irr, rng)
    period_peak = float(np.abs(x_irr).max() / x_irr.std())     # over the whole simulated period
    show = bins[np.searchsorted(freqs, np.quantile(freqs, [0.1, 0.5, 0.9]))]
    print(f'{N_TONES} tones {BAND_HZ[0]/1e9:.2f}-{BAND_HZ[1]/1e9:.2f} GHz, period {N_PERIOD} '
          f'({N_PERIOD/FS_ADC*1e3:.1f} ms, {DF:.1f} Hz bins), {N_ACC:.0f} accumulations of '
          f'{ACC_LEN}; comb kurtosis {np.mean(x_irr**4):.4f}, snapshot peak {peak_per_sigma:.2f} sigma, '
          f'period peak {period_peak:.2f} sigma '
          f'({time.time()-t0:.0f} s)')

    rows = []
    for level in LEVELS_DBFS:
        sigma = float(sigma_of(level))
        clip = run_level(sigma, x_irr, noises, bins, is_tone, buf, tmp, 'none')
        full = run_level(sigma, x_irr, noises, bins, is_tone, buf, tmp, 'all')
        aln = run_level(sigma, x_aln, noises, bins_aln, is_tone_aln, buf, tmp, 'all')
        if np.any(np.isclose(level, SPECTRUM_LEVELS_DBFS)):
            full['spectra'] = run_level(sigma, x_irr, noises, bins, is_tone, buf, tmp, 'adc',
                                        keep_spectrum=show)['spectra']
        rows.append((level, sigma, clip, full, aln))
        print(f'{level:6.1f} dBFS rms  sigma {sigma:.3f}  clipped {full["clip_fraction"]:.1e}'
              f'  events/acc {full["events_per_acc"]:8.1f}  clip floor {np.median(clip["floor_dbfs_hz"]):7.1f} dBFS/Hz'
              f'  full n/c {db_mean(full["nc_dbc_hz"]):6.1f} (acc {db_mean(full["acc_nc"]):6.1f},'
              f' aligned {db_mean(aln["acc_nc"]):6.1f}) dBc/Hz  ({time.time()-t0:.0f} s)')

    res = {
        'levels_dbfs': LEVELS_DBFS, 'sigma': np.array([r[1] for r in rows]),
        'freqs_hz': freqs, 'amps': amps, 'snapshot_peak_per_sigma': peak_per_sigma,
        'period_peak_per_sigma': period_peak,
        'clip_fraction': np.array([r[3]['clip_fraction'] for r in rows]),
        'events_per_acc': np.array([r[3]['events_per_acc'] for r in rows]),
        'clip_floor_dbfs_hz': np.array([r[2]['floor_dbfs_hz'] for r in rows]),
        'full_floor_dbfs_hz': np.array([r[3]['floor_dbfs_hz'] for r in rows]),
        'full_nc_dbc_hz': np.array([r[3]['nc_dbc_hz'] for r in rows]),
        'full_acc_nc_dbc_hz': np.array([r[3]['acc_nc'] for r in rows]),
        'aligned_acc_nc_dbc_hz': np.array([r[4]['acc_nc'] for r in rows]),
        'clip_kurtosis': np.array([r[2]['kurtosis'] for r in rows]),
        'clip_amp_phase_db': np.array([r[2]['amp_phase_db'] for r in rows]),
        'spectrum_freqs_hz': freqs[np.searchsorted(bins, show)],
    }
    with_spectra = [r for r in rows if 'spectra' in r[3]]
    res['spectra_levels_dbfs'] = np.array([r[0] for r in with_spectra])
    res['spectra_offset_hz'] = with_spectra[0][3]['spectra'][0][0]
    res['spectra_dbc_hz'] = np.array([[s[1] for s in r[3]['spectra']] for r in with_spectra])
    np.savez(outdir / 'clipping_sim.npz', **res)
    return res


def adc_referred_db(sigma, clip_floor_dbfs_hz=None):
    """ADC-fixed + clipping floor over the carrier, in dB relative to SIGMA_OPERATING.

    The analog floor rides the RX gain, so in dBc/Hz it does not move with the
    ADC level; only the ADC-fixed floor and the clipping floor do, both fixed in
    dBFS/Hz and divided by a carrier that grows as sigma**2.  So the optimum
    sigma is the same for every epsilon -- epsilon only sets how much it is
    worth.  Uses the Gaussian-input theory unless a simulated floor is passed.
    """
    sigma = np.asarray(sigma, float)
    if clip_floor_dbfs_hz is None:
        clip_floor_dbfs_hz = gaussian_clip_floor(sigma)[0]
    adc_lin = 10**(ADC_FLOOR_DBFS_HZ / 10)
    ref = (adc_lin + 10**(gaussian_clip_floor(SIGMA_OPERATING)[0] / 10)) / SIGMA_OPERATING**2
    return 10 * np.log10((adc_lin + 10**(np.asarray(clip_floor_dbfs_hz) / 10)) / sigma**2 / ref)


def balance(res):
    """ADC-referred floor against level, simulated and theory, and its minimum."""
    sigma = res['sigma']
    referred = adc_referred_db(sigma, np.median(res['clip_floor_dbfs_hz'], axis=1))
    fine = np.linspace(sigma.min(), sigma.max(), 4000)
    fine_referred = adc_referred_db(fine)
    j = int(np.argmin(fine_referred))
    return {
        'referred_db': referred,
        'sigma_opt_sim': sigma[int(np.argmin(referred))], 'sigma_opt_theory': fine[j],
        'gain_db_theory': -fine_referred[j],
        'fine_sigma': fine, 'fine_referred_db': fine_referred,
    }


def epsilon_operating(eps_ref=EPSILON_REF):
    """The ADC-fixed share at SIGMA_OPERATING implied by eps_ref at SIGMA_REF."""
    b = eps_ref * (SIGMA_REF / SIGMA_OPERATING)**2
    return b / (1 - eps_ref + b)


def total_change_db(referred_db, eps):
    """Change in total off-resonance n/c for an ADC-fixed share eps at SIGMA_OPERATING."""
    return 10 * np.log10(1 - eps + eps * 10**(np.asarray(referred_db) / 10))


def _style(ax):
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(INK2)
    ax.tick_params(colors=INK2, labelcolor=INK)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def _operating_note(fig):
    """Say what the operating point is, at the foot of a figure that marks it."""
    fig.text(0.01, 0.005, f'operating point: sigma {SIGMA_OPERATING} FS ({rms_dbfs(SIGMA_OPERATING):.1f} dBFS rms), '
             'the ADC level of the 2026-10 SAT streams (snapshot peak 0.41-0.49 FS / 4.6)',
             fontsize=8, color=INK2, va='bottom')


def _markers(ax, res, bal, label=True):
    """Vertical guides: the operating point, the saturation detector's trip, the optimum."""
    trip = rms_dbfs(SATURATION_THRESHOLD / res['snapshot_peak_per_sigma'])
    for x, ls, text in ((rms_dbfs(SIGMA_OPERATING), ':', 'operating point'),
                        (trip, '-.', f'snapshot peak {SATURATION_THRESHOLD} FS'),
                        (rms_dbfs(bal['sigma_opt_theory']), '--', 'optimum')):
        ax.axvline(x, color=INK2, ls=ls, lw=1)
        if label:
            ax.text(x, 1.0, ' ' + text, transform=ax.get_xaxis_transform(), rotation=90,
                    va='top', ha='right', color=INK2, fontsize=8)


def plot(res, bal, outdir):
    lv = res['levels_dbfs']
    th, _ = gaussian_clip_floor(res['sigma'])
    clip_med = np.median(res['clip_floor_dbfs_hz'], axis=1)
    adc_lin = 10**(ADC_FLOOR_DBFS_HZ / 10)

    # 1. The ADC-referred floor: what sets the optimum.  Top panel: the comb's
    # RMS and peaks against full scale -- the crest factor is the gap.
    fig, (p, a, b) = plt.subplots(3, 1, figsize=(8, 10.5), sharex=True,
                                  gridspec_kw={'height_ratios': [2, 3, 2]})
    snap, per = res['snapshot_peak_per_sigma'], res['period_peak_per_sigma']
    p.semilogy(lv, res['sigma'], color=INK2, lw=2, label='RMS')
    p.semilogy(lv, snap * res['sigma'], color=C1, lw=2,
               label=f'peak over one 25-snapshot check: {snap:.2f} x RMS ({20*np.log10(snap):.1f} dB)')
    p.semilogy(lv, per * res['sigma'], color=C1, lw=2, ls='--',
               label=f'peak over the whole {N_PERIOD/FS_ADC*1e3:.1f} ms waveform: {per:.2f} x RMS '
                     f'({20*np.log10(per):.1f} dB)')
    p.axhline(1, color=C2, lw=2, label='ADC full scale: clips above')
    p.set_ylim(0.015, 3)                     # room under the RMS line for the legend
    p.set_yticks([0.02, 0.05, 0.1, 0.2, 0.5, 1, 2], ['0.02', '0.05', '0.1', '0.2', '0.5', '1', '2'])
    p.set_ylabel('amplitude (fraction of FS)')
    p.legend(loc='lower right', fontsize=8, facecolor='white', edgecolor='none', framealpha=0.95)
    _markers(p, res, bal, label=False)
    p.set_title(f'{N_TONES}-tone comb at the ADC: crest factor, and the clipping floor it sets',
                loc='left', color=INK)
    a.fill_between(lv, res['clip_floor_dbfs_hz'].min(axis=1), res['clip_floor_dbfs_hz'].max(axis=1),
                   color=C1, alpha=0.18, lw=0)
    a.plot(lv, clip_med, color=C1, lw=2, label='clipping (+14-bit rounding), simulated; band = spread over tones')
    a.plot(lv, th, color=INK2, lw=1, ls='--', label='clipping, Gaussian-input theory')
    enob, snr = adc_enob(ADC_FLOOR_DBFS_HZ)
    a.axhline(ADC_FLOOR_DBFS_HZ, color=C2, lw=2,
              label=f'ADC-fixed floor, measured ({ADC_FLOOR_DBFS_HZ} dBFS/Hz = {enob:.1f} ENOB '
                    f'over {FS_ADC/2e9:.2f} GHz)')
    a.plot(lv, 10 * np.log10(adc_lin + 10**(clip_med / 10)), color=C3, lw=2, label='ADC-fixed + clipping')
    a.set_ylim(-180, -120)
    a.set_ylabel('density at the ADC (dBFS/Hz)')
    a.legend(loc='lower right', fontsize=8, facecolor='white', edgecolor='none', framealpha=0.95)
    _markers(a, res, bal)
    b.plot(lv, -(lv - rms_dbfs(SIGMA_OPERATING)), color=INK2, lw=1, ls='--', label='no clipping (1 dB/dB)')
    b.plot(rms_dbfs(bal['fine_sigma']), bal['fine_referred_db'], color=C3, lw=2,
           label='ADC-fixed + clipping (theory)')
    b.plot(lv, bal['referred_db'], 'o', color=C3, ms=4, label='simulated')
    b.set_ylim(-14, 6)
    b.set_ylabel('ADC-referred n/c vs operating point (dB)')
    b.set_xlabel('ADC input RMS (dBFS, re a full-scale sine)')
    b.legend(loc='lower left', frameon=False, fontsize=8)
    _markers(b, res, bal, label=False)
    for ax in (p, a, b):
        _style(ax)
    _operating_note(fig)
    fig.tight_layout(rect=(0, 0.025, 1, 1))
    fig.savefig(outdir / 'adc_referred_floor.png', dpi=120)
    plt.close(fig)

    # 2. Per-tone noise spectra, and the floor across the band.
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8))
    levels = res['spectra_levels_dbfs']
    ramp = BLUES[-len(levels):]
    for k, (level, col) in enumerate(zip(levels, ramp)):
        a.plot(res['spectra_offset_hz'] / 1e3, res['spectra_dbc_hz'][k, 1], color=col, lw=1.5,
               label=f'{level:.0f} dBFS rms')
    a.set_xlabel(f'offset from the {res["spectrum_freqs_hz"][1]/1e9:.2f} GHz tone (kHz)')
    a.set_ylabel('noise / carrier (dBc/Hz)')
    a.set_title('one tone, ADC-fixed + clipping only (no analog noise)', loc='left', color=INK, fontsize=10)
    a.set_ylim(top=np.nanmax(res['spectra_dbc_hz'][:, 1]) + 5)    # room for the legend
    a.legend(frameon=False, fontsize=8, loc='upper left', ncols=3)
    near = [-11.0, -10.0, -9.0, -8.0]
    for level, col in zip(near, BLUES[2::1]):
        i = int(np.argmin(np.abs(lv - level)))
        y = res['clip_floor_dbfs_hz'][i] - ADC_FLOOR_DBFS_HZ
        b.plot(res['freqs_hz'] / 1e9, y, '.', color=col, ms=4)
        b.text(BAND_HZ[1] / 1e9 + 0.03, np.median(y), f'{lv[i]:.0f} dBFS rms', color=INK, va='center', fontsize=8)
    b.axhline(0, color=C2, lw=1.5)
    b.text(BAND_HZ[0] / 1e9, 0.8, 'ADC-fixed floor', color=INK2, ha='left', va='bottom', fontsize=8)
    b.set_xlim(right=BAND_HZ[1] / 1e9 + 0.25)
    b.set_xlabel('tone frequency (GHz)')
    b.set_ylabel('clipping floor - ADC floor (dB)')
    b.set_title('clipping floor at every tone', loc='left', color=INK, fontsize=10)
    for ax in (a, b):
        _style(ax)
    fig.tight_layout()
    fig.savefig(outdir / 'tone_spectra.png', dpi=120)
    plt.close(fig)

    # 3. What it buys, for a range of epsilon.
    fig, ax = plt.subplots(figsize=(8, 5))
    x = rms_dbfs(bal['fine_sigma'])
    for eps, col in zip(EPSILON_EXAMPLES, (C1, C2, C3, C4)):
        label = f'epsilon {eps:.2f}' if eps is not None else \
            f'epsilon {epsilon_operating():.2f} (2026-08-11 ladder chain)'
        eps = epsilon_operating() if eps is None else eps
        y = total_change_db(bal['fine_referred_db'], eps)
        j = int(np.argmin(y))
        ax.plot(x, y, color=col, lw=2, label=f'{label}: {y[j]:+.2f} dB at best')
        ax.plot(x[j], y[j], 'o', color=col, ms=7, mec='white', mew=1.5)
    ax.set_ylim(-4, 3)
    ax.set_xlabel('ADC input RMS (dBFS, re a full-scale sine)')
    ax.set_ylabel('total off-resonance n/c vs operating point (dB)')
    ax.set_title('what the extra ADC level buys (epsilon = ADC-fixed share at the operating point)',
                 loc='left', color=INK, fontsize=10)
    ax.legend(frameon=False, fontsize=8, loc='lower left')
    _markers(ax, res, bal)
    _style(ax)
    _operating_note(fig)
    fig.tight_layout(rect=(0, 0.025, 1, 1))
    fig.savefig(outdir / 'what_it_buys.png', dpi=120)
    plt.close(fig)

    # 4. Is it noise?  Accumulated floor with irregular vs aligned tones, and its statistics.
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8))
    noise_lin = 10**(analog_floor_dbfs_hz(res['sigma']) / 10) + 10**(ADC_FLOOR_DBFS_HZ / 10)
    nc_noclip = 10 * np.log10(noise_lin / (np.median(res['amps'])**2 * res['sigma']**2))
    a.plot(lv, db_mean(res['full_acc_nc_dbc_hz'], axis=1), color=C1, lw=2, label='tones at resonator frequencies')
    a.plot(lv, db_mean(res['aligned_acc_nc_dbc_hz'], axis=1), color=C2, lw=2,
           label='tones on the accumulation-rate grid')
    a.plot(lv, nc_noclip, color=INK2, lw=1, ls='--', label='no clipping')
    a.set_xlabel('ADC input RMS (dBFS, re a full-scale sine)')
    a.set_ylabel('accumulator n/c, mean over tones (dBc/Hz)')
    a.set_title('accumulator output', loc='left', color=INK, fontsize=10)
    a.legend(frameon=False, fontsize=8, loc='center left')
    _markers(a, res, bal)
    ok = np.median(res['clip_floor_dbfs_hz'], axis=1) > -170      # above the quantisation floor
    b.semilogx(res['events_per_acc'][ok], res['clip_kurtosis'][ok], 'o-', color=C1, lw=2, ms=5)
    b.axhline(0, color=INK2, lw=1)
    b.set_xlabel(f'clip events per accumulation (ACC_LEN {ACC_LEN})')
    b.set_ylabel('excess kurtosis of the clipping noise')
    b.set_title('clipping noise alone, at the accumulator', loc='left', color=INK, fontsize=10)
    for ax in (a, b):
        _style(ax)
    _operating_note(fig)
    fig.tight_layout(rect=(0, 0.025, 1, 1))
    fig.savefig(outdir / 'is_it_noise.png', dpi=120)
    plt.close(fig)


def report(res, bal):
    lv, sig = res['levels_dbfs'], res['sigma']
    trip = SATURATION_THRESHOLD / res['snapshot_peak_per_sigma']
    enob, snr = adc_enob(ADC_FLOOR_DBFS_HZ)
    per = res['period_peak_per_sigma']
    print(f'\nADC floor {ADC_FLOOR_DBFS_HZ} dBFS/Hz = SNR {snr:.1f} dB over {FS_ADC/2e9:.2f} GHz = {enob:.1f} ENOB')
    print(f'crest factor of the {N_TONES}-tone waveform: {per:.2f} x RMS ({20*np.log10(per):.1f} dB) over the whole '
          f'{N_PERIOD/FS_ADC*1e3:.1f} ms period, {res["snapshot_peak_per_sigma"]:.2f} x RMS '
          f'({20*np.log10(res["snapshot_peak_per_sigma"]):.1f} dB) over one 25-snapshot check')
    print(f'snapshot peak = {res["snapshot_peak_per_sigma"]:.2f} sigma; detector trips at sigma '
          f'{trip:.3f} ({rms_dbfs(trip):.1f} dBFS rms); operating point sigma {SIGMA_OPERATING} ({rms_dbfs(SIGMA_OPERATING):.1f} dBFS rms, 2026-10 SAT streams)')
    print(f'optimum sigma {bal["sigma_opt_theory"]:.3f} ({rms_dbfs(bal["sigma_opt_theory"]):.1f} dBFS rms, '
          f'theory; simulated grid {bal["sigma_opt_sim"]:.3f}): ADC-referred floor '
          f'{bal["gain_db_theory"]:.1f} dB below the operating point, of which {-adc_referred_db(trip):.1f} dB '
          f'is reached before the saturation detector trips')
    for eps in (0.03, 0.10, epsilon_operating(), 0.50):
        print(f'  epsilon {eps:.3f} at the operating point -> total off-resonance n/c '
              f'{total_change_db(-bal["gain_db_theory"], eps):+.2f} dB at the optimum, '
              f'{total_change_db(adc_referred_db(trip), eps):+.2f} dB at the detector trip')
    full = np.median(res['full_floor_dbfs_hz'], axis=1)
    pred = 10 * np.log10(10**(np.median(res['clip_floor_dbfs_hz'], axis=1) / 10)
                         + 10**(ADC_FLOOR_DBFS_HZ / 10) + 10**(analog_floor_dbfs_hz(sig) / 10))
    dacc = db_mean(res['full_acc_nc_dbc_hz'], axis=1) - db_mean(res['full_nc_dbc_hz'], axis=1)
    print(f'additivity: full-chain floor - (analog + ADC + clip-only) = {np.max(np.abs(full - pred)):.2f} dB max; '
          f'accumulator n/c - spectral n/c = {np.median(dacc):+.2f} dB (median over levels)')
    print('\n level  sigma  clipped   ev/acc  clip floor  spread  clip-ADC  kurt  amp/phase')
    for i in range(len(lv)):
        cf = res['clip_floor_dbfs_hz'][i]
        print(f'{lv[i]:6.1f} {sig[i]:6.3f} {res["clip_fraction"][i]:8.1e} {res["events_per_acc"][i]:8.1f}'
              f' {np.median(cf):8.1f}   {np.ptp(cf):5.1f} {np.median(cf) - ADC_FLOOR_DBFS_HZ:8.1f}'
              f' {res["clip_kurtosis"][i]:6.2f} {res["clip_amp_phase_db"][i]:+6.2f} dB')


def main():
    global N_TONES, TONE_SPREAD_DB
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--outdir', default=time.strftime('adc_clipping_sim_%Y%m%d-%H%M%S'))
    parser.add_argument('--n-tones', type=int, default=N_TONES)
    parser.add_argument('--tone-spread-db', type=float, default=TONE_SPREAD_DB)
    args = parser.parse_args()
    N_TONES, TONE_SPREAD_DB = args.n_tones, args.tone_spread_db
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    res = simulate(outdir)
    bal = balance(res)
    report(res, bal)
    plot(res, bal, outdir)
    print(f'\nwrote {outdir}/')


if __name__ == '__main__':
    main()
