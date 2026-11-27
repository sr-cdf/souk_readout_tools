# Resonator Drive Tuning and Noise Measurements

This guide records a practical workflow for choosing resonator drive powers and
then measuring on-resonance and off-resonance noise. It is intended for
blackbody-load campaigns where the same sequence is repeated at several load
points.

The sequence is:

1. Sweep each resonator over drive power.
2. Fit nonlinearity (`anl`) versus power and select a drive power per tone.
3. Park the tones off resonance and apply the selected powers with TX and RX
   dynamic-range optimisation enabled.
4. Retune onto resonance, saving the retune sweep as the calibration sweep.
5. Record on-resonance and off-resonance accumulated timestreams.
6. Record on-resonance and off-resonance pre-accumulator snapshots for the
   higher-frequency noise band.

The frequency sweep saved by the retune is important: it is the local
calibration used to convert I/Q noise into fractional frequency and
dissipation noise.

## Directory Layout

Keep each blackbody load point as a small container directory. Put the
tone-power sweep and the subsequent noise measurement in sibling directories:

```text
bb_campaign_2026-06-01/
  campaign.md
  loads/
    BB_050_K/
      load.json
      power_sweep/
        measurement.json
        data/
        analysis/
        plots/
        logs/
      noise/
        run_000/
          calibration_sweep.npy
          samples_on.npy
          samples_off.npy
          snapshots_on.npz
          snapshots_off.npz
```

Use the same shape for the remaining load points, for example `BB_075_K` and
`BB_100_K`.

This is preferable to using the power-sweep directory itself as the load-point
directory. `power_sweep/measurement.json` describes one specific
`tone_power_sweep` run. Keeping later data in a sibling `noise/` directory
makes that meaning clear while preserving a convenient per-load grouping for
cross-load analysis.

Record the requested and measured load values in `load.json`; the directory
name alone is not enough provenance for later analysis. A minimal file is:

```json
{
  "blackbody_setpoint_k": 50.0,
  "blackbody_temperature_k": 49.8,
  "notes": ""
}
```

Add another `noise/run_NNN/` directory when repeating a noise measurement at
the same load point. A more elaborate campaign manifest is not needed until
the acquisition is automated across load points.

## Fixed or Load-Dependent Powers

Decide whether resonator drive power is part of the controlled setup or part of
the quantity being optimised:

- For a controlled noise comparison across blackbody loads, choose powers once
  at a representative load and reuse them. Retune frequencies and save a new
  calibration sweep at every load point. This keeps drive power from becoming
  an extra changing variable.
- For a comparison of the best achievable operating point at each load, rerun
  the power sweep and select powers separately for each load. Keep the
  per-load `power_sweep/` sibling shown above so the selected powers remain
  attached to that load point.

Both are useful measurements, but they answer different questions. If powers
are fixed across the campaign, move the reference `power_sweep/` directory to a
campaign-level `tuning/` directory and omit the per-load copy.

## Imports and Paths

The snippets below are deliberately notebook-friendly but keep paths explicit:

```python
from pathlib import Path
import time

import numpy as np

from souk_readout_tools.client.readout_client import ReadoutClient
from souk_readout_tools import power_sweep as ps
from souk_readout_tools.plotting import (
    plot_snapshots_psd,
    plot_sweep,
    plot_timestream_on_resonance,
    plot_timestream_psd,
)

client = ReadoutClient(config_file="my_config.yaml")
client.pull_config()

LOAD_DIR = Path("bb_campaign_2026-06-01") / "loads" / "BB_050_K"
POWER_SWEEP_DIR = LOAD_DIR / "power_sweep"
NOISE_DIR = LOAD_DIR / "noise" / "run_000"
NOISE_DIR.mkdir(parents=True, exist_ok=True)
```

## Tune Drive Powers

Start from a resonance file or another resonance-finding step. In this
example, each tone is swept from 15 dB below to 15 dB above an initial
`-90 dBm` estimate:

```python
resonances = client.read_resonances_file("./hp-weth-etch.resonances")
freqs = resonances["FrequencyHz"]
linewidths = resonances["LinewidthHz"]
spans = linewidths * 20

initial_powers_dbm = -90.0 * np.ones(len(freqs))
power_steps_dbm = initial_powers_dbm + np.arange(-15, 16, 3)[:, np.newaxis]

run = ps.run_power_sweep(
    client,
    centers=freqs,
    spans=spans,
    points=401,
    samples_per_point=3,
    powers_dbm=power_steps_dbm,
    output_dir=POWER_SWEEP_DIR,
    follow_dips=True,
    optimise_dynamic_range=True,
    rx_policy="maximise",
    follow_min_depth_db=0.5,
)
```

`run_power_sweep()` parks tones at the low edge of each sweep before applying
the requested power. This is deliberately conservative for the receive path.
On a resonator dip the transmitted signal is attenuated; optimising RX gain or
attenuation there can leave too little margin when the sweep moves away from
the dip. The higher off-resonance transmission can then cause ADC saturation
or downstream DSP overflow. If the dip depths are known, the optimisation
could instead reserve the corresponding receive-path headroom. For simplicity,
the workflow optimises near the highest-transmission point. TX DAC saturation
and TX DSP overflow are upstream of the resonators, so parking primarily
protects the RX-side optimisation performed by `rx_policy="maximise"`.

The sweep also pre-centres the first saved trace and follows resonator motion
between power steps by default.

To see how the noise itself changes with drive, pass `noise_seconds=10` (for
example). After each step's sweeps the tones are retuned to the maximum
`|dS21/df|` of that step's sweep (as `perform_retune`'s default
`max_gradient`) and a timestream is saved as
`data/step_XXXX_noise.npy`. Convert each capture with its own step's sweep as
the calibration and the step's `noise_tone_frequencies_hz` as the tone
frequencies. Discard steps above each tone's bifurcation power
(`ps.hysteresis_onset`, from a `direction="both"` run), where the branch a tone lands on is undefined. At 600
Hz, 380 tones and 10 s this adds about 12 s and 19 MB per step. Add
`optimise_noise_phases=True` to run each capture on optimised tone phases
(lower DAC peak, about 4 s more per step; the sweeps and the drive sizing keep
`phases`, see `doc/tone_power_notes.md`).

Fit the saved sweeps and choose one power per resonator:

```python
analysis = ps.analyse_power_sweep(
    run,
    nonlinear=True,
    n_jobs=-1,
    target_anl=0.1,  # Experiment-specific; inspect the diagnostic plots.
    fit_kwargs={
        "try_harder": True,
        "tol": 1e-6,
        "subsample": False,
        "min_dip_depth_db": 0.5,
    },
    plot_kwargs={
        "deembed": True,
        "phase_center": True,
        "parameters": (
            "empirical_fr",
            "empirical_dip_depth_db",
            "empirical_skew",
            "fr",
            "Qi",
            "Qc",
            "phi",
            "anl",
        ),
    },
    best_power_kwargs={
        "param_uncertainty_outlier_mad_clip": 5,
        "param_outliers_mad_clip": None,
        "anl_fit_weight_by_uncertainty": False,
        "anl_fit_min_slope": 0.15,
    },
)

best = analysis["best_power"]
best_arrays = ps.best_power_arrays(best, tone_count=len(freqs))
freqs = best_arrays["fr"]
linewidths = best_arrays["empirical_linewidth_hz"]
powers_dbm = best_arrays["chosen_power_dbm"]
spans = linewidths * 20
```

`analyse_power_sweep()` writes reusable outputs beneath
`power_sweep/analysis/`, including `fit_results.pkl`, `fit_summary.csv`, and
`best_power.json`. Inspect the best-power plots and check for `NaN` values in
the arrays before programming hardware. The `target_anl` value is a detector
operating choice, not a universal constant.

`ps.load_analysis(POWER_SWEEP_DIR)` reloads all of those outputs in a later
session without recomputation. To re-run only the power selection from the
stored fits (for example after changing `target_anl` or the
`best_power_kwargs`) without re-rendering every per-tone fit plot, use
`ps.analyse_power_sweep(POWER_SWEEP_DIR, fit=False, plot_fits=False, ...)`.

## Apply Powers and Retune

Apply the selected powers while the tones are off resonance, then retune. This
keeps receive-path dynamic-range optimisation representative of the largest
transmitted signal level seen during the local sweep and the subsequent on/off
comparison, avoiding a setup that is safe only while the tones sit on the
dips:

```python
phases = client.generate_newman_phases(freqs)
parked_freqs = freqs - spans / 2

client.set_tone_frequencies(parked_freqs)
client.set_tone_phases(phases)
client.set_tone_powers(
    powers_dbm,
    reference_plane="detector",
    optimise_dynamic_range=True,
    rx_policy="maximise",
)

client.perform_retune(
    freqs,
    spans,
    points=401,
    samples_per_point=21,
    phases=phases,
    method="max_dphidf",
    wait=True,
)

calibration_sweep = client.parse_sweep_data(client.get_sweep_data())
on_resonance_freqs = client.get_tone_frequencies()
client.export_sweep(
    str(NOISE_DIR / "calibration_sweep.npy"),
    calibration_sweep,
)

plot_sweep(
    calibration_sweep,
    deembed=False,
    multi_tone="overlay",
    show_errors=True,
)
```

`perform_retune()` supports `max_gradient` (the default), `min_mag`, and
`max_dphidf`. `max_gradient` parks at the maximum `|dS21/df|`, the steepest
point of the resonance circle, which is also where `operating_point_hz` and
tone tracking put a tone. `max_dphidf` takes the phase of the raw sweep about
the IQ origin (no delay removal, no circle centring), so on a deep dip it lands
next to the `|S21|` minimum, not at the steepest point; at anl 0.39 on MS6 that
is 0.1-0.13 linewidths above it. The retune refreshes ADC calibration by default, freezes it before the
sweep, and leaves it frozen afterwards.

## Record On/Off Noise

Acquire an accumulated timestream and a batch of pre-accumulator snapshots in
both tone positions. Change only the tone frequencies between the on- and
off-resonance captures; do not rerun power optimisation between them.

For an upward sweep, `calibration_sweep["sweep_f"][0, :]` is the low edge of
each tone's local sweep and is a convenient off-resonance position:

```python
duration_s = 60
num_samples = int(client.get_sample_rate() * duration_s)

samples_on = client.parse_samples(client.get_samples(num_samples))
client.export_samples(str(NOISE_DIR / "samples_on.npy"), samples_on)
snapshots_on = client.batch_snapshots(
    num_snapshots=1000,
    export_file=str(NOISE_DIR / "snapshots_on.npz"),
)

off_resonance_freqs = calibration_sweep["sweep_f"][0, :]
client.set_tone_frequencies(off_resonance_freqs)
time.sleep(0.1)

try:
    samples_off = client.parse_samples(client.get_samples(num_samples))
    client.export_samples(str(NOISE_DIR / "samples_off.npy"), samples_off)
    snapshots_off = client.batch_snapshots(
        num_snapshots=1000,
        export_file=str(NOISE_DIR / "snapshots_off.npz"),
    )
finally:
    client.set_tone_frequencies(on_resonance_freqs)
```

The accumulated timestream captures all active tones simultaneously at the
normal output sample rate. `batch_snapshots()` captures pre-accumulator data
one tone after another at the higher FFT-output rate. Batch snapshots are
therefore suitable for per-tone high-frequency PSDs, but not for tone-tone
correlation analysis.

## Analyse One Tone

Reloading from disk makes the analysis independent of the acquisition
session:

```python
calibration_sweep = client.import_sweep(
    str(NOISE_DIR / "calibration_sweep.npy")
)
samples_on = client.import_samples(str(NOISE_DIR / "samples_on.npy"))
samples_off = client.import_samples(str(NOISE_DIR / "samples_off.npy"))
snapshots_on = client.import_batch_snapshots(
    str(NOISE_DIR / "snapshots_on.npz")
)
snapshots_off = client.import_batch_snapshots(
    str(NOISE_DIR / "snapshots_off.npz")
)

best_arrays = ps.best_power_arrays(POWER_SWEEP_DIR)
linewidths = best_arrays["empirical_linewidth_hz"]

tone_index = 0
reference_frequencies = np.asarray(
    samples_on["info"]["tones"]["frequencies_hz"]
)
reference_frequency = reference_frequencies[tone_index]
smooth_window_hz = 1000  # the smallest slope window; it adapts per tone above that (resonator.local_sweep_slope)

plot_timestream_on_resonance(
    samples_on,
    calibration_sweep,
    tone_index,
    phase_center=True,
    deembed=True,
)

fig = plot_timestream_psd(
    samples_on,
    sweep_data=calibration_sweep,
    format="freq_diss",
    tones=[tone_index],
    psd_kwargs={"nperseg": samples_on["num_samples"] // 30},
    reference_tone_frequency=reference_frequency,
    label="on-res low-f",
    smooth_window_hz=smooth_window_hz,
)
plot_timestream_psd(
    samples_off,
    sweep_data=calibration_sweep,
    format="freq_diss",
    tones=[tone_index],
    psd_kwargs={"nperseg": samples_off["num_samples"] // 30},
    reference_tone_frequency=reference_frequency,
    fig=fig,
    label="off-res low-f",
    smooth_window_hz=smooth_window_hz,
)

for label, batch in (
    ("on-res high-f", snapshots_on),
    ("off-res high-f", snapshots_off),
):
    snapshot = batch["results"][tone_index]
    plot_snapshots_psd(
        snapshot,
        method="concatenated",
        psd_kwargs={
            "nperseg": snapshot["len_snapshot"] * snapshot["num_snapshots"] // 30
        },
        format="freq_diss",
        sweep_data=calibration_sweep,
        reference_tone_frequency=reference_frequency,
        fig=fig,
        label=label,
        smooth_window_hz=smooth_window_hz,
    )
```

Pass the on-resonance `reference_tone_frequency` explicitly when analysing the
off-resonance captures. Otherwise the plotting helper uses the parked tone
frequency recorded in the off-resonance timestream metadata.

`analyse_accumulator_snapshots()` remains available for inspecting legacy data
captured before the firmware snapshot fix. New captures made with the upgraded
firmware should not need that workaround.

## Compare Linearized and Möbius Conversion

The plotting examples above use the historical local tangent/normal estimate
by default. To compare that approximation against fitted-model inversion, fit
the parsed calibration sweep with the standard batch fitter and convert the
same timestream both ways:

> **Frequency-sign convention.** The low-level fitted `method="mobius"` and
> diagnostic `method="circle"` conversions return probe detuning relative to
> the fitted resonance, `f_probe - f_r`. Positive values place the probe above
> resonance. For fixed-tone detector analysis we usually want resonator
> detuning relative to the probe, `f_r - f_probe`, with the opposite sign. The
> high-level timestream helper below returns changes in that resonator-side
> convention, matching the historical linearized quadrature.

```python
import matplotlib.pyplot as plt

from souk_readout_tools import fitting
from souk_readout_tools.noise import (
    fractional_frequency_and_dissipation_timestreams,
)
from souk_readout_tools.resonator import ResonatorCalibration

fits = fitting.batch_fit(
    calibration_sweep,
    nonlinear=True,
    try_harder=True,
    n_jobs=-1,
    verbose=False,
)
calibrations = {
    fit.tone_index: ResonatorCalibration.from_fit(fit)
    for fit in fits if fit.success
}

linearized = fractional_frequency_and_dissipation_timestreams(
    samples_on,
    calibration_sweep,
    tones=[tone_index],
    reference_tone_frequency=reference_frequency,
    smooth_window_hz=smooth_window_hz,
    method="linearized",
)
mobius = fractional_frequency_and_dissipation_timestreams(
    samples_on,
    calibration_sweep,
    tones=[tone_index],
    reference_tone_frequency=reference_frequency,
    method="mobius",
    calibrations=calibrations,
)
circle = fractional_frequency_and_dissipation_timestreams(
    samples_on,
    calibration_sweep,
    tones=[tone_index],
    reference_tone_frequency=reference_frequency,
    method="circle",
    calibrations=calibrations,
)

fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
axes[0].plot(linearized["frequency"][0], label="linearized")
axes[0].plot(mobius["frequency"][0], label="Möbius")
axes[0].plot(circle["frequency"][0], label="circle coordinate")
axes[1].plot(linearized["dissipation"][0], label="linearized Delta(1 / 2Qi)")
axes[1].plot(mobius["dissipation"][0], label="Möbius Delta(1 / 2Qi)")
axes[2].plot(circle["dissipation"][0], label="circle Delta rho")
axes[0].set_ylabel("Fractional resonator-frequency motion")
axes[1].set_ylabel("Matched dissipation quadrature")
axes[2].set_ylabel("Radial proxy change")
axes[2].set_xlabel("Sample")
for axis in axes:
    axis.legend()
fig.tight_layout()
```

The high-level timestream helper reports changes relative to the sweep IQ at the
fixed probe frequency. Its frequency row is resonator motion, matching the
historical converter: fitted probe detuning is reference-subtracted and
sign-flipped. The fitted path removes the gain and cable-delay envelope at the
explicit probe frequency, phase-centres the resonance circle, applies exact
Möbius inversion for the asymmetric linear notch model, and analytically
inverts the Duffing coordinate when the fit has non-zero `anl`. To inspect the
intermediate driven-circle coordinate instead, pass `method="circle"`.

Both paths return the half-scaled `Delta(1 / (2 * Qi))` convention. This
matches the fractional-frequency quadrature and is useful for direct
frequency-versus-dissipation noise-spectrum overlays: isotropic amplifier
noise then appears at a similar level in both axes, while resonator noise is
commonly frequency dominated. Double the dissipation amplitude, or multiply
its PSD by four, for the commonly reported physical `Delta(1 / Qi)`
convention. The diagnostic `method="circle"` path instead returns the change in
signed radial proxy `Delta(abs(z_centered) / radius - 1)`. See
[`resonator_math_derivations.ipynb`](resonator_math_derivations.ipynb) for the
derivation.

The plotting helpers expose the same choice:

```python
plot_timestream_psd(
    samples_on,
    sweep_data=calibration_sweep,
    format="freq_diss",
    tones=[tone_index],
    conversion_method="mobius",
    calibrations=calibrations,
)
```

## Decorrelate Slow Noise

The slow accumulated timestream records all active tones simultaneously. That
makes it suitable for subtracting correlated readout or environmental noise
before computing PSDs. `plot_timestream_psd()` can remove the leading SVD
common modes across the calibrated fractional-frequency and dissipation
timestreams, then plot the cleaned PSD as an extra line. The same options work
for `format="iq"` and `format="magphase"`, which need no sweep -- see
[Without Resonators](#without-resonators-iq-and-magphase) below.

For the calibrated frequency/dissipation case:

```python
tone_metadata = samples_on["info"]["tones"]
regular_tones = tone_metadata.get("regular_indices")
if regular_tones is None or len(regular_tones) == 0:
    regular_tones = range(samples_on["num_tones"])

reference_frequency_by_tone = {
    tone_index: frequency
    for tone_index, frequency in enumerate(reference_frequencies)
}

plot_timestream_psd(
    samples_on,
    sweep_data=calibration_sweep,
    format="freq_diss",
    tones=[tone_index],
    psd_kwargs={"nperseg": samples_on["num_samples"] // 30},
    reference_tone_frequency=reference_frequency_by_tone,
    smooth_window_hz=smooth_window_hz,
    decorrelate_modes=1,
    decorrelate_plot="overlay",
    decorrelate_tones=regular_tones,
    label="on-res low-f",
)
```

The legend labels the cleaned line with `SVD N=1`. Use
`decorrelate_plot="replace"` to plot only the cleaned line, or increase
`decorrelate_modes` to remove more than one leading mode. Keep the mode count
small and inspect the raw overlay: an aggressive subtraction can remove real
correlated detector response. Pass regular-tone indices to
`decorrelate_tones` so blind monitors do not alter the detector decomposition.

If the capture includes blind monitors, subtract their readout-noise modes
first. The helper derives normalized amplitude and unwrapped-phase variations
from the simultaneous blind-tone timestreams, then regresses those modes out
of the regular-tone I/Q data before resonance calibration:

```python
blind_tones = tone_metadata.get("blind_indices")
if blind_tones is not None and len(blind_tones):
    plot_timestream_psd(
        samples_on,
        sweep_data=calibration_sweep,
        format="freq_diss",
        tones=[tone_index],
        psd_kwargs={"nperseg": samples_on["num_samples"] // 30},
        reference_tone_frequency=reference_frequency_by_tone,
        smooth_window_hz=smooth_window_hz,
        blind_tone_modes=1,
        blind_tones=blind_tones,
        decorrelate_modes=1,
        decorrelate_tones=regular_tones,
        label="on-res low-f",
    )
```

The cleaned line is labelled `Blind N=1, SVD N=1`. The operation order is:

1. Fit amplitude/phase modes from blind-tone timestreams.
2. Remove those modes from regular-tone I/Q timestreams.
3. Convert cleaned regular-tone I/Q to frequency/dissipation shifts using the
   regular-tone resonance sweep.
4. Remove detector-derived SVD modes from the calibrated regular-tone rows.

Blind tones are off-resonance readout monitors rather than detector
resonances, so their sweep traces are not useful for this subtraction. The
blind step is disabled by default and is simply omitted for older datasets
without blind monitors.

This operation applies only to the slow accumulated data. Pre-accumulator
snapshots are acquired one tone at a time, so they do not contain simultaneous
tone rows from which to estimate a common mode.

### Without Resonators: `iq` and `magphase`

Both cleaning options also work with `format="iq"` and `format="magphase"`,
which need no sweep and no resonators. This is the path for loopback noise
measurements:

```python
plot_timestream_psd(
    loopback_samples,
    format="magphase",
    tones=[0, 1, 2],
    decorrelate_modes=1,
    decorrelate_plot="overlay",
)
```

Here the SVD modes are fitted from the tones' own normalized amplitude and
unwrapped-phase variations -- the coordinates a common gain drift or LO phase
drift moves -- and removed from the amplitude and phase rows separately. The
cleaned rows are recombined into I/Q, so `format="iq"` and `format="magphase"`
show the same cleaning in different projections. `blind_tone_modes` behaves as
above, subtracting blind-monitor modes from the other tones' I/Q.

With no resonators there is no distinction between a detector-derived mode and
a readout mode, so `decorrelate_tones` defaults to every non-blind tone. Note
that a mode fitted from the tones themselves also contains anything common to
them: with only a few tones, or a real common signal, the subtraction removes
that too. Keep `decorrelate_modes` small and read the cleaned line against the
raw overlay.

The underlying helper is available directly for analysis outside the plotting
functions:

```python
from souk_readout_tools.noise import remove_iq_common_modes_svd

cleaned_samples, svd_info = remove_iq_common_modes_svd(
    loopback_samples, n_modes=1, return_info=True)
```

It returns a shallow copy of the parsed samples with cleaned I/Q rows for the
selected tones, so it can be fed to any other timestream function.

Do this whenever several tones are plotted in a loop. `decorrelate_modes`
re-runs the decomposition over every tone on each call, so a loop of eleven
`plot_timestream_psd()` calls across 1000 tones repeats the same SVD eleven
times; cleaning once first and passing the cleaned samples gives identical
PSDs for a fraction of the time. The cost is that the raw overlay and the
`SVD N=1` legend entry are no longer automatic -- plot the raw and cleaned
samples in separate passes, with an explicit `label`, to keep them.

## Noise-to-Carrier Units

`plot_timestream_psd()` plots the PSD in its native units on a log-log axis by
default. `psd_units` switches the display:

```python
plot_timestream_psd(
    loopback_samples,
    format="magphase",
    tones=[0],
    psd_units="dbc",
)
```

- `"linear"` (default) -- native units, log-log axis.
- `"db"` -- `10*log10` of the same quantity, log-x axis. This is the option
  for `format="freq_diss"`, where the rows are already fractional.
- `"dbc"` -- carrier-referenced dBc/Hz, log-x axis. The raw-unit panels are
  divided by the carrier power `|mean(z)|**2`, and the one-sided density is
  halved to give the IEEE single-sideband `L(f) = S(f) / 2`. For
  `format="magphase"` the panels are then AM and PM noise; phase is already
  carrier-relative, so it is only halved.

Single sideband is the convention a synthesiser datasheet quotes, and is
3.01 dB below the total density of `dz/z0`.
[`scripts/quantisation/quantisation_noise_test.py`](../scripts/quantisation/quantisation_noise_test.py)
reports the same quantity the same way, so its numbers and these plots are
directly comparable.

`format="iq"` accepts `psd_units="dbc"` too, dividing both panels by the
carrier power. Note that the quadratures are not rotated onto the carrier, so
which panel carries the AM and which the PM depends on the tone's own phase --
`magphase` is that rotation, and is normally what you want. `psd_units="dbc"`
is rejected for `format="freq_diss"`, whose rows are not carrier-referenced.

One carrier is measured per tone from the raw I/Q and reused for the cleaned
trace, because both cleaning steps preserve the amplitude and phase baselines.
Raw and cleaned lines on one plot therefore share a normalisation.

`plot_snapshots_psd()` takes the same argument. Since dBc/Hz divides out the
raw units, that makes the pre-accumulator snapshots and the accumulated
timestream directly comparable on one figure -- the `acc_len` scale difference
between them cancels, where in linear units the two sit decades apart. This is
the high-f / low-f overlay shown above, in units that can be read across the
join.

### Tying the Two Panels Together

Comparing the two panels by eye only works if they are on the same scale.
`sharey=True` ties their y limits:

```python
plot_timestream_psd(
    on_res_samples,
    format="magphase",
    tones=[0],
    psd_units="dbc",
    sharey=True,
)
```

For `format="freq_diss"` the panels are tied by default -- both are fractional
-- so the frequency and dissipation floors can be read against each other. For
`"iq"` and `"magphase"` the default is untied, since the panels are not in the
same units; `psd_units="dbc"` or `"db"` puts them on a common scale and makes
`sharey=True` worth passing. `sharex` (default `True`) does the same for the
frequency axis. Both are accepted by `plot_timestream()`, `plot_snapshots()`
and `plot_snapshots_psd()` as well.

Sharing stays live as traces are overlaid with `fig=`, so both panels rescale
together. It cannot be undone on an existing figure, though -- a later call
can add sharing but not remove it, so start a fresh figure to go back.

## Cross-Load Analysis

With the directory convention above, cross-load analysis can iterate over
`loads/BB_*/noise/run_000/` and read the load point's `load.json`. Keep the
raw capture filenames stable across loads. That makes the load point the only
outer variable and avoids special cases in later analysis notebooks.

The following notebook block loads one tone at each blackbody load, fits the
saved calibration sweep, and plots resonant frequency and `Qi` against load:

```python
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from souk_readout_tools.fitting import batch_fit

LOADS_DIR = Path("bb_campaign_2026-06-01") / "loads"
tone_index = 0
load_rows = []

for load_dir in sorted(LOADS_DIR.glob("BB_*")):
    noise_dir = load_dir / "noise" / "run_000"
    metadata = json.loads((load_dir / "load.json").read_text())
    load_k = metadata.get(
        "blackbody_temperature_k",
        metadata.get("blackbody_setpoint_k"),
    )
    if load_k is None:
        raise ValueError(f"No blackbody temperature recorded in {load_dir}")

    sweep = client.import_sweep(str(noise_dir / "calibration_sweep.npy"))
    fits = batch_fit(
        sweep,
        nonlinear=True,
        try_harder=True,
        n_jobs=-1,
        verbose=False,
    )
    fit_by_tone = {fit.tone_index: fit for fit in fits}
    load_rows.append(
        {
            "load_k": float(load_k),
            "noise_dir": noise_dir,
            "sweep": sweep,
            "fit": fit_by_tone[tone_index],
        }
    )

load_rows.sort(key=lambda row: row["load_k"])
load_k = np.asarray([row["load_k"] for row in load_rows])
fr_hz = np.asarray([row["fit"].fr for row in load_rows])
qi = np.asarray([row["fit"].Qi for row in load_rows])

fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7, 6))
axes[0].plot(load_k, fr_hz / 1e9, "o-")
axes[0].set_ylabel("Resonant frequency (GHz)")
axes[1].semilogy(load_k, qi, "o-")
axes[1].set_xlabel("Blackbody load (K)")
axes[1].set_ylabel("Qi")
fig.tight_layout()
```

Inspect fit quality before interpreting these trends. If every load point was
retuned and captured after selecting its best powers, the rows compare each
load at its own optimised operating point. If powers were fixed for the
campaign, they instead compare the same drive condition across loads.

Overlay the saved resonance sweeps in fractional detuning units to make their
motion and shape changes easy to compare:

```python
colors = plt.cm.viridis(np.linspace(0.05, 0.95, len(load_rows)))
fig, ax = plt.subplots(figsize=(7, 4))

for row, color in zip(load_rows, colors):
    sweep = row["sweep"]
    fit = row["fit"]
    f = np.asarray(sweep["sweep_f"])[:, tone_index]
    z = (
        np.asarray(sweep["sweep_i"])[:, tone_index]
        + 1j * np.asarray(sweep["sweep_q"])[:, tone_index]
    )
    edge_points = np.r_[np.arange(20), np.arange(len(z) - 20, len(z))]
    off_resonance_magnitude = np.median(np.abs(z[edge_points]))
    relative_transmission_db = 20 * np.log10(
        np.abs(z) / off_resonance_magnitude
    )
    fractional_detuning = (f - fit.fr) / fit.fr
    ax.plot(
        fractional_detuning,
        relative_transmission_db,
        color=color,
        label=f'{row["load_k"]:g} K',
    )

ax.set_xlabel("Fractional detuning, (f - fr) / fr")
ax.set_ylabel("Relative transmission (dB)")
ax.legend(title="BB load")
fig.tight_layout()
```

Finally, plot the detector frequency-noise estimate at each load.
`timeseries.subtract_psds` takes the off-resonance PSD off the on-resonance one
and returns a result of the same shape, so the raw and cleaned differences come
out of one call. Blind-tone amplitude/phase cleaning is applied before resonance
calibration when monitors are present; regular-tone SVD cleaning is then applied
to the calibrated frequency-noise rows:

```python
from souk_readout_tools.timeseries import subtract_psds, timestream_psds

SVD_MODES = 1  # Set to 0 to disable the cleaned overlay.
BLIND_TONE_MODES = 1  # Used only when blind monitors were captured.

fig, ax = plt.subplots(figsize=(7, 5))

for row, color in zip(load_rows, colors):
    noise_dir = row["noise_dir"]
    samples_on = client.import_samples(str(noise_dir / "samples_on.npy"))
    samples_off = client.import_samples(str(noise_dir / "samples_off.npy"))
    tone_metadata = samples_on["info"]["tones"]
    regular_tones = tone_metadata.get("regular_indices")
    if regular_tones is None or len(regular_tones) == 0:
        regular_tones = list(range(samples_on["num_tones"]))
    blind_tones = tone_metadata.get("blind_indices") or []

    # Both captures must be referred to the same responsivity. The
    # off-resonance tones are parked away from the dip, where |dS21/df| is
    # small, so letting them convert at their own recorded frequency divides by
    # a near-zero gradient and inflates the off-resonance noise by orders of
    # magnitude.
    common = dict(
        format="freq_diss",
        tones=regular_tones,
        sweep_data=row["sweep"],
        reference_tone_frequency=np.asarray(
            tone_metadata["frequencies_hz"]
        ),
        psd_kwargs={"nperseg": samples_on["num_samples"] // 30},
        decorrelate_modes=SVD_MODES,
        decorrelate_tones=regular_tones,
        blind_tone_modes=BLIND_TONE_MODES if len(blind_tones) else 0,
        blind_tones=blind_tones if len(blind_tones) else None,
    )
    detector = subtract_psds(
        timestream_psds(samples_on, **common),
        timestream_psds(samples_off, **common),
    )
    plot_row = list(detector["tones"]).index(tone_index)

    ax.loglog(
        detector["f"],
        detector["psd"]["frequency"][plot_row],
        color=color,
        linestyle=":",
        label=f'{row["load_k"]:g} K raw',
    )
    if detector["psd_cleaned"] is not None:
        steps = [f"SVD N={SVD_MODES}"] if SVD_MODES else []
        if len(blind_tones) and BLIND_TONE_MODES:
            steps.insert(0, f"Blind N={BLIND_TONE_MODES}")
        ax.loglog(
            detector["f"],
            detector["psd_cleaned"]["frequency"][plot_row],
            color=color,
            label=f'{row["load_k"]:g} K; {", ".join(steps)}',
        )
    print(
        f'{row["load_k"]:g} K: positive in '
        f'{detector["positive_fraction"]["frequency"][plot_row]:.0%} of '
        f'{detector["n_points"]["frequency"][plot_row]} bins'
    )

ax.set_xlabel("Frequency (Hz)")
ax.set_ylabel("On-res minus off-res frequency-noise PSD (1 / Hz)")
ax.legend(title=f"Tone {tone_index}")
fig.tight_layout()
```

Bins where the off-resonance PSD exceeds the on-resonance PSD are not positive
detector-noise estimates and cannot be shown on a logarithmic axis. The default
`clip="positive"` replaces them with `NaN`, which the line plot then skips,
rather than clipping them to an arbitrary floor.

`positive_fraction` is the diagnostic that goes with that: it is the fraction of
each tone's bins that survived. Near 1 the detector noise is resolved across the
band; near 0.5 the two captures agree to within their own scatter, and the
honest statement is an upper limit at the readout floor rather than a
measurement.

To turn the difference into a number, hand it straight to `psd_band_levels` or
`fit_psd_model` — it has the same shape as a `timestream_psds` result. Use
`clip=None` for this. Averaging a clipped difference keeps only its upward
fluctuations, so a tone sitting at the readout floor comes back at roughly
`0.8 * S_floor * sqrt(2 / n_averages)` — 24% of the floor over 22 Welch
averages — instead of zero. Both functions warn if they are given a clipped
result:

```python
from souk_readout_tools.timeseries import psd_band_levels

detector_unclipped = subtract_psds(
    timestream_psds(samples_on, **common),
    timestream_psds(samples_off, **common),
    clip=None,
)
levels = psd_band_levels(detector_unclipped, bands={"science": (1.0, 10.0)})
print(levels["asd"]["frequency"][plot_row, 0], "1/sqrt(Hz)")
```

## Related

- [Timeseries Analysis](timeseries_analysis.md) — band levels, `1/f` + white fits,
  on-minus-off, cross-spectra, composite wideband PSDs, `tau_qp` and export
- [Tone Power and Drive Tuning Notes](tone_power_notes.md)
- [Getting Started - Retuning](getting_started.md#retuning)
- [Getting Started - Pre-Accumulator Snapshots](getting_started.md#pre-accumulator-snapshots)
- [Calibration Guide](calibration.md)
