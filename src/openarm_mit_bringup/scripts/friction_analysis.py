# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

"""Reduce motor-coordinate calibration samples (rad, rad/s, N m)."""

import numpy as np
from scipy.optimize import least_squares


def friction(velocity, fc, k, fv, fo):
    return fc * np.tanh(0.1 * k * velocity) + fv * velocity + fo


def fit_velocity(groups):
    means = []
    for target, samples in sorted(groups.items()):
        if not samples:
            continue
        velocity, torque = np.array(samples).T
        measured = float(np.mean(velocity))
        means.append(dict(target=target, velocity=measured, torque=float(np.mean(torque)),
                          count=len(samples), torque_sd=float(np.std(torque)),
                          used=len(samples) >= 5 and abs(measured - target) <= 0.25 * abs(target)))
    used = [m for m in means if m['used']]
    result = dict(means=means, coefficients=None)
    if any(sum(m['target'] * sign > 0 for m in used) < 3 for sign in (-1, 1)):
        return dict(result, status='insufficient steady speeds in both directions')
    v = np.array([m['velocity'] for m in used])
    tau = np.array([m['torque'] for m in used])
    def residual(p):
        return friction(v, *p) - tau
    fits = [least_squares(residual, [0.1, k, 0.1, np.mean(tau)],
                          bounds=([0, 0, 0, -np.inf], np.inf), x_scale='jac',
                          gtol=1e-13, ftol=1e-13, xtol=1e-13) for k in (10, 100)]
    fit = min(fits, key=lambda f: f.cost)
    result['rmse_Nm'] = float(np.sqrt(np.mean(fit.fun ** 2)))
    for group, error in zip(used, fit.fun):
        group['residual_Nm'] = float(error)
    if not fit.success or not np.ptp(tau) or np.linalg.matrix_rank(fit.jac) < 4:
        return dict(result, status='unidentifiable')
    result['jacobian_condition'] = float(np.linalg.cond(fit.jac))
    return dict(result, status='fit', coefficients=dict(zip(('fc', 'k', 'fv', 'fo'), map(float, fit.x))))


def summarize_static(events):
    pos, neg = ([e for e in events if e['direction'] == d and e['onset']] for d in (1, -1))
    result = dict(trials=events, breakaway_Nm=None, static_error_rad=None)
    if min(len(pos), len(neg)) < 2:
        return dict(result, status='insufficient repeated onsets')
    # Half the directional difference cancels a constant gravity / torque bias.
    fs = (np.median([e['torque_Nm'] for e in pos]) - np.median([e['torque_Nm'] for e in neg])) / 2
    error = np.median([abs(e['error_rad']) for e in pos + neg]) / np.arctanh(0.9)
    if fs <= 0 or error <= 0:
        return dict(result, status='unresolved breakaway')
    return dict(result, status='estimate', breakaway_Nm=float(fs), static_error_rad=float(error))


def plot_results(path, velocity, rows):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(8, 7), layout='constrained')
    curve, series = fig.subplots(2)
    for m in velocity['means']:
        curve.plot(m['velocity'], m['torque'], 'o' if m['used'] else 'x', color='C0')
    if p := velocity['coefficients']:
        speeds = [m['velocity'] for m in velocity['means'] if m['used']]
        v = np.linspace(min(speeds), max(speeds), 200)
        curve.plot(v, friction(v, **p))
    curve.set(xlabel='Measured motor speed [rad/s]', ylabel='Residual torque [N m]', title=velocity['status'])
    for label, samples in rows.items():
        series.plot([s[0] for s in samples], [s[1] for s in samples], '.', markersize=1, label=label)
    series.set(xlabel='Elapsed time [s]', ylabel='Measured motor torque [N m]')
    series.legend()
    fig.savefig(path, dpi=130)
