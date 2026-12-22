# Benchmark 7 — Transition Model: Adaptive Q

## 1. Objective

Up to this point, the benchmarks have compared different filter architectures with the same static Constant Velocity (CV) transition model. The objective of this benchmark is to evaluate whether an adaptive transition model can improve tracking during target maneuvers.

Even with the process noise tuned on the dataset, the filters remain overconfident: the mean Mahalanobis error of the standard EKF is about 9, whereas a consistent filter would give 6 (the dimension of the state). Two limitations of the static CV model can explain this:

* **Isotropic process noise:** the acceleration variance is shared equally among the three axes ($`\sigma_{acc}^2 / 3 \approx 15.4`$ m²/s⁴ per axis). In the dataset, the actual per-axis variances are about 21 and 24 m²/s⁴ on the horizontal axes and 4 m²/s⁴ on the vertical axis: the horizontal maneuvers are underestimated.
* **Temporal correlation:** a maneuver lasts several time steps, whereas the CV model assumes an acceleration independent from one step to the next. The prediction error therefore accumulates faster than predicted.

Instead of extending the state with an acceleration (Constant Acceleration model), the **Adaptive Q** strategy keeps the CV model, but temporarily increases the uncertainty when the innovation indicates a maneuver. Section 6 compares it with the simpler alternative of a larger fixed process noise.

---

## 2. Adaptive Q Mechanism

The mechanism is applied after the gating, when the measurement is accepted. The Mahalanobis distance $`d^2`$ of the innovation is normalized by the maneuver threshold, i.e. the $`\chi^2`$ value at the maneuver level (70%) for the number of measured components:

$$
\rho_k = \frac{d^2}{\chi^2_{M}(p_{man})}, \qquad \bar{\rho}_k = (1 - K_{ema}) \bar{\rho}_{k-1} + K_{ema} \rho_k, \qquad s_k = \max(1, \bar{\rho}_k)
$$

When $`s_k > 1`$, the predicted covariance is inflated with additional process noise, and the innovation covariance and Kalman gain are recomputed before the update:

$$
P_{k|k-1} \leftarrow P_{k|k-1} + (s_k - 1) Q
$$

* The inflation is **proportional to the excess** of the innovation over the maneuver threshold, and only applied at the current step: the next prediction uses the nominal Q again. The inflation therefore disappears by itself once the innovations return to normal, apart from what remains in the covariance through the following updates.
* $`K_{ema}`$ smooths the normalized distance over time (exponential moving average). With $`K_{ema} = 1`$, there is no smoothing: the inflation only depends on the current innovation.
* With the nominal gate at 95%, the inflation cannot rescue the current measurement, which has already been accepted. It increases the gain given to this measurement, and through the inflated covariance, widens the gates of the following steps.
* For the CMKF, the mechanism is driven by the position innovation only (3 components).

The mechanism is implemented for all filters (EKF and its variants, CMKF, UKF and its variants, IEKF), with $`p_{man} = 70\%`$ and $`K_{ema} = 1`$ unless stated otherwise.

---

## 3. Tuning of the Mechanism

The maneuver level and the smoothing coefficient were evaluated on the standard EKF without partial measurements (reference: 92.98% availability, 1.70 m / 2.55 m/s mean errors).

| Maneuver level | $`K_{ema} = 1`$ | $`K_{ema} = 0.5`$ | $`K_{ema} = 0.2`$ | Errors ($`K_{ema} = 1`$) |
| --- | ---: | ---: | ---: | --- |
| 50% | 94.19% | 93.64% | 93.23% | 1.74 m / 2.60 m/s |
| **70%** | **93.28%** | 93.08% | 92.98% | **1.71 m / 2.56 m/s** |
| 80% | 93.08% | 92.98% | 92.98% | 1.69 m / 2.55 m/s |
| 95% | 92.98% | 92.98% | 92.98% | 1.70 m / 2.55 m/s |

* **Maneuver level:** the lower the level, the more often and the more strongly the covariance is inflated, and the higher the availability. The estimation errors increase accordingly: this is again an availability-versus-accuracy trade-off. At 95%, the mechanism has no effect at all, since an accepted measurement always satisfies $`d^2 \leq \chi^2(95\%)`$, hence $`\rho_k \leq 1`$.
* **Smoothing:** the smoothing does not bring any improvement. With $`K_{ema} = 1`$, the inflation reacts immediately to the maneuver and gives the highest availability; smaller coefficients progressively bring the filter back to the static model.

The level of 70% with $`K_{ema} = 1`$ is retained as a moderate compromise.

---

## 4. Global Evaluation

### 4.1 Without Partial Measurements

| Filter | Availability (static Q) | Availability (Adaptive Q) | Gain | Errors with Adaptive Q |
| --- | ---: | ---: | ---: | --- |
| Standard EKF | 92.98% | 93.28% | +0.30 pt | 1.71 m / 2.56 m/s |
| CMKF | 91.43% | 91.53% | +0.10 pt | 1.66 m / 2.43 m/s |
| UKF | 93.28% | 93.69% | +0.41 pt | 1.72 m / 2.57 m/s |
| **IEKF** | 93.19% | **94.72%** | **+1.53 pt** | 1.77 m / 2.64 m/s |

The Adaptive Q increases the availability of all filters, with a moderate effect on the global errors, which slightly increase as more difficult states are retained.

The gain is small for the CMKF. Its inflation is driven by the Mahalanobis distance of the Cartesian position update only, the radial velocity being gated separately afterwards. During a maneuver, the velocity error appears immediately in the Doppler innovation, but only marginally in the position innovation (about $`\frac{1}{2} a \Delta t^2`$ per step). The inflation is therefore rarely triggered, and when the Doppler gate rejects the measurement, the rollback also cancels it. This is consistent with the dominant role of the Doppler gate in the rejections of the CMKF (Benchmark 3).

The gain is much larger for the IEKF, for a structural reason. Its entry gate (99.9%) is applied before the inflation, and its final gate (95%) after the inflation. A measurement exceeding the nominal gate because of a maneuver can therefore be accepted once the covariance has been inflated. This is the only filter for which the Adaptive Q can rescue the current measurement. With an entry gate at 95%, the gain of the IEKF falls to +0.20 percentage points, i.e. the same order as the other filters.

---

### 4.2 With Partial Initialization and Partial Updates

The Adaptive Q is applied to the best configuration of each family:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| Full Restart Heuristic (EKF) — static Q | 94.33% | 1.84 / 5.22 | 2.59 / 8.65 | 11.36 / 35.02 | 10.01 / 22.32 |
| Full Restart Heuristic (EKF) — Adaptive Q | 94.58% | 1.85 / 5.27 | 2.60 / 8.70 | 12.42 / 34.21 | 10.54 / 21.85 |
| CMKF — static Q | 92.87% | 1.81 / 5.27 | 2.50 / 8.16 | 9.91 / 27.07 | 9.32 / 18.77 |
| CMKF — Adaptive Q | 92.97% | 1.81 / 5.24 | 2.51 / 8.18 | 10.72 / 26.88 | 9.73 / 18.75 |
| UKF + Heuristic Reset — static Q | 94.63% | 1.84 / 5.26 | 2.61 / 8.75 | 11.07 / 33.78 | 9.88 / 21.87 |
| **UKF + Heuristic Reset — Adaptive Q** | **95.03%** | **1.86 / 5.28** | **2.62 / 8.78** | **11.87 / 32.98** | **10.28 / 21.52** |
| IEKF — static Q | 94.43% | 1.84 / 5.28 | 2.61 / 8.66 | 11.16 / 33.26 | 9.90 / 21.57 |
| IEKF — Adaptive Q | 95.88% | 1.93 / 5.53 | 2.70 / 9.01 | 12.55 / 36.96 | 10.56 / 23.40 |
| IEKF — Adaptive Q, entry gate 95% | 94.69% | 1.86 / 5.32 | 2.62 / 8.79 | 12.21 / 32.84 | 10.43 / 21.37 |

The same behaviour is observed with partial measurements. With the nominal gating, the Adaptive Q brings 0.10 to 0.40 percentage points of availability, for a slight increase of the global errors, the UKF + Heuristic Reset with Adaptive Q reaching the highest availability (95.03%). The IEKF with Adaptive Q reaches 95.88%, at the cost of a clearer degradation of the errors.

---

## 5. Benchmark Mode Comparison

| Comparison | Shared lifetime | Configuration | Position error | Velocity error | Mahalanobis error | NLL |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| Standard EKF, no partial measurements | 99.4% / 99.8% | **Adaptive Q** | 1.68 / 4.89 | 2.53 / 8.33 | 8.75 / 32.11 | 8.63 / 20.85 |
| | | Static Q | 1.69 / 4.96 | 2.54 / 8.38 | 9.07 / 34.45 | 8.79 / 21.82 |
| IEKF, partial initialization and updates | 97.9% / 99.4% | **Adaptive Q** | 1.86 / 5.32 | 2.57 / 8.56 | 11.05 / 33.86 | 9.78 / 21.82 |
| | | Static Q | 1.83 / 5.26 | 2.56 / 8.33 | 11.09 / 32.76 | 9.83 / 21.30 |

For the standard EKF, the Adaptive Q is better on every metric on common states: the slight increase of the global errors observed in Section 4 only comes from the additional, more difficult states it retains. With the nominal gating, the Adaptive Q is therefore a gain in both availability and accuracy.

For the IEKF, the Adaptive Q slightly degrades the position and velocity errors on common states, in particular the 95th-percentile velocity error (8.56 m/s versus 8.33 m/s). The large availability gain of the IEKF with Adaptive Q is therefore a trade-off, similar to the one observed with aggressive reset thresholds in Benchmark 2: measurements that would have been rejected are accepted, and contribute less accurate updates.

---

## 6. Adaptive Q versus a Larger Fixed Q

A mean Mahalanobis error above 6 indicates that the nominal process noise is too small. The simplest alternative to the Adaptive Q is therefore to increase the fixed process noise. The standard EKF without partial measurements is evaluated with Q multiplied by a constant factor:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| Static Q (nominal) | 92.98% | 1.70 / 4.96 | 2.55 / 8.46 | 9.09 / 34.65 | 8.81 / 21.99 |
| Adaptive Q | 93.28% | 1.71 / 4.99 | 2.56 / 8.47 | 8.94 / 33.60 | 8.73 / 21.47 |
| Static Q ×1.5 | 94.56% | 1.65 / 4.82 | 2.53 / 8.60 | 7.84 / 28.49 | 8.54 / 19.24 |
| Static Q ×3 | 95.53% | 1.51 / 4.46 | 2.44 / 8.32 | 5.76 / 19.08 | 8.20 / 15.50 |
| Static Q ×5 | 96.43% | 1.44 / 4.22 | 2.38 / 7.99 | 4.71 / 15.93 | 8.18 / 14.43 |
| Adaptive Q on Static Q ×3 | 95.77% | 1.52 / 4.47 | 2.45 / 8.29 | 5.77 / 19.43 | 8.20 / 15.59 |

* **A larger fixed Q improves all metrics simultaneously.** A factor of 1.5 already outperforms the Adaptive Q on every metric, which is confirmed in benchmark mode (shared lifetime 98.2% / 99.6%: position error 1.60 m versus 1.70 m, Mahalanobis error 7.27 versus 8.91). With a factor of 3, the mean Mahalanobis error is 5.76: the filter becomes consistent. Beyond, the filter becomes conservative (Mahalanobis error below 6), and the velocity error increases again for larger factors (2.43 m/s with a factor of 10).
* **The inflation of the Adaptive Q is bounded by the gating.** With the nominal gate, the inflation factor cannot exceed $`\chi^2(95\%) / \chi^2(70\%) \approx 1.9`$ for a complete measurement. In practice, the EKF inflates its covariance on 6.3% of the updates only, with a median factor of 1.24. For the IEKF, the factor is bounded by its entry gate instead (8.3% of the updates, up to 3.8). This is too weak to compensate a process noise underestimated by a factor of about 3.
* **Origin of the underestimation.** The anisotropy of the acceleration explains at most a factor of about 1.6 on the horizontal axes. The main cause is the temporal correlation of the maneuvers: the per-axis variance is a correct estimate of the instantaneous acceleration variance, but the CV model assumes an acceleration independent from one step to the next. Since a maneuver lasts several seconds, the velocity drift accumulates much faster than modeled, and the effective process noise required is larger than the instantaneous variance.
* **On top of a properly sized Q, the Adaptive Q brings little.** For the EKF, the gain falls to +0.24 percentage points, with nearly identical errors on common states. For the IEKF, the availability still increases (96.86% versus 95.62%), at the cost of a slight degradation on common states (position error 1.53 m versus 1.50 m, Mahalanobis error 5.71 versus 5.44).

The nominal process noise is nevertheless kept throughout the study (see the benchmark README): all filters share the same, physically reasonable value, which keeps the comparisons relevant, but the absolute performance levels would be improved by a larger process noise.

---

## 7. Conclusion

With the nominal process noise, the Adaptive Q improves the availability of all filters by 0.10 to 0.40 percentage points, and for the standard EKF, it also improves the estimation on common states. The best results are obtained without smoothing ($`K_{ema} = 1`$), the maneuver level controlling the trade-off between availability and accuracy.

However, a larger fixed process noise performs better on every metric. The gain of the Adaptive Q mainly comes from partially compensating an underestimated process noise, and the inflation it can apply is bounded by the gating. A properly sized fixed Q is therefore the first step. The Adaptive Q is only clearly beneficial when the inflation can rescue measurements, i.e. when it takes place between a permissive entry gate and the nominal gate, as with the IEKF: it then reaches the highest availability of this study (95.88% with the nominal Q), at the cost of a slight degradation of the accuracy.

With the common nominal process noise of this study, the **UKF + Heuristic Reset with Adaptive Q** provides the best balance (95.03% availability with the nominal gating, with estimation errors close to the best configurations), and the **IEKF with Adaptive Q** is the best choice when availability is the priority.
