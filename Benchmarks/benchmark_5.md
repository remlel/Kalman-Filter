# Benchmark 5 — Tuned Unscented Kalman Filter

## 1. Objective

Benchmark 4 showed that the Unscented Kalman Filter (UKF) provides a slight improvement over the standard EKF with complete measurements, but exploits partial initializations poorly: it only gains **0.25 percentage points** of availability from them, compared with the **0.64 percentage points** achieved by the Full Restart Heuristic.

This limitation was attributed to the Gaussian assumption underlying the Unscented Transform. After a partial initialization (missing azimuth and elevation), the target position is uniformly distributed over a portion of a spherical shell. Representing this distribution with sigma points derived only from its mean and covariance leads to a poor approximation of the predicted measurement distribution, and therefore to less effective gating and Kalman gains.

The objective of this benchmark is to evaluate tuned versions of the UKF designed to handle this specific situation. Three approaches are considered:

1. **UKF with Heuristic Reset** — the hybrid tracker proposed in Benchmark 4: the UKF is combined with the Full Restart logic (threshold 1.2), so that the non-Gaussian state resulting from a partial initialization is discarded and reinitialized as soon as a complete measurement is accepted.
2. **UKF with Particle Initialization** — the uncertainty on the unobserved dimensions (azimuth and elevation) is represented with the Monte Carlo samples of the partial initialization, used as particles, instead of Gaussian sigma points, until a complete measurement makes the state Gaussian again.
3. **Gaussian Mixture UKF** — the uniform distribution is approximated by a set of Gaussian hypotheses, each processed by its own UKF, the hypotheses inconsistent with the measurements being progressively discarded.

The first two approaches are implemented and evaluated. The third one is discussed but not implemented.

---

## 2. Experimental Configurations

The benchmark uses the same dataset and evaluation methodology as the previous benchmarks. Values are given as mean / 95th percentile.

The following configurations are used as references:

* UKF (Benchmark 4).
* Full Restart Heuristic (threshold 1.2) based on the standard EKF (Benchmark 2).

---

## 3. UKF with Heuristic Reset

### 3.1 Global Evaluation

The reset threshold is kept at **1.2**, the value selected in Benchmark 2. As for the EKF, thresholds of 1.2 and 1.5 lead to almost identical results, while lower thresholds (1.0, 0.99) increase availability at the cost of a strong degradation of the velocity error, reproducing the trade-off observed in Benchmark 2.

The availability gains obtained from partial measurements are summarized below, together with the other filters exploiting partial initialization:

| Filter | No Partial Measurements | Partial Update Gain | Partial Initialization Gain | Both |
| --- | ---: | ---: | ---: | ---: |
| **UKF + Heuristic Reset** | **93.34%** | **+0.83 pt** | **+0.63 pt** | **94.63%** |
| UKF | 93.28% | +0.80 pt | +0.25 pt | 94.14% |
| Full Restart Heuristic (EKF) | 92.98% | +0.90 pt | +0.64 pt | 94.33% |
| CMKF | 91.43% | +0.99 pt | +0.63 pt | 92.87% |

The Heuristic Reset fully solves the partial-initialization limitation of the UKF: the availability gain from partial initialization increases from **0.25 to 0.63 percentage points**, essentially matching the maximum gain of 0.64 percentage points. The UKF + Heuristic Reset therefore combines the slightly higher baseline availability of the UKF with the complete exploitation of partial initializations, and achieves the highest availability of all evaluated configurations at the selected threshold (**94.63%**).

Without partial measurements, the reset can also be triggered on complete measurements when the predicted covariance has grown sufficiently, presumably after coasting periods, which explains the small difference with the UKF (93.34% versus 93.28%).

With both partial initialization and partial updates:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| **UKF + Heuristic Reset** | **94.63%** | **1.84 / 5.26** | **2.61 / 8.75** | **11.07 / 33.78** | **9.88 / 21.87** |
| UKF | 94.14% | 1.91 / 5.43 | 2.73 / 9.10 | 12.18 / 37.27 | 10.42 / 23.64 |
| Full Restart Heuristic (EKF) | 94.33% | 1.84 / 5.22 | 2.59 / 8.65 | 11.36 / 35.02 | 10.01 / 22.32 |

Compared with the UKF, all metrics improve, despite the larger number of estimated states. Compared with the Full Restart Heuristic, the position error is identical and the velocity error marginally higher, while the Mahalanobis and NLL errors are lower, in line with the behaviour of the UKF observed in Benchmark 4.

---

### 3.2 Benchmark Mode Comparison

**UKF + Heuristic Reset vs UKF (partial initialization, no partial updates).** The two filters share **99.4% and 99.9%** of their respective track lifetimes.

| Filter | Track survival | Position error | Velocity error | Mahalanobis error | NLL |
| --- | ---: | ---: | ---: | ---: | ---: |
| **UKF + Heuristic Reset** | 18,794 | 1.86 / 5.24 | 2.59 / 8.60 | 10.17 / 33.18 | 9.44 / 21.64 |
| **UKF** | 18,705 | 1.93 / 5.45 | 2.73 / 9.01 | 11.19 / 36.84 | 9.94 / 23.49 |

On common states, the reset clearly improves all metrics. The UKF therefore not only loses some partially initialized tracks, but also keeps degraded estimates on the tracks it maintains, which the reset corrects.

**UKF + Heuristic Reset vs Full Restart Heuristic (partial initialization and partial updates).** The two filters share **99.5% and 99.8%** of their respective track lifetimes.

| Filter | Track survival | Position error | Velocity error | Mahalanobis error | NLL |
| --- | ---: | ---: | ---: | ---: | ---: |
| **UKF + Heuristic Reset** | 18,926 | 1.83 / 5.18 | 2.58 / 8.57 | 10.96 / 33.12 | 9.81 / 21.51 |
| **Full Restart Heuristic** | 18,866 | 1.83 / 5.21 | 2.58 / 8.60 | 11.34 / 34.87 | 10.00 / 22.26 |

On common states, the UKF + Heuristic Reset is equivalent to or better than the Full Restart Heuristic on every metric, the improvement being concentrated on the uncertainty-related metrics. This reproduces, under partial measurements, the advantage of the UKF over the EKF observed with complete measurements in Benchmark 4.

---

### 3.3 Interpretation

The reset acts precisely where the Unscented Transform fails. After a partial initialization, the predicted covariance is very large; as soon as a complete measurement is accepted, the trace ratio exceeds the threshold and the non-Gaussian state is replaced by a Gaussian initialization built from the complete measurement, a situation in which the UKF performs well. The large innovation covariance of the partially initialized state allows this first complete measurement to pass the gate, which is why the full partial-initialization gain is recovered.

The limitation of this approach is that the partially initialized phase itself is not improved: the states estimated between a partial initialization and the reset rely on the same Gaussian approximation of the uniform distribution. These states are few (about 100 states, i.e. 0.5% of the dataset), but their errors are large (23.8 m mean position error), since the angles of the target remain unobserved until a complete measurement is received.

---

## 4. UKF with Particle Initialization

### 4.1 Principle

The Heuristic Reset discards the partially initialized state instead of representing it correctly. The particle initialization (`ukf_particle_init`) explores the opposite approach: the non-Gaussian distribution is represented by particles until it becomes Gaussian again.

* **Initialization:** the Monte Carlo samples drawn for the partial initialization (uniform azimuth and elevation) are kept as particles with equal weights. The exported state and covariance remain their mean and covariance, as for the other filters.
* **Prediction:** each particle is propagated with the constant-velocity model and a random acceleration drawn with the same variance as Q.
* **Update:** the measurement is gated using the mean and covariance of the particles projected into the measurement space. If accepted, each particle is weighted by the likelihood of the measurement, and the particles are resampled when their effective sample size (ESS) drops below half the number of particles.
* **Handover:** at the first accepted complete measurement, the weighted particles are summarized by their mean and covariance and the track continues with a standard UKF. If too few particles remain representative (ESS below 20), the filter falls back to a Gaussian initialization from the complete measurement, i.e. to a reset.

Unlike the reset, the handover combines the information accumulated during the partial phase with the complete measurement.

### 4.2 Results

The results are given for 5,000 particles, with partial initialization and partial updates:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| **UKF + Particle Initialization** | **94.53%** | **1.84 / 5.25** | **2.62 / 8.74** | **11.12 / 33.70** | **9.89 / 21.78** |
| UKF + Heuristic Reset | 94.63% | 1.84 / 5.26 | 2.61 / 8.75 | 11.07 / 33.78 | 9.88 / 21.87 |

In Benchmark Mode, the two filters share **99.9% and 99.8%** of their respective track lifetimes, and their errors on common states are identical up to ±0.01 m and ±0.01 m/s, with Mahalanobis and NLL errors within 1%. The small availability difference (0.10 percentage points) mainly comes from the resets triggered on normally initialized tracks by the UKF + Heuristic Reset (Section 3.1), which do not exist with the particle initialization.

On the 103 states of the partial phase common to both filters, the particle initialization provides only a marginal improvement (mean position error of 23.66 m versus 23.80 m, median Mahalanobis error of 4.24 versus 4.55).

Simulations were also performed with 1,000 particles, leading to almost identical global results. With this number of particles, however, the handover systematically falls back to the reset: the angular likelihood of the complete measurement (3° standard deviation) is narrower than the angular spacing of 1,000 particles spread over the 90° × 90° field of view, so that only a few particles keep a significant weight (median ESS of 9 at handover). With 5,000 particles, the median ESS at handover reaches 43 and only 6 of the 96 handovers fall back to the reset.

### 4.3 Interpretation

The particle initialization brings no measurable improvement over the reset on this dataset. This is explained by the duration of the non-Gaussian phase: **99 of the 100 partial initializations are directly followed by a complete measurement**. The partial phase is therefore reduced to the initial state itself, which is identical for both filters, and the particles are almost never updated with partial measurements before the handover. At the handover, the complete measurement is far more informative than the prior accumulated during a single prediction step, so that the particle posterior and the reset converge to almost the same state.

The particle initialization would only be expected to make a difference in scenarios with long sequences of partial measurements following the initialization, which are rare in this dataset.

---

## 5. Gaussian Mixture UKF

The Gaussian Mixture UKF was not implemented. It approximates the same non-Gaussian distribution as the particles, with a set of Gaussian hypotheses, and is therefore subject to the same limitation: the non-Gaussian phase is too short on this dataset to benefit from a more accurate representation. Its implementation would moreover require a substantially more complex management of the hypotheses (number of components, pruning and merging).

---

## 6. Conclusion

The UKF + Heuristic Reset confirms the hypothesis formulated in Benchmark 4: combining the UKF with the Full Restart logic retains the slight advantages of the UKF during standard tracking while fully exploiting partial initializations. It achieves the highest track availability among the evaluated configurations (94.63%), with estimation errors equivalent to or lower than those of the Full Restart Heuristic on common states.

Representing the non-Gaussian distribution more accurately with particles does not improve these results. Since the partial phase is almost always limited to a single time step, the reset is already close to optimal on this dataset, while being considerably simpler. The UKF + Heuristic Reset is therefore retained as the reference UKF-based configuration.
