# Benchmark 2 — Robust Partial Initialization with Restart

## 1. Objective

The objective of this benchmark is to investigate whether a restart mechanism can make partial initialization robust while preserving the estimation performance of the best two configurations of the standard EKF (full measurements and partial updates).

Benchmark 1 showed that partial updates can be successfully exploited, whereas partial initialization significantly degrades the tracking performance. This benchmark therefore evaluates a restart strategy designed to recover from unreliable partial initializations while preserving the benefits of partial measurements.

Two restart strategies were initially investigated:

- **Full Restart**, where the state is fully reinitialized from the available measurement.
- **Hybrid Restart**, where the measured position is reinitialized while the predicted velocity is preserved.

For both strategies, different restart thresholds, based on covariance matrices, are evaluated to identify an appropriate trade-off between availability and estimation accuracy.

---

## 2. Experimental Configurations

The benchmark uses the dataset and evaluation methodology defined in the benchmark README. Values are given as **mean / 95th percentile**.

### 2.1 Reference Configurations

The following configurations from Benchmark 1 are used as references:

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| Standard — Full Measurements | 92.98% | 1.70 / 4.96 | 2.55 / 8.46 | 9.09 / 34.65 | 8.81 / 21.99 |
| Standard — Partial Updates | 93.88% | 1.72 / 5.00 | 2.56 / 8.50 | 9.98 / 34.85 | 9.25 / 22.14 |
| Standard — Partial Init. + Partial Updates | 92.67% | 1.92 / 5.41 | 2.72 / 8.95 | 12.67 / 38.53 | 10.70 / 24.39 |

---

## 3. Global Evaluation of the Restart Strategy

### 3.1 Full Restart

The heuristic reset compares the trace of the predicted covariance matrix with that of the covariance obtained by reinitializing the filter with the new (full) measurement. If their ratio exceeds a predefined threshold, the filter is reset using the new measurement.

The Full Restart strategy was evaluated using several restart thresholds.

| Restart Threshold | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **1.2** | **94.33%** | **1.84 / 5.22** | **2.59 / 8.65** | 11.36 / 35.02 | 10.01 / 22.32 |
| **0.99** | 97.59% | 2.16 / 5.87 | 3.92 / 12.13 | 6.29 / 15.30 | 12.26 / 16.17 |
| **0.9** | 98.39% | 2.82 / 8.44 | 4.38 / 12.66 | 4.24 / 7.24 | 13.31 / 15.65 |

The results clearly demonstrate the trade-off introduced by the restart threshold.

With a threshold of **1.2**, the Full Restart significantly improves the global tracking performance compared with the standard Partial Init. + Partial Updates configuration. Track availability increases from **92.67% to 94.33%**, while both position and velocity errors are reduced.

More aggressive restart thresholds further increase availability. At **0.99**, availability reaches **97.59%**, while at **0.9** it reaches **98.39%**, close to the proportion of measurements containing usable information in the dataset.

However, this increased availability comes at the cost of progressively degraded position and velocity accuracy. The very low Mahalanobis errors obtained with the most aggressive thresholds should therefore not be interpreted as evidence of better overall tracking performance. The filter increasingly relies on measurement-driven resets and loses the temporal information provided by the EKF.

The threshold of **1.2** therefore appears to provide the most promising operational compromise: it substantially improves availability while preserving the benefits of temporal filtering.

Moreover, the availability gain achieved by exploiting partial initializations is **0.64 percentage points**, providing a useful quantitative reference for comparing the ability of other filtering approaches to exploit partial initialization, since, by its nature, this filter achieves the maximum possible availability gain from partial initialization. More precisely, this gain is measured between the Full Restart configuration without partial measurements and the Full Restart configuration exploiting partial initialization only.

The gain from partial update is the same as for the standard EKF (**0.90 percentage points**), since the 1.2 threshold is only reached for partial initialisation.

> **Note:** The restart threshold does not affect the results continuously. Since the decision depends on the discrete values encountered by the restart criterion, multiple threshold values can lead to exactly the same behavior. For example, thresholds of **1.1** and **1.2** produce identical results in the current evaluation.

---

### 3.2 Hybrid Restart

The Hybrid Restart strategy was evaluated to determine whether preserving the predicted velocity during a restart could provide a better compromise.

A representative configuration with a threshold of 1.0 is shown below.

| Restart Strategy | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
|---|---:|---:|---:|---:|---:|
| **Hybrid Restart — threshold 1.0** | 94.50% | 2.05 / 5.86 | 3.46 / 10.57 | 12.78 / 32.40 | 13.27 / 21.80 |

The Hybrid Restart does not provide a satisfactory trade-off: its slight availability gain over the Full Restart (94.50% versus 94.33%) comes with a strong degradation of the velocity error and NLL. Similar behavior is observed for the other tested thresholds: lower thresholds further degrade the estimation accuracy, while higher thresholds (e.g. 1.5) make the Hybrid Restart almost equivalent to the Full Restart, without providing any clear improvement.

This behavior is consistent with the role of the restart mechanism. A restart is triggered when the predicted state is considered unreliable. In such a situation, preserving the predicted velocity may retain an inaccurate representation of the target dynamics. Combining a newly measured position with an unreliable historical velocity can therefore lead to an inconsistent state.

The Hybrid Restart is consequently discarded in favor of the Full Restart strategy.

---

## 4. Benchmark Mode Comparison

The most promising configuration, **Restart — Partial Init. + Partial Updates with a restart threshold of 1.2**, is compared against the two relevant standard configurations using the common set of estimated states.

### 4.1 Comparison with Standard Full Measurements

| Configuration | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL |
|---|---:|---:|---:|---:|
| **Standard — Full Measurements** | 1.70 / 4.96 | 2.54 / 8.41 | 9.09 / 34.69 | 8.80 / 21.99 |
| **Restart — Partial Init. + Partial Updates** | 1.70 / 4.96 | 2.54 / 8.41 | 9.09 / 34.74 | 8.80 / 22.01 |

The Restart configuration achieves **virtually identical estimation performance** to the standard EKF using only complete measurements.

The difference is negligible across all evaluated metrics: the mean position and velocity errors are identical, while only the 95th percentiles of the Mahalanobis and NLL errors differ marginally.

This is a strong indication that the use of partial initialization and partial updates does not significantly degrade the tracking quality on states where complete measurements are available.

---

### 4.2 Comparison with Standard Partial Updates

| Configuration | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL |
|---|---:|---:|---:|---:|
| **Standard — Partial Updates** | 1.72 / 5.00 | 2.56 / 8.50 | 9.98 / 34.88 | 9.25 / 22.13 |
| **Restart — Partial Init. + Partial Updates** | 1.72 / 5.01 | 2.55 / 8.47 | 9.97 / 34.94 | 9.25 / 22.17 |

The Restart configuration also provides **essentially identical performance** to the standard configuration with partial updates.

The differences are negligible across all metrics, with the Restart configuration even showing marginally lower velocity errors and mean Mahalanobis error.

This result is particularly important because it shows that introducing partial initialization does **not introduce an additional performance penalty during the subsequent partial-update tracking process**.

The slight degradation observed in the global evaluation of the Restart configuration can therefore be primarily attributed to the more challenging partial-initialization cases themselves, rather than to a degradation of the subsequent tracking process.

---

## 5. Conclusions

The results demonstrate that the proposed **Full Restart strategy successfully stabilizes partial initialization while preserving the tracking performance of the standard EKF**.

A restart threshold of **1.2** provides the most convincing compromise in the current evaluation. It increases global track availability from **92.67% to 94.33%** compared with the standard Partial Init. + Partial Updates configuration, while also improving the global position and velocity errors.

More importantly, the Benchmark Mode results show that the Restart configuration achieves virtually the same estimation performance as both relevant standard configurations when evaluated on common states.

In particular:

- Compared with **Standard — Full Measurements**, the Restart configuration achieves almost identical estimation accuracy.
- Compared with **Standard — Partial Updates**, the Restart configuration also achieves essentially identical performance.
- The additional partial-initialization capability therefore does not appear to degrade the subsequent tracking performance.

These results provide strong evidence that the proposed restart mechanism successfully addresses the main weakness identified in Benchmark 1: **partial initialization can be exploited without significantly compromising the quality of the resulting track**.
