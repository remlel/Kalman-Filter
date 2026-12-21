# Benchmark 6 — Iterated Extended Kalman Filter

## 1. Objective

Benchmark 1 attributed the poor handling of partial initialization by the standard EKF to its single linearization: after a partial initialization, the predicted state can be far from the true state, and the Jacobian evaluated at this point no longer represents the measurement function over the region where the target actually is.

The Iterated Extended Kalman Filter (IEKF) addresses this limitation directly. Its measurement update is repeated several times, the measurement function being re-linearized at each iteration around the improved estimate. Each iteration is a Gauss-Newton step on the Maximum A Posteriori (MAP) cost, so that the linearization point progressively moves toward the most probable state given both the prediction and the measurement.

The IEKF also uses a two-stage gating: a permissive entry gate (99.9%) evaluated at the predicted state, which only removes gross outliers, followed by the nominal gate (95%) evaluated on the innovation of the last iteration.

The objective of this benchmark is to determine whether the IEKF improves the estimation accuracy of the EKF, and whether it is able to exploit partial initializations without any additional mechanism.

---

## 2. Experimental Configurations

The benchmark uses the same dataset and evaluation methodology as the previous benchmarks. Values are given as mean / 95th percentile.

The IEKF uses at most **3 iterations**, with an early stop when the position step between two iterations is below 1 cm.

The following configurations are used as references:

* Standard EKF (Benchmark 1).
* UKF (Benchmark 4).
* UKF + Heuristic Reset, the best configuration so far (Benchmark 5).

---

## 3. Global Evaluation of the IEKF

### 3.1 Without Partial Measurements

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| **IEKF** | **93.19%** | **1.69 / 4.96** | **2.55 / 8.38** | **8.83 / 32.44** | **8.67 / 21.00** |
| Standard EKF | 92.98% | 1.70 / 4.96 | 2.55 / 8.46 | 9.09 / 34.65 | 8.81 / 21.99 |
| UKF | 93.28% | 1.70 / 4.97 | 2.57 / 8.52 | 8.87 / 33.19 | 8.71 / 21.30 |

With complete measurements, the IEKF improves on the standard EKF for all metrics (the 95th-percentile position error being unchanged), the improvement being mostly visible on the 95th-percentile velocity error and on the uncertainty-related metrics. Its performance is very close to that of the UKF: slightly lower availability, but slightly lower velocity, Mahalanobis and NLL errors.

Two diagnostic runs help to interpret these results:

* **Number of iterations:** with a single iteration, the IEKF reproduces exactly the results of the standard EKF, as expected. With 2, 3 or 5 iterations, the results are almost identical: the re-linearization converges after one additional iteration.
* **Entry gate:** with an entry gate at 95% instead of 99.9%, the availability falls back to that of the EKF (92.99%), while the accuracy improvement is preserved (Mahalanobis error of 8.75). The availability gain therefore comes from the two-stage gating, which accepts measurements rejected by a single linearization at the predicted state, while the accuracy gain comes from the iterations.

---

### 3.2 Exploitation of Partial Measurements

| Filter | No Partial Measurements | Partial Update Gain | Partial Initialization Gain | Both |
| --- | ---: | ---: | ---: | ---: |
| **IEKF** | **93.19%** | **+0.84 pt** | **+0.58 pt** | **94.43%** |
| Standard EKF | 92.98% | +0.90 pt | −1.06 pt | 92.67% |
| UKF | 93.28% | +0.80 pt | +0.25 pt | 94.14% |
| UKF + Heuristic Reset | 93.34% | +0.83 pt | +0.63 pt | 94.63% |

Partial updates are exploited as by the other filters.

The main result concerns partial initialization. Where the standard EKF loses 1.06 percentage points and the UKF only gains 0.25, the IEKF gains **0.58 percentage points**, close to the maximum gain of 0.64 percentage points, **without any reset mechanism**. With an entry gate at 95%, the IEKF still reaches 94.33% with partial initialization and partial updates: this capability comes from the iterations, not from the permissive entry gate.

---

### 3.3 With Partial Initialization and Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error | NLL Error |
| --- | ---: | ---: | ---: | ---: | ---: |
| **IEKF** | **94.43%** | **1.84 / 5.28** | **2.61 / 8.66** | **11.16 / 33.26** | **9.90 / 21.57** |
| UKF + Heuristic Reset | 94.63% | 1.84 / 5.26 | 2.61 / 8.75 | 11.07 / 33.78 | 9.88 / 21.87 |
| Standard EKF | 92.67% | 1.92 / 5.41 | 2.72 / 8.95 | 12.67 / 38.53 | 10.70 / 24.39 |

The IEKF reaches a performance very close to that of the UKF + Heuristic Reset: identical mean errors, with a slightly lower availability (0.20 percentage points), consistent with its slightly lower partial-initialization gain.

---

## 4. Benchmark Mode Comparison

| Comparison | Shared lifetime | Filter | Position error | Velocity error | Mahalanobis error | NLL |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| No partial measurements | 99.5% / 99.8% | **IEKF** | 1.68 / 4.92 | 2.53 / 8.26 | 8.74 / 31.89 | 8.62 / 20.71 |
| | | Standard EKF | 1.69 / 4.94 | 2.54 / 8.36 | 9.04 / 34.31 | 8.77 / 21.78 |
| Partial initialization | 97.6% / 99.6% | **IEKF** | 1.83 / 5.15 | 2.54 / 8.24 | 10.09 / 31.75 | 9.34 / 20.85 |
| | | Standard EKF | 1.95 / 5.54 | 2.71 / 8.75 | 11.65 / 39.02 | 10.20 / 24.72 |
| Partial initialization and updates | 99.9% / 99.7% | **IEKF** | 1.84 / 5.27 | 2.61 / 8.64 | 11.16 / 33.26 | 9.89 / 21.57 |
| | | UKF + Heuristic Reset | 1.83 / 5.19 | 2.59 / 8.61 | 10.99 / 33.18 | 9.83 / 21.54 |

On common states, the IEKF is better than the standard EKF on every metric, slightly with complete measurements and clearly with partial initialization. The standard EKF does not only lose partially initialized tracks: it also keeps degraded estimates on those it maintains, which the IEKF avoids.

Compared with the UKF + Heuristic Reset, the two filters are almost equivalent, the UKF + Heuristic Reset being marginally better on all metrics, mostly on the 95th-percentile position error (5.19 m versus 5.27 m).

---

## 5. Interpretation and Conclusion

The IEKF handles partial initialization for the reason identified in Benchmark 1. When the first complete measurement arrives after a partial initialization, the prior covariance is very large: the MAP estimate is therefore almost entirely determined by the measurement. The EKF linearizes the measurement function at the predicted state, at the center of the uniform distribution, far from the target. The IEKF moves its linearization point toward the MAP estimate, i.e. close to the measured position, where the linearization becomes accurate. The update thus converges to a state consistent with the measurement: the IEKF performs a "natural reset", in the same way as the CMKF, which places the approximation on the measurement side.

The IEKF is therefore the first filter of this study that handles both nominal tracking and partial initialization with a **single mechanism**, without heuristic reset nor dedicated initialization phase:

* compared with the EKF, it improves the accuracy and statistical consistency, and turns partial initialization from a degradation (−1.06 points) into a gain (+0.58 points);
* compared with the UKF + Heuristic Reset, it reaches almost the same performance, the remaining availability difference (0.20 percentage points) coming from the slightly incomplete exploitation of partial initializations.

This remaining gap could be closed with a Heuristic Reset or a particle initialization, as done for the UKF in Benchmark 5. Given its small size, these mechanisms were not implemented for the IEKF. The computational cost of the IEKF remains moderate: since the re-linearization converges after one additional iteration, 2 iterations are sufficient on this dataset.
