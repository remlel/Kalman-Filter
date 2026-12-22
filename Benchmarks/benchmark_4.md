# Benchmark 4 — Unscented Kalman Filter

## 1. Objective

The objective of this benchmark is to evaluate the performance of the Unscented Kalman Filter (UKF) and compare it with the standard Extended Kalman Filter (EKF) under the same tracking conditions.

The UKF follows the same general Kalman filtering pipeline as the EKF, but handles the nonlinear measurement model differently. Instead of explicitly computing a measurement Jacobian and locally linearizing the nonlinear transformation, the UKF propagates a set of sigma points through the nonlinear measurement function. The resulting transformed mean and covariance are then computed directly from the propagated sigma points, avoiding the first-order linearization and the associated approximations introduced by the EKF.

The objective is therefore to determine whether this more direct treatment of the nonlinear measurement model provides a measurable improvement in tracking accuracy and/or track availability and robustness.

The comparison is primarily performed against the standard EKF, since both filters implement the same Kalman filtering framework while differing mainly in their treatment of the nonlinear measurement model.

---

## 2. Experimental Configurations

The benchmark uses the same dataset and evaluation methodology as the previous benchmarks. Values are given as mean / 95th percentile.

The following configurations are used as references:

* Standard EKF without partial initialization and without partial updates.

* Standard EKF without partial initialization and with partial updates.

* Full Restart Heuristic (threshold 1.2) with partial initialization.

* Full Restart Heuristic (threshold 1.2) with partial initialization and partial updates.

The Full Restart Heuristic is included as a reference for the configuration handling partial initialization, using the previously selected reset threshold of 1.2.

> **Note on the UKF parameters:** The UKF is evaluated with standard, untuned Unscented Transform parameters (α = 10⁻³, β = 2, κ = 0). With such a small α, the sigma points are located very close to the mean (at about α·√n ≈ 0.0025 standard deviations), so the transform mainly captures the local behaviour of the measurement function around the predicted state. The UKF then behaves close to a linearization-based filter such as the EKF, with an additional second-order correction. The results of this benchmark should therefore be interpreted as those of a baseline UKF: tuning the Unscented Transform parameters, statically or adaptively, could improve its performance, in particular when the state uncertainty is large.

---

## 3. Global Evaluation of the UKF

### 3.1 Without Partial Initialization and Without Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error |        NLL Error |
| ------------- | -----------------: | -----------------: | -------------------: | ----------------: | ---------------: |
| **UKF**       |         **93.28%** |    **1.70 / 4.97** |      **2.57 / 8.52** |   **8.87 / 33.19** | **8.71 / 21.30** |
| Standard EKF  |             92.98% |        1.70 / 4.96 |          2.55 / 8.46 |      9.09 / 34.65 |     8.81 / 21.99 |

The UKF and standard EKF exhibit very similar overall tracking performance in this configuration.

Track availability is very close, with a 0.30 percentage-point difference in favour of the UKF. The mean position error is identical, while the velocity errors are marginally higher for the UKF.

The uncertainty-related metrics show a somewhat larger difference. The UKF achieves lower mean and 95th-percentile Mahalanobis and NLL errors, indicating that its estimates are slightly better aligned with their associated uncertainty.

However, the differences remain relatively small. These results therefore suggest that replacing the EKF linearization with the UKF sigma-point formulation does not fundamentally change the global tracking behaviour under complete measurements, although a modest improvement can be observed for several estimation metrics.

---

### 3.2 Without Partial Initialization and With Partial Updates

| Configuration | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error |         NLL Error |
| ------------- | -----------------: | -----------------: | -------------------: | ----------------: | ----------------: |
| **UKF**       |         **94.08%** |    **1.72 / 5.03** |      **2.57 / 8.55** |  **9.70 / 33.59** |  **9.13 / 21.52** |
| Standard EKF  |             93.88% |        1.72 / 5.00 |          2.56 / 8.50 |      9.98 / 34.85 |      9.25 / 22.14 |

With partial updates enabled, the UKF again obtains a slightly higher track availability (94.08% versus 93.88%).

The UKF also provides lower Mahalanobis and NLL errors than the standard EKF, while the position and velocity errors are identical or marginally higher.

The differences are again relatively limited, but the same general trend as in the previous configuration can be observed: the UKF maintains a similar or slightly higher track availability while producing slightly lower uncertainty-related errors.

---

### 3.3 With Partial Initialization and Without Partial Updates

| Configuration                | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error |         NLL Error |
| ---------------------------- | -----------------: | -----------------: | -------------------: | ----------------: | ----------------: |
| **UKF**                      |         **93.53%** |    **1.93 / 5.46** |      **2.74 / 9.05** | **11.24 / 37.06** |  **9.97 / 23.66** |
| Full Restart Heuristic (1.2) |             93.62% |        1.85 / 5.23 |          2.59 / 8.62 |     10.40 / 34.74 |      9.56 / 22.26 |

With partial initialization enabled, the UKF increases track availability from the corresponding baseline by only **0.25 percentage points**, which is substantially lower than the **0.64 and 0.63 percentage-point gains** achieved by the Full Restart Heuristic and the CMKF respectively. Since the latter corresponds to the maximum achievable gain in this configuration, the UKF therefore exploits only a limited fraction of the available partial initializations.

Despite the limited availability gain, the UKF maintains reasonable estimation accuracy when partial initialization is used. However, its errors remain consistently higher than those of the Full Restart Heuristic across all evaluated metrics, with the difference being particularly visible for velocity and the statistical metrics. This shows that the UKF not only exploits fewer partial initializations, but also provides less accurate estimates on the tracks that it successfully maintains.

---

### 3.4 With Partial Initialization and Partial Updates

| Configuration                | Track Availability | Position Error [m] | Velocity Error [m/s] | Mahalanobis Error |         NLL Error |
| ---------------------------- | -----------------: | -----------------: | -------------------: | ----------------: | ----------------: |
| **UKF**                      |         **94.14%** |    **1.91 / 5.43** |      **2.73 / 9.10** | **12.18 / 37.27** | **10.42 / 23.64** |
| Full Restart Heuristic (1.2) |             94.33% |        1.84 / 5.22 |          2.59 / 8.65 |     11.36 / 35.02 |     10.01 / 22.32 |

When partial initialization and partial updates are combined, the UKF achieves a track availability of 94.14%, compared with 94.33% for the Full Restart Heuristic, corresponding to a **0.19 percentage-point difference**.

This difference is consistent with the separate analyses of partial measurements. Without partial measurements, the UKF starts from a 0.30 percentage-point higher availability than the standard EKF on which the Full Restart Heuristic relies. Partial updates then produce a slightly lower gain for the UKF (0.80 versus 0.90 percentage points), while partial initialization results in a 0.39 percentage-point lower gain (0.25 versus 0.64 percentage points). The combined result therefore mainly reflects the limited exploitation of partial initialization by the UKF, which more than offsets its initial availability advantage.

The UKF nevertheless maintains relatively close estimation performance, although the Full Restart Heuristic achieves lower errors across all evaluated metrics. The main limitation of the UKF in this configuration is therefore its ability to exploit partial initialization, rather than the subsequent processing of partial updates.

---

## 4. Benchmark Mode Comparison

### 4.1 UKF vs Standard EKF with Complete Measurements

The UKF and standard EKF share **99.5% and 99.8% of their respective track lifetimes**, indicating an almost identical track survival behaviour.

| Filter           | Track survival |        Position error |            Velocity error |   Mahalanobis error |                NLL |
| ---------------- | -------------: | --------------------: | ------------------------: | ------------------: | -----------------: |
| **UKF**          |         18,657 | 1.69 m (95% < 4.91 m) | 2.54 m/s (95% < 8.36 m/s) |  8.78 (95% < 32.66) | 8.64 (95% < 21.01) |
| **Standard EKF** |         18,597 | 1.70 m (95% < 4.95 m) | 2.54 m/s (95% < 8.39 m/s) |  9.07 (95% < 34.56) | 8.79 (95% < 21.88) |

Overall, the two filters exhibit almost identical tracking performance in this configuration. The estimation errors are essentially unchanged between the two approaches, while the statistical metrics show only a slight difference in favour of the UKF.

This close agreement is consistent with the use of complete and relatively accurate measurements. Under these conditions, the nonlinear measurement processing of the UKF provides little practical advantage over the local linearization used by the EKF. 

---

### 4.2 UKF vs Full Restart Heuristic with Partial Initialization

The UKF and Full Restart Heuristic share **99.6% and 99.5% of their respective track lifetimes**, respectively.

| Filter                     | Track survival |        Position error |            Velocity error |   Mahalanobis error |                 NLL |
| -------------------------- | -------------: | --------------------: | ------------------------: | ------------------: | ------------------: |
| **UKF**                    |         18,705 | 1.92 m (95% < 5.38 m) | 2.71 m/s (95% < 8.92 m/s) | 11.12 (95% < 36.50) |  9.89 (95% < 23.28) |
| **Full Restart Heuristic** |         18,724 | 1.85 m (95% < 5.21 m) | 2.58 m/s (95% < 8.53 m/s) | 10.41 (95% < 34.74) |  9.55 (95% < 22.26) |

As seen previously, the Full Restart Heuristic achieves higher track availability than the UKF in this configuration. The benchmark shows that the difference in estimation performance is also consistent across all metrics, with the UKF showing higher position, velocity, Mahalanobis, and NLL errors. The degradation is moderate but clearly present, particularly for velocity and the statistical metrics.

The UKF is therefore able to handle partial initialization and maintain a high level of track availability, but it does so less effectively than the Full Restart Heuristic (and the CMKF). It both exploits fewer partial initializations and provides less accurate estimates on the tracks that it successfully maintains.

---

## 5. Final Interpretation and Conclusion

### 5.1 Summary of UKF Performance

The evaluation of the Unscented Kalman Filter yields a nuanced conclusion regarding its applicability to the radar tracking pipeline. Under nominal conditions with complete measurements, the UKF demonstrates a slight but measurable improvement over the standard EKF. By bypassing the first-order Taylor series approximation (Jacobian) and using the Unscented Transform (UT) to propagate sigma points, the UKF achieves marginally better statistical consistency (lower Mahalanobis and NLL errors) while maintaining equivalent or slightly higher track availability.

However, the UKF performs less effectively when confronted with partial initializations. While it performs slightly better than the standard EKF, the UKF only achieves a **0.25 percentage-point** gain in track availability. In contrast, the Full Restart Heuristic and the Converted Measurement Kalman Filter (CMKF) achieve gains of **0.64 and 0.63 percentage points** respectively. Furthermore, the UKF exhibits higher estimation errors on the tracks it manages to maintain compared to the reference heuristic model.

### 5.2 The Gaussian Limitation on Partial Initializations

The main limitation of the UKF with partial initialization lies in the assumptions underlying the Unscented Transform. The UT uses a deterministic set of sigma points to represent a probability distribution through its mean and covariance, with the standard formulation being designed for Gaussian distributions.

When a partial initialization occurs (e.g., missing azimuth and elevation), the true spatial uncertainty of the target is not Gaussian. Since the exact angles are unknown, the target can lie anywhere within the radar's field of view at the measured range, leading to a **uniform distribution** over a portion of a spherical shell.

When the UKF represents this strongly non-Gaussian uncertainty using only a mean and covariance, the resulting sigma points cannot accurately capture the actual shape of the distribution. After propagation through the nonlinear measurement function, the transformed distribution may therefore be poorly represented, potentially leading to an inaccurate predicted state, distorted covariance, and consequently less effective gating or Kalman gains.

<p align="center">
  <img src="../Upload/UKF_sigma_points.png" width="900">
</p>

<p align="center"><i>UKF after a partial initialization, on a scenario of the dataset. (a) With α = 10⁻³, the 13 sigma points all lie within 2.5 cm of the predicted state, at the center of the Gaussian approximation and 17.9 m away from the target: the Unscented Transform behaves as a linearization at the center of the distribution. Even with α = 1, the sigma points describe the Gaussian ellipsoid, not the spherical shell. (b) At the first complete measurement, the UKF update lies 3.3 m away from the target, with a posterior covariance much wider than the measurement uncertainty along the X axis.</i></p>

Conversely, the Full Restart Heuristic avoids this issue by discarding the previous state information when the uncertainty becomes excessive, while the CMKF addresses the problem differently by applying the appropriate processing directly in the measurement space before filtering.

### 5.3 Proposed Solutions and Future Work

Based on this benchmark, the models exhibit complementary strengths. The UKF provides a slight performance advantage under nominal complete-measurement conditions, while the Full Restart Heuristic is more effective at exploiting partial initializations and maintaining estimation quality under these degraded conditions.

Two main evolutionary paths can therefore be considered for the tracking architecture:

1. **The Hybrid Tracker (Immediate Implementation):**
   The most pragmatic and immediate solution is to combine the strengths of both approaches by implementing a **UKF with a Heuristic Reset**. Since the UKF shares the same general filtering architecture as the EKF, integrating the threshold-based Full Restart logic into the UKF pipeline would be relatively straightforward. This hybrid model could combine the slight accuracy gains provided by the UKF during standard tracking with the robustness of the heuristic reset when the state uncertainty becomes excessive.

2. **Custom Sigma-Point Distribution (Theoretical Evolution):**
   A more mathematically involved alternative would be to modify the generation of sigma points during partial initializations. Instead of relying exclusively on the standard Gaussian-based sigma-point distribution, the generation could be adapted to distinguish between observed and unobserved dimensions. Standard sigma points could be retained for the observable dimensions (range and radial velocity), while a deterministic set of points distributed across the unobserved dimensions (azimuth and elevation) could be used to better represent their uniform uncertainty. This would provide a richer representation of the actual uncertainty while remaining potentially less computationally expensive than a full particle-filter approach.

Ultimately, the UKF appears promising as part of a hybrid architecture rather than as a standalone solution for degraded measurements. Combining it with the Heuristic Reset is a direct and practical avenue for further investigation. In parallel, improving the CMKF transition model beyond the constant-velocity assumption could help relax its current gating limitations. A comparison between these approaches under equivalent gating conditions would also be necessary to determine their relative performance more rigorously.
