# Chapter 6: Localization: Knowing Where You Are

```{note}
This chapter is being written. Section 6.2 has its theory; its code walkthrough, experiments and exercises are planned. The other sections are planned.
```

Vehicle localization in Python with the Kalman filter, the extended Kalman filter (EKF), the unscented Kalman filter (UKF) and the particle filter. Estimate the vehicle's pose from noisy inputs and GNSS with these Bayes filters, using the motion model of [Chapter 3](/doc/vehicle_model/index.md) with noise. Then give the controller the estimate instead of the true state, and see how the tracking changes.

## Sections

- 6.1 The Kalman Filter in One Dimension: [`kalman_filter_1d`](/src/simulations/localization/kalman_filter_1d)
- [6.2 Extended Kalman Filter (EKF)](/doc/localization/extended_kalman_filter.md): [`extended_kalman_filter_localization`](/src/simulations/localization/extended_kalman_filter_localization)
- 6.3 Unscented Kalman Filter (UKF): [`unscented_kalman_filter_localization`](/src/simulations/localization/unscented_kalman_filter_localization)
- 6.4 Particle Filter: [`particle_filter_localization`](/src/simulations/localization/particle_filter_localization)
- 6.5 Comparing the Filters: [`ekf_vs_ukf_comparison`](/src/simulations/localization/ekf_vs_ukf_comparison), [`ekf_ukf_pf_comparison`](/src/simulations/localization/ekf_ukf_pf_comparison)
- 6.6 (Planned) EKF SLAM, [#64](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/64)
- 6.7 Scan matching odometry with ICP: [`icp_scan_matching`](/src/simulations/localization/icp_scan_matching)

## The system so far

The controller uses the estimated pose instead of the true state.

Shown today by `extended_kalman_filter_localization`.

## Before this chapter

[Chapter 4](/doc/path_tracking/index.md), [Chapter 5](/doc/sensors/index.md), Math background: probability.
