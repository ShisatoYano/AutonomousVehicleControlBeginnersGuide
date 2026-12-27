"""
Unit test of ParticleFilterLocalizer

Author: Adam Amzar , Gauransh Kumar Verma
"""

import sys
import numpy as np
import pytest
from pathlib import Path


sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/localization/particle_filter")
from particle_filter_localizer import ParticleFilterLocalizer


NUM_PARTICLES = 10
HEAVY_INDEX = 3

RESAMPLE_METHODS = ["_resample_multinomial", "_resample_systematic", "_resample_stratified"]


def create_localizer() -> ParticleFilterLocalizer:
    """
    Small filter whose particles can be told apart: particle i has the value i in every row
    """
    localizer = ParticleFilterLocalizer(num_particles=NUM_PARTICLES)
    localizer.particles = np.tile(np.arange(NUM_PARTICLES, dtype=float), (localizer.DIM_NUM, 1))
    return localizer


def set_one_heavy_particle(localizer: ParticleFilterLocalizer) -> None:
    localizer.weights = np.zeros(NUM_PARTICLES)
    localizer.weights[HEAVY_INDEX] = 1.0


def test_effective_sample_size_is_n_for_uniform_weights():
    localizer = create_localizer()
    localizer.weights = np.ones(NUM_PARTICLES) / NUM_PARTICLES

    assert localizer._compute_effective_sample_size() == pytest.approx(NUM_PARTICLES)


def test_effective_sample_size_is_one_when_one_particle_has_all_weight():
    localizer = create_localizer()
    set_one_heavy_particle(localizer)

    assert localizer._compute_effective_sample_size() == pytest.approx(1.0)


@pytest.mark.parametrize("method", RESAMPLE_METHODS)
def test_resampling_keeps_count_and_makes_weights_uniform(method: str):
    np.random.seed(0)
    localizer = create_localizer()
    localizer.weights = np.random.random(NUM_PARTICLES)
    localizer.weights /= np.sum(localizer.weights)

    getattr(localizer, method)()

    assert localizer.particles.shape == (localizer.DIM_NUM, NUM_PARTICLES)
    assert len(localizer.weights) == NUM_PARTICLES
    assert localizer.weights == pytest.approx(np.ones(NUM_PARTICLES) / NUM_PARTICLES)


@pytest.mark.parametrize("method", RESAMPLE_METHODS)
def test_resampling_copies_the_only_weighted_particle(method: str):
    np.random.seed(0)
    localizer = create_localizer()
    set_one_heavy_particle(localizer)

    getattr(localizer, method)()

    assert np.all(localizer.particles == HEAVY_INDEX)


@pytest.mark.parametrize("method", ["_resample_systematic", "_resample_stratified"])
def test_even_spacing_keeps_every_particle_once_for_uniform_weights(method: str):
    np.random.seed(0)
    localizer = create_localizer()
    localizer.weights = np.ones(NUM_PARTICLES) / NUM_PARTICLES

    getattr(localizer, method)()

    # One pointer per stratum, so with equal weights each particle is drawn exactly once
    assert sorted(localizer.particles[0]) == list(range(NUM_PARTICLES))


def test_low_variance_and_systematic_return_same_indices_with_same_seed():
    weights = np.array([0.4, 0.3, 0.1, 0.05, 0.05, 0.02, 0.02, 0.02, 0.02, 0.02])

    systematic = create_localizer()
    systematic.resampling_method = ParticleFilterLocalizer.RESAMPLE_SYSTEMATIC
    systematic.weights = weights.copy()

    low_variance = create_localizer()
    low_variance.resampling_method = ParticleFilterLocalizer.RESAMPLE_LOW_VARIANCE
    low_variance.weights = weights.copy()

    np.random.seed(42)
    systematic._resample()

    np.random.seed(42)
    low_variance._resample()

    assert systematic.weights == pytest.approx(np.ones(NUM_PARTICLES) / NUM_PARTICLES)
    assert low_variance.weights == pytest.approx(np.ones(NUM_PARTICLES) / NUM_PARTICLES)
    assert np.array_equal(low_variance.particles[0], systematic.particles[0])


def test_stratified_kth_particle_interval_overlaps_kth_stratum():
    weights = np.array([0.05, 0.05, 0.35, 0.02, 0.03, 0.25, 0.05, 0.10, 0.05, 0.05])
    cumsum = np.cumsum(weights)

    for seed in range(5):
        np.random.seed(seed)
        localizer = create_localizer()
        localizer.resampling_method = ParticleFilterLocalizer.RESAMPLE_STRATIFIED
        localizer.weights = weights.copy()

        localizer._resample()

        assert localizer.weights == pytest.approx(np.ones(NUM_PARTICLES) / NUM_PARTICLES)
        selected_indices = localizer.particles[0].astype(int)
        for k, idx in enumerate(selected_indices):
            interval_low = 0.0 if idx == 0 else cumsum[idx - 1]
            interval_high = cumsum[idx]
            stratum_low = k / NUM_PARTICLES
            stratum_high = (k + 1) / NUM_PARTICLES
            assert interval_low < stratum_high
            assert interval_high >= stratum_low


def test_compute_weights_from_gnss_observation():
    localizer = ParticleFilterLocalizer(
        num_particles=2, obsrv_x_noise=1.0, obsrv_y_noise=2.0
    )
    localizer.particles = np.array([
        [2.0, 0.0],
        [0.0, 2.0],
        [0.0, 0.0],
        [0.0, 0.0],
    ])
    localizer.weights = np.array([0.5, 0.5])
    obsrv_z = np.array([[0.0], [0.0]])

    localizer._compute_weights(obsrv_z)

    expected_0 = np.exp(-2.0) / (np.exp(-2.0) + np.exp(-0.5))
    expected_1 = np.exp(-0.5) / (np.exp(-2.0) + np.exp(-0.5))
    assert localizer.weights == pytest.approx([expected_0, expected_1])


def test_estimate_state_averages_yaw_as_direction():
    localizer = ParticleFilterLocalizer(
        num_particles=2, obsrv_x_noise=1.0, obsrv_y_noise=2.0
    )
    localizer.particles = np.array([
        [1.0, 3.0],
        [0.0, 0.0],
        [3.0, -3.0],
        [2.0, 4.0],
    ])
    localizer.weights = np.array([0.5, 0.5])

    est = localizer._estimate_state()

    assert est[0, 0] == pytest.approx(2.0)
    assert est[1, 0] == pytest.approx(0.0)
    assert abs(est[2, 0]) == pytest.approx(np.pi)
    assert est[3, 0] == pytest.approx(3.0)


def test_predict_without_noise():
    localizer = ParticleFilterLocalizer(num_particles=2, accel_noise=0.0, yaw_rate_noise=0.0)
    localizer.particles = np.array([
        [0.0 , 1.0],
        [0.0 , 1.0],
        [0.0 , np.pi/2],
        [2.0 ,2.0],
    ])

    localizer._predict_particles(np.array([[1.0], [0.5]]), 1.0)

    expected = np.array([
        [2.5 ,1.0],
        [0 ,3.5],
        [0.5  ,np.pi/2 + 0.5],
        [3.0 ,3.0],
    ])

    assert localizer.particles == pytest.approx(expected)

def test_predict_with_noise():
    np.random.seed(0)
    localizer = ParticleFilterLocalizer(num_particles=1000, accel_noise=0.5, yaw_rate_noise=10.0)
    localizer.particles = np.zeros((4, 1000))
    localizer._predict_particles(np.zeros((2, 1)), 1.0)

    assert np.std(localizer.particles[3]) == pytest.approx(0.5 ,rel=0.1)
    assert np.std(localizer.particles[2]) == pytest.approx(np.deg2rad(10.0), rel=0.1)