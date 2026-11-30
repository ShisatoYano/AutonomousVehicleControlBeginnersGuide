"""
Unit test of ParticleFilterLocalizer

Author: Adam Amzar
"""

import sys
import numpy as np
import pytest
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/localization/particle_filter")
from particle_filter_localizer import ParticleFilterLocalizer


NUM_PARTICLES = 10
HEAVY_INDEX = 3

RESAMPLE_METHODS = ["_resample_multinomial", "_resample_systematic", "_resample_low_variance"]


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


@pytest.mark.parametrize("method", ["_resample_systematic", "_resample_low_variance"])
def test_even_spacing_keeps_every_particle_once_for_uniform_weights(method: str):
    np.random.seed(0)
    localizer = create_localizer()
    localizer.weights = np.ones(NUM_PARTICLES) / NUM_PARTICLES

    getattr(localizer, method)()

    # One pointer per stratum, so with equal weights each particle is drawn exactly once
    assert sorted(localizer.particles[0]) == list(range(NUM_PARTICLES))
