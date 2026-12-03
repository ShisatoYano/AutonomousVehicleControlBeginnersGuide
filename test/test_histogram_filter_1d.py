"""
Test of 1 dimensional histogram filter

Author: Bitan Karak
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/localization/histogram_filter_1d")
import histogram_filter_1d


def test_simulation():
    histogram_filter_1d.show_plot = False

    assert histogram_filter_1d.main()


def test_belief_sums_to_one_after_update():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=10.0, cell_size_m=0.1,
                                               interval_sec=0.1, velocity_noise_std_mps=0.5)

    hf.predict(1.0)
    hf.update(hf.door_likelihood(True, [3.0, 7.0], 1.0, 0.8))

    assert np.sum(hf.belief) == pytest.approx(1.0)


def test_belief_has_one_peak_per_door_after_first_door():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=10.0, cell_size_m=0.1,
                                               interval_sec=0.1, velocity_noise_std_mps=0.5)

    hf.update(hf.door_likelihood(True, [3.0, 7.0], 1.0, 0.8))

    at_door = histogram_filter_1d.is_at_door(hf.cell_centers_m, [3.0, 7.0], 1.0)
    # door cells are 0.8 / 0.2 = 4 times as likely as the others, and both doors equally
    assert np.max(hf.belief[at_door]) == pytest.approx(4.0 * np.max(hf.belief[~at_door]))
    left_door = hf.cell_centers_m < 5.0
    assert np.sum(hf.belief[at_door & left_door]) == pytest.approx(np.sum(hf.belief[at_door & ~left_door]))


def test_predict_shifts_belief_by_motion():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=10.0, cell_size_m=0.1,
                                               interval_sec=1.0, velocity_noise_std_mps=0.0)
    hf.belief = np.zeros_like(hf.belief)
    hf.belief[20] = 1.0  # cell centered at 2.05 m

    hf.predict(1.0)  # move 1 m = 10 cells, without noise

    assert np.argmax(hf.belief) == 30
    assert np.sum(hf.belief) == pytest.approx(1.0)


def test_predict_keeps_shape_when_kernel_is_longer_than_grid():
    # 1 m line of 10 cells; moving 2 m in one step needs a kernel of more than 10 cells
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=1.0, cell_size_m=0.1,
                                               interval_sec=1.0, velocity_noise_std_mps=0.5)

    hf.predict(2.0)

    assert hf.belief.shape == (10,)
    assert np.sum(hf.belief) == pytest.approx(1.0)


def test_predict_resets_to_uniform_when_all_mass_leaves_the_line():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=1.0, cell_size_m=0.1,
                                               interval_sec=1.0, velocity_noise_std_mps=0.0)

    hf.predict(100.0)  # every cell moves 100 m past the end

    assert np.all(np.isfinite(hf.belief))
    assert np.allclose(hf.belief, 0.1)


def test_update_keeps_belief_when_observation_is_impossible():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=10.0, cell_size_m=0.1,
                                               interval_sec=0.1, velocity_noise_std_mps=0.5)
    before = hf.belief.copy()

    hf.update(np.zeros_like(hf.belief))

    assert np.array_equal(hf.belief, before)


def test_position_likelihood_rejects_zero_noise():
    hf = histogram_filter_1d.HistogramFilter1d(world_length_m=10.0, cell_size_m=0.1,
                                               interval_sec=0.1, velocity_noise_std_mps=0.5)

    with pytest.raises(ValueError):
        hf.position_likelihood(5.0, 0.0)


def test_door_scenario_ends_with_one_peak_at_true_position():
    np.random.seed(42)

    hf, beliefs, true_positions = histogram_filter_1d.run_door_scenario()

    last = histogram_filter_1d.SNAPSHOT_TIMES_SEC[-1]
    peak_m = hf.cell_centers_m[np.argmax(beliefs[last])]
    assert abs(peak_m - true_positions[last]) < 0.5
    for belief in beliefs.values():
        assert np.sum(belief) == pytest.approx(1.0)


def test_comparison_scenario_agrees_with_kalman_filter():
    np.random.seed(42)

    hf, kf_x_m, kf_p_m2, true_pos_m = histogram_filter_1d.run_comparison_scenario()

    hf_mean_m = np.sum(hf.cell_centers_m * hf.belief)
    hf_var_m2 = np.sum((hf.cell_centers_m - hf_mean_m) ** 2 * hf.belief)
    assert hf_mean_m == pytest.approx(kf_x_m, abs=0.05)
    assert hf_var_m2 == pytest.approx(kf_p_m2, rel=0.2)
    assert abs(kf_x_m - true_pos_m) < 1.0
