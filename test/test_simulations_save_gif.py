"""
test_simulations_save_gif.py

Test that the VFH and rear wheel feedback simulations write their committed GIF with --save-gif

Author: vasco-branco06
"""

from pathlib import Path
from types import ModuleType
import sys
import pytest

test_dir = str(Path(__file__).absolute().parent)
sys.path.append(test_dir + "/../src/components/visualization")
sys.path.append(test_dir + "/../src/simulations/mapping/vfh_polar_histogram_construction")
sys.path.append(test_dir + "/../src/simulations/path_tracking/rear_wheel_feedback_tracking")
import global_xy_visualizer
from time_parameters import TimeParameters
import vfh_polar_histogram_construction
import rear_wheel_feedback_tracking


SIMULATIONS = [
    pytest.param(vfh_polar_histogram_construction, id="vfh_polar_histogram_construction"),
    pytest.param(rear_wheel_feedback_tracking, id="rear_wheel_feedback_tracking"),
]

# the GIF committed next to each script
GIF_NAMES = {
    "vfh_polar_histogram_construction": "vfh_polar_histogram_construction_demo.gif",
    "rear_wheel_feedback_tracking": "rear_wheel_feedback_tracking.gif",
}

# the simulated time of each script
SPAN_SECS = {
    "vfh_polar_histogram_construction": 20,
    "rear_wheel_feedback_tracking": 25,
}


def run_main(monkeypatch: pytest.MonkeyPatch, simulation: ModuleType, argv: list[str]) -> tuple[list, list, list]:
    """
    Runs main() of the simulation without drawing frames and without writing a file

    Returns what was saved, how often the window was shown and the arguments of the animation
    """
    saved = []
    shown = []
    animations = []

    class FakeAnimation:
        def save(self, *args, **kwargs) -> None:
            saved.append(args)

    def fake_animation(*args, **kwargs) -> FakeAnimation:
        animations.append(kwargs)
        return FakeAnimation()

    monkeypatch.setattr(global_xy_visualizer.anm, "FuncAnimation", fake_animation)
    monkeypatch.setattr(global_xy_visualizer.plt, "show", lambda: shown.append(True))
    monkeypatch.setattr(sys, "argv", argv)
    # other tests set show_plot to False for good, so set it here again
    monkeypatch.setattr(simulation, "show_plot", True)

    simulation.main()

    return saved, shown, animations


@pytest.mark.parametrize("simulation", SIMULATIONS)
def test_save_gif_writes_the_committed_gif(monkeypatch: pytest.MonkeyPatch, simulation: ModuleType) -> None:
    committed_gif = (Path(simulation.__file__).absolute().parent / GIF_NAMES[simulation.__name__]).resolve()
    assert committed_gif.is_file()

    saved, shown, _ = run_main(monkeypatch, simulation, ["pytest", "--save-gif"])

    # the GIF is written to the committed file, and the window is not opened
    assert [Path(args[0]).resolve() for args in saved] == [committed_gif]
    assert shown == []


@pytest.mark.parametrize("simulation", SIMULATIONS)
def test_without_save_gif_shows_the_window(monkeypatch: pytest.MonkeyPatch, simulation: ModuleType) -> None:
    saved, shown, _ = run_main(monkeypatch, simulation, ["pytest"])

    # without --save-gif the simulation behaves as before: the window is opened, no file is written
    assert shown == [True]
    assert saved == []


@pytest.mark.parametrize("simulation", SIMULATIONS)
def test_simulated_time_is_kept(monkeypatch: pytest.MonkeyPatch, simulation: ModuleType) -> None:
    _, _, animations = run_main(monkeypatch, simulation, ["pytest"])

    # the number of frames follows the simulated time of the script
    expected_frames = TimeParameters(span_sec=SPAN_SECS[simulation.__name__]).get_frame_num()
    assert [a["frames"] for a in animations] == [expected_frames]
