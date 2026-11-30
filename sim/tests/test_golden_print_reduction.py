"""Golden test: reproduce one published number.

Published value : 97 % reduction in mean nozzle (TCP) position error while
                  printing, compensated vs. uncompensated.
Source          : Jonckers, Tauscher, Thakur & Maywald, "Additive
                  Manufacturing of Large Structures Using Free-Flying
                  Satellites", Frontiers in Space Technologies 3 (2022).
Figure / table  : Sec. 5.3: the algorithm "reduced the mean and maximum
                  errors during printing by 97 and 95%, respectively"
                  (8.42 mm -> 0.27 mm mean, Sec. 5.1).
Conditions      : the Sec. 5.1 110 mm element, printing (nozzle friction on),
                  closed-loop station keeping, seed 0, default SimConfig.
Tolerance       : TOL = 0.01 (one percentage point, absolute). Why: the paper
                  gives the reduction as a whole percentage, so it only
                  pins 96.5-97.5 % (+-0.5 in the last digit). Nozzle friction
                  and the PID gains are unpublished and were calibrated, which
                  can move the result a little more; seeds 0-3 gave
                  97.13-97.21 %, a spread of 0.1 point. One point covers the
                  rounding plus the calibration with margin, and is still
                  tight enough to fail if compensation got even slightly
                  worse (e.g. 95 %).

The existing test_paper_results.py checks the same ratio at abs=0.05; this
one is the tighter golden version, run on every push.
"""

from ffam.experiments import dry_run_trajectory
from ffam.params import MEAN_ERROR_REDUCTION_PRINT, SimConfig
from ffam.simulator import simulate_print

PUBLISHED = MEAN_ERROR_REDUCTION_PRINT  # 0.97, Sec. 5.3
TOL = 0.01  # one percentage point; reason in the docstring above


def test_print_mean_error_reduction_matches_paper():
    trajectory = dry_run_trajectory()
    config = SimConfig(seed=0)
    stats = {
        compensate: simulate_print(trajectory, compensate=compensate,
                                   printing=True, config=config).stats()
        for compensate in (False, True)
    }
    value = 1.0 - stats[True]["mean_mm"] / stats[False]["mean_mm"]
    assert abs(value - PUBLISHED) <= TOL, (
        f"got {value:.4f}, paper says {PUBLISHED} +- {TOL}"
    )
