"""
localization_checks.py

Author: Adam Amzar

Checks shared by the localization simulation tests.
"""

import numpy as np


def calculate_rmse(estimated: list[float], true: list[float]) -> float:
    """
    Root mean square error between an estimated and a true history of the same quantity
    estimated: Estimated value at each time
    true: True value at each time, in the same unit
    Return: RMSE in the unit of the inputs
    """

    return float(np.sqrt(np.mean((np.array(estimated) - np.array(true)) ** 2)))
