"""joint_rates tem de resistir à oscilação dos carimbos de um /joint_states a 1 kHz."""

import numpy as np

from lite6_challenge.analyze import joint_rates


def test_rates_with_repeated_and_late_stamps():
    t = np.arange(0.0, 1.0, 0.001)
    q = np.column_stack([0.5 * t, -0.2 * t, np.zeros_like(t)])
    stamps = t.copy()
    stamps[100] = stamps[99]           # carimbo repetido
    stamps[300:303] = stamps[300]      # três amostras com o mesmo carimbo
    rates = joint_rates(stamps, q)
    assert np.all(np.isfinite(rates))
    inner = slice(20, -20)
    assert np.allclose(rates[inner, 0], 0.5, atol=0.03)
    assert np.allclose(rates[inner, 1], -0.2, atol=0.015)
    assert np.allclose(rates[:, 2], 0.0)


def test_rates_of_too_few_samples_are_zero():
    assert np.all(joint_rates([0.0, 0.0], [[1.0] * 6, [2.0] * 6]) == 0)
