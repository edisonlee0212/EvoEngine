"""Derived PARbar brightness for legacy tau plots; this is not a PPFD conversion."""

import numpy as np


def legacy_illumination_scalar(energy):
    # Preserve the former glm::dot float32 arithmetic for archived comparisons.
    r, g, b = (np.float32(getattr(energy, axis)) for axis in 'xyz')
    return float((r * np.float32(.2126) + g * np.float32(.7152)) + b * np.float32(.0722))
