"""Small online MLP for scalar residual prediction, without external dependencies.

This experimental model has no safety certification or stability guarantee.
"""
from __future__ import annotations

import math
import random
from collections.abc import Sequence


class ResidualMLP:
    """Two inputs, one tanh hidden layer and one bounded scalar output.

    Inputs must already be normalized to [-1, 1]. ``train`` performs one
    clipped-gradient SGD step on half squared error. Initial output is zero.
    """

    def __init__(self, *, seed: int = 0, hidden_size: int = 8) -> None:
        if type(seed) is not int:
            raise ValueError("seed must be an integer")
        if type(hidden_size) is not int or not 1 <= hidden_size <= 64:
            raise ValueError("hidden_size must be an integer between 1 and 64")
        rng = random.Random(seed)
        self._weights = [[rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5)] for _ in range(hidden_size)]
        self._hidden_bias = [rng.uniform(-0.5, 0.5) for _ in range(hidden_size)]
        self._output_weights = [0.0] * hidden_size
        self._output_bias = 0.0

    @staticmethod
    def _validate_inputs(inputs: Sequence[float]) -> None:
        if len(inputs) != 2 or any(not math.isfinite(x) or not -1.0 <= x <= 1.0 for x in inputs):
            raise ValueError("inputs must contain exactly two finite values in [-1, 1]")

    def _forward(self, inputs: Sequence[float]) -> tuple[list[float], float]:
        hidden = [math.tanh(w[0] * inputs[0] + w[1] * inputs[1] + b)
                  for w, b in zip(self._weights, self._hidden_bias)]
        raw = self._output_bias + sum(w * h for w, h in zip(self._output_weights, hidden))
        return hidden, max(-5.0, min(5.0, raw))

    def predict(self, inputs: Sequence[float]) -> float:
        self._validate_inputs(inputs)
        return self._forward(inputs)[1]

    def train(self, inputs: Sequence[float], target: float, *, learning_rate: float) -> float:
        """Update on one example; return its pre-update prediction.

        Clipped output uses a straight-through gradient, and individual gradient
        and parameter values are bounded for numerical robustness, not safety.
        """
        self._validate_inputs(inputs)
        if not math.isfinite(target) or not -5.0 <= target <= 5.0:
            raise ValueError("target must be finite and in [-5, 5]")
        if not math.isfinite(learning_rate) or not 0.0 < learning_rate <= 0.25:
            raise ValueError("learning_rate must be finite and in (0, 0.25]")
        hidden, prediction = self._forward(inputs)
        error = prediction - target

        def update(value: float, gradient: float) -> float:
            return max(-3.0, min(3.0, value - learning_rate * max(-1.0, min(1.0, gradient))))

        # Hidden gradients use output weights from before this SGD step.
        for i, h in enumerate(hidden):
            hidden_grad = error * self._output_weights[i] * (1.0 - h * h)
            for j in range(2):
                self._weights[i][j] = update(self._weights[i][j], hidden_grad * inputs[j])
            self._hidden_bias[i] = update(self._hidden_bias[i], hidden_grad)
            self._output_weights[i] = update(self._output_weights[i], error * h)
        self._output_bias = update(self._output_bias, error)
        return prediction
