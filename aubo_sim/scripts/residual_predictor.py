"""Small, offline-trained tanh MLP correcting causal RidgeVAR forecasts."""
from pathlib import Path

import numpy as np

from motion_models import RidgeVAR


class ResidualPredictor(RidgeVAR):
    def __init__(self, model_path):
        super().__init__()
        with np.load(Path(model_path), allow_pickle=False) as model:
            self.horizons = model['horizons'].copy()
            self.weights = [model[key].copy() for key in ('w1', 'b1', 'w2', 'b2')]
            self.feature_mean = model['feature_mean'].copy()
            self.feature_scale = model['feature_scale'].copy()
            self.blend = model['blend'].copy()
            expected_shapes = [(39,64),(64,),(64,15),(15,)]
            if (int(model['version']) != 1 or
                    any(value.shape != shape for value,shape in zip(self.weights,expected_shapes)) or
                    self.feature_mean.shape != (39,) or self.feature_scale.shape != (39,) or
                    self.blend.shape != (5,3) or self.horizons.shape != (5,)):
                raise ValueError('Unsupported residual model format')
            values = [*self.weights, self.blend, self.feature_mean, self.feature_scale, self.horizons]
            if not all(np.all(np.isfinite(value)) for value in values):
                raise ValueError('Nonfinite residual network weights')
            if (np.any(self.feature_scale<=0) or np.any(np.diff(self.horizons)<=0) or
                    self.horizons[0]<=0 or np.any((self.blend<0)|(self.blend>1))):
                raise ValueError('Invalid normalization or horizon grid')
        self.cache_key = None
        self.cache_corrections = None

    def feature(self, baseline):
        history = np.array([value for _, value in list(self.samples)[-self.lags:]])
        history = (history - self.last[1]) / self.scale
        delta = (baseline - self.last[1]) / self.scale
        return np.concatenate((history.ravel(), delta))

    def corrections(self):
        key = (self.last[0], self.fit_time)
        if key == self.cache_key:
            return self.cache_corrections
        features = np.array([self.feature(super(ResidualPredictor, self).predict(h))
                             for h in self.horizons])
        normalized = (features - self.feature_mean) / self.feature_scale
        normalized = np.clip(normalized, -8., 8.)
        w1, b1, w2, b2 = self.weights
        # A head per horizon avoids coupling unlike prediction lengths.
        outputs = np.tanh(normalized @ w1 + b1) @ w2 + b2
        outputs = outputs.reshape(len(self.horizons), len(self.horizons), 3)
        residual = np.array([outputs[i, i] for i in range(len(self.horizons))])
        self.cache_key = key
        self.cache_corrections = np.clip(residual, -.25, .25) * self.blend * self.scale
        return self.cache_corrections

    def predict(self, horizon):
        baseline = super().predict(horizon)
        if self.coef is None or horizon <= 0 or horizon > self.horizons[-1]:
            return baseline
        corrections = self.corrections()
        grid = np.r_[0., self.horizons]
        corrections = np.vstack((np.zeros(3), corrections))
        return baseline + np.array([np.interp(horizon, grid, corrections[:, axis])
                                    for axis in range(3)])
