"""Run from the project root with python -m unittest discover -s test."""
from pathlib import Path
import unittest

import numpy as np
import pandas as pd
from sklearn.neighbors import KNeighborsClassifier
from sklearn.preprocessing import StandardScaler

from ml.train import CLEAR_MARGIN, K, RADIUS, RGB, accept_color, split


class ColorGateTest(unittest.TestCase):
    def test_red_yellow_and_unknown(self):
        path = Path(__file__).resolve().parents[1] / "ml" / "data.csv"
        df = pd.read_csv(path, header=None, names=["label", *RGB, "c"])
        # Replay the four-color configuration that produced the COM6 measurements.
        df = df[df.label.isin(RADIUS)].groupby("label").head(300).reset_index(drop=True)
        train = df[split(df) == "train"]
        classes, y = np.unique(train.label, return_inverse=True)
        nen = list(classes).index("nen")
        clear = train.c[y != nen]
        bounds = (clear.min() - CLEAR_MARGIN, clear.max() + CLEAR_MARGIN)
        inv = 1.0 / train[RGB].to_numpy()
        scaler = StandardScaler()
        z = scaler.fit_transform(inv / inv.sum(axis=1, keepdims=True))
        knn = KNeighborsClassifier(n_neighbors=K).fit(z, y)
        # COM6 yellow at the leading edge (mixed with belt), then centered.
        raw = np.array([[348, 453, 488, 133], [274, 357, 425, 109], [274, 357, 423, 110],
                        [332, 522, 463, 136], [332, 521, 462, 136], [332, 521, 463, 136],
                        [350, 350, 350, 120], [389, 410, 344, 126], [332, 522, 463, 50]])
        inv = 1.0 / raw[:, :3]
        query = scaler.transform(inv / inv.sum(axis=1, keepdims=True))
        pred = knn.predict(query)
        dist, idx = knn.kneighbors(query)
        keep = accept_color(query, z, y, pred, dist[:, -1], (y[idx] == pred[:, None]).all(axis=1),
                            np.array([RADIUS[c] for c in classes]), raw[:, 3], bounds, nen)
        self.assertEqual(np.where(keep, classes[pred], "-").tolist(),
                         ["-", "vang", "vang", "do", "do", "do", "-", "-", "-"])

    def test_ambiguous_match_rejected_even_if_all_five_agree(self):
        train = np.array([[0.0]] * K + [[0.5]])
        y = np.array([0] * K + [1])
        keep = accept_color(np.array([[0.20], [0.10]]), train, y, np.array([0, 0]),
                            np.array([0.20, 0.10]), np.array([True, True]), np.array([0.35, 0.35]),
                            np.array([136, 136]), (101, 152), 2)
        self.assertEqual(keep.tolist(), [False, True])
