"""Hand-written LSTM equations matching the MATLAB replay implementation."""

import math


def sigmoid(value):
    value = float(value)
    if value >= 0.0:
        z = math.exp(-value)
        return 1.0 / (1.0 + z)
    z = math.exp(value)
    return z / (1.0 + z)


def _matvec(matrix, vector):
    if len(matrix) == 0:
        return []
    if len(matrix[0]) != len(vector):
        raise ValueError("matrix/vector dimensions do not match")
    return [sum(float(a) * float(b) for a, b in zip(row, vector)) for row in matrix]


def _add(left, right):
    return [float(a) + float(b) for a, b in zip(left, right)]


def lstm_step(x, h_prev, c_prev, Wf, bf, Wi, bi, Wc, bc, Wo, bo):
    """Return ``(h,c)`` using exactly the MATLAB gate ordering."""
    z = [float(value) for value in x] + [float(value) for value in h_prev]
    f = [sigmoid(value) for value in _add(_matvec(Wf, z), bf)]
    i_gate = [sigmoid(value) for value in _add(_matvec(Wi, z), bi)]
    candidate = [math.tanh(value) for value in _add(_matvec(Wc, z), bc)]
    c = [a * old + b * cand for a, old, b, cand in zip(f, c_prev, i_gate, candidate)]
    o = [sigmoid(value) for value in _add(_matvec(Wo, z), bo)]
    h = [gate * math.tanh(cell) for gate, cell in zip(o, c)]
    return h, c


class LSTMResidual:
    """Fixed recurrent weights plus MATLAB-style adaptive output layer."""

    def __init__(self, parameters):
        required = ("Wf", "bf", "Wi", "bi", "Wc", "bc", "Wo", "bo")
        missing = [name for name in required if name not in parameters]
        if missing:
            raise ValueError("fixed MATLAB LSTM weights missing: %s" % ", ".join(missing))
        self.Wf = parameters["Wf"]
        self.bf = parameters["bf"]
        self.Wi = parameters["Wi"]
        self.bi = parameters["bi"]
        self.Wc = parameters["Wc"]
        self.bc = parameters["bc"]
        self.Wo = parameters["Wo"]
        self.bo = parameters["bo"]
        self.hidden_size = len(self.bf)
        self.h = [0.0] * self.hidden_size
        self.c = [0.0] * self.hidden_size
        self.Wout = parameters.get("Wout", [[0.0] * self.hidden_size for _ in range(3)])
        self.eta = float(parameters.get("etaW", 0.20))
        self.sigma = float(parameters.get("sigmaW", 0.010))
        self.output_limit = tuple(parameters.get("lstm_limit", (4.0, 0.4, 0.4)))

    def step(self, features, target, dt):
        self.h, self.c = lstm_step(
            features, self.h, self.c,
            self.Wf, self.bf, self.Wi, self.bi,
            self.Wc, self.bc, self.Wo, self.bo,
        )
        prediction = _matvec(self.Wout, self.h)
        residual = tuple(
            max(-abs(limit), min(abs(limit), value))
            for value, limit in zip(prediction, self.output_limit)
        )
        error = [float(y) - float(yhat) for y, yhat in zip(target, prediction)]
        next_wout = []
        for row, err in zip(self.Wout, error):
            next_wout.append([
                float(old) + float(dt) * (self.eta * err * h - self.sigma * old)
                for old, h in zip(row, self.h)
            ])
        self.Wout = next_wout
        return residual
