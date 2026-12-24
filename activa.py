"""Política supervisada de elección del punto de escucha desde dos observaciones."""

import numpy as np

from evaluar import escribir
from protocolo import ROOT
from silencio import DIR

PESOS = ROOT / "pesos/activa.npz"


def sensor(x, y, fuente, lado, potencia, rng, ruido=1.0):
    dx, dy = fuente - x, lado - y
    rumbo = np.arctan2(dx, dy) + rng.normal(0, 0.022 * ruido, np.shape(dx))
    nivel = np.log(potencia / (dx**2 + dy**2)) + rng.normal(
        0, 0.055 * ruido, np.shape(dx)
    )
    return x, y, rumbo, nivel


def rasgos(a, b):
    return np.stack((a[2], b[2], b[0] - a[0], a[1], b[1], b[3] - a[3]), axis=-1)


class Activa:
    def __init__(self, ruta=PESOS):
        with np.load(ruta) as z:
            self.w, self.bias, self.beta = z["w"], z["bias"], z["beta"]

    def __call__(self, a, b):
        return np.tanh(rasgos(a, b) @ self.w + self.bias) @ self.beta


def lote(n, rng, ruido=1.0):
    x = rng.uniform(-0.05, 1.3, n)
    fuente = x + rng.uniform(0.78, 2.9, n)
    lado = rng.uniform(0.85, 1.35, n)
    potencia = rng.uniform(0.5, 2, n)
    a = sensor(x, rng.uniform(-0.1, 0.1, n), fuente, lado, potencia, rng, ruido)
    b = sensor(
        x + rng.uniform(0.35, 0.68, n),
        rng.uniform(-0.1, 0.1, n),
        fuente,
        lado,
        potencia,
        rng,
        ruido,
    )
    return rasgos(a, b), fuente - b[0]


if __name__ == "__main__":
    rng = np.random.default_rng(907)
    w = rng.normal(size=(6, 128)) * 1.6
    bias = rng.normal(size=128)
    x, y = lote(60000, rng)
    xv, yv = lote(6000, rng)
    h = np.tanh(x @ w + bias)
    hv = np.tanh(xv @ w + bias)
    registros = []
    for n in [500, 2000, 10000, 30000, 60000]:
        beta = np.linalg.solve(h[:n].T @ h[:n] + 0.001 * np.eye(128), h[:n].T @ y[:n])
        error = abs(hv @ beta - yv)
        registros.append(
            dict(ejemplos=n, mae_m=error.mean(), p95_m=np.percentile(error, 95))
        )
    np.savez(PESOS, w=w, bias=bias, beta=beta)
    escribir(DIR / "entrenamiento_activa.csv", registros)
    print(registros[-1])
