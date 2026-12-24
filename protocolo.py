"""Contrato de control común. Velocidades en el sistema de referencia del tronco."""

from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
PESOS = ROOT / "pesos/ppo_altura.npz"
ARTICULACIONES = tuple(
    f"{p}_{j}_joint" for j in ("hip", "thigh", "calf") for p in ("FL", "FR", "RL", "RR")
)
REPOSO = np.array([0.1, -0.1, 0.1, -0.1, 0.8, 0.8, 1.0, 1.0, -1.5, -1.5, -1.5, -1.5])
ORDENES = {
    "quieto": (0.0, 0.0, 0.0),
    "avance": (0.5, 0.0, 0.0),
    "rapido": (0.8, 0.0, 0.0),
    "izquierda": (0.4, 0.0, 0.5),
    "derecha": (0.4, 0.0, -0.5),
    "lateral": (0.0, 0.35, 0.0),
}
PASOS = 250
DT = 0.02
SEMILLAS = range(5000, 5010)


class Actor:
    """Media determinista de la distribución gaussiana entrenada con PPO."""

    def __init__(self, ruta=PESOS):
        with np.load(ruta, allow_pickle=False) as z:
            self.capas = [(z[f"w{i}"], z[f"b{i}"]) for i in range(4)]
        for (w, b), entrada, salida in zip(
            self.capas, [48, 128, 128, 128], [128, 128, 128, 12], strict=True
        ):
            if (
                w.shape != (salida, entrada)
                or b.shape != (salida,)
                or not np.isfinite(w).all()
                or not np.isfinite(b).all()
            ):
                raise ValueError("Pesos incompatibles con la política Go2")

    def __call__(self, obs):
        x = np.asarray(obs, dtype=np.float32)
        for i, (w, b) in enumerate(self.capas):
            x = x @ w.T + b
            if i < 3:
                x = np.maximum(x, 0) + np.expm1(np.minimum(x, 0))
        if not np.isfinite(x).all():
            raise ValueError("Salida no finita")
        return x
