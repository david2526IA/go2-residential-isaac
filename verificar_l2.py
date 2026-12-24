"""Verifica que los relojes de adquisición y producción provienen de muestras distintas."""

import json
from pathlib import Path

import numpy as np


def verificar(rows):
    if len(rows) < 2:
        raise ValueError("Se necesitan dos barridos")
    t, wall = np.array([[r["t_lidar"], r["wall"]] for r in rows]).T
    if not np.allclose(np.diff(t), 0.1, atol=0.00001) or not np.all(np.diff(wall) > 0):
        raise ValueError("Barrido repetido o perdido")
    if not all(
        r.get("perfil") == "L2-aprox" and 0 < r["retornos"] <= 6400 for r in rows
    ):
        raise ValueError("Perfil o retornos fuera de rango")
    dt = np.diff(wall) * 1000
    return {
        "barridos": len(t),
        "hz_simulados": (len(t) - 1) / (t[-1] - t[0]),
        "hz_produccion": 1000 / dt.mean(),
        "intervalo_p50_ms": np.median(dt),
        "intervalo_p95_ms": np.percentile(dt, 95),
        "maximo_ms": dt.max(),
        "intervalos_sobre_110_ms": int((dt > 110).sum()),
        "diferencia_camara_lidar_s": float(
            np.median([r["t"] - r["t_lidar"] for r in rows])
        ),
    }


if __name__ == "__main__":
    root = Path(__file__).resolve().parent / "resultados/rtx"
    data = verificar(json.loads((root / "serie.json").read_text()))
    print(json.dumps(data, indent=2))
    (root / "frecuencia.json").write_text(json.dumps(data, indent=2) + "\n")
