"""Desproyección de profundidad RTX. Cámara del Go2 alineada con +X del tronco."""

import numpy as np


def camara(pos, rot, depth):
    dist = np.asarray(depth).reshape(120, 200)[2::5, 2::5].ravel()
    x, y = np.meshgrid(np.arange(40) + 0.5, np.arange(24) + 0.5)
    direcciones = np.stack(
        [np.ones_like(x), (20 - x) * 2.1 / 40, (12 - y) * 2.1 / 40], -1
    ).reshape(-1, 3)
    direcciones /= np.linalg.norm(direcciones, axis=1)[:, None]
    validos = (dist >= 0.05) & (dist < 4.0)
    return (
        pos + rot.apply([0.31, 0, 0.042] + direcciones[validos] * dist[validos, None])
        if validos.any()
        else np.empty((0, 3))
    )
