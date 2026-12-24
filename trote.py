"""Referencia analítica de trote diagonal con cinemática inversa de las patas."""

import numpy as np

from protocolo import DT, REPOSO

X = np.array([0.1934, 0.1934, -0.1934, -0.1934])
Y = np.array([0.142, -0.142, 0.142, -0.142])
FASE = np.array([0, np.pi, np.pi, 0])


class Trote:
    ganancias = (55.0, 1.4)

    def __init__(self, parametros=(2.4, 0.31, 0.065, 0.12, 0.0, 0.0, 1.0, 1.0)):
        self.parametros = parametros
        self.t = 0.0

    def __call__(self, obs):
        frecuencia, altura, levantar, paso, bias, fase, lat, yaw = self.parametros
        vx, vy, w = obs[9:12]
        w *= yaw
        r = min(1.0, max(0.0, (self.t - 0.22) / 0.35))
        self.t += DT
        a = self.t * 2 * np.pi * frecuencia + FASE
        z = (
            altura - r * levantar * np.maximum(0, np.sin(a + fase))
            if vx or vy or w
            else np.full(4, altura)
        )
        x = bias - r * paso * (vx - Y * w) * np.cos(a)
        y = -r * paso * (vy * lat + X * w) * np.cos(a)
        flex = np.arccos(np.clip(np.hypot(x, z) / 0.426, 0, 1))
        objetivo = np.r_[np.arctan2(y, z), flex - np.arctan2(x, z), -2 * flex]
        return (objetivo - REPOSO) * 4
