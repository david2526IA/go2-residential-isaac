"""Supervisor de ruta en el marco de la acera. Solo usa odometría y puntos del sensor."""

import math

import numpy as np


def curva(v):
    x = min(1.0, max(0.0, v))
    return x * x * (3 - 2 * x)


class Ruta:
    def __init__(self, portales=(3, 9), politica=None):
        self.politica = politica
        self.hasta = 0.0
        self.destinos = portales
        self.fase = 0
        self.parada = None
        self.inicio = 0
        self.bin = None
        self.eventos = []
        self.fin = False
        self.accion = "Salida"
        self.desvio = 0.0

    def ordenar(self, t, p, yaw, nube, drives, locks):
        x, y = p[:2]
        f = self.fase
        signo = 1 if f < 3 else -1
        if (
            f < 2
            and self.parada is None
            and x >= self.destinos[f] - [0.088, -0.088][f] - 0.052
        ):
            self.parada = t
        if f == 2 and abs(yaw) > 2.94:
            self.fase = 3
            self.inicio = t
        if f == 3 and x < 0.19:
            self.fase = 4
            self.inicio = t
        if self.parada is not None or f == 4:
            u = t - (self.parada if f != 4 else self.inicio)
            self.accion = "Aparcar" if f == 4 else "Entrega " + str(f + 1)
            if f == 4:
                self.fin = u > 1.0
            else:
                if locks[f].Get() and u > 0.75:
                    locks[f].Set(False)
                    self.eventos.append(round(t, 2))
                drives[f].Set(
                    0.456 * (curva((u - 0.8) / 1.8) - curva((u - 2.85) / 1.3))
                )
                if u > 4.5:
                    self.fase += 1
                    self.inicio = t
                    self.parada = None
            return [0, 0, 0], True
        if self.politica is not None and f != 2:
            aviso, anticipar, _, _ = self.politica
            if nube is not None:
                pts = nube[nube[:, 0] > -0.25]
                dx = (pts[:, 0] - x) * signo
                yy = abs(pts[:, 1])
                z = pts[:, 2]
                alta = (dx > 0.06) & (dx < aviso) & (yy < 0.68) & (z > 0.795)
                if alta.sum() >= 2:
                    self.hasta = t + 1.44
                    if (
                        self.bin is not None
                        and abs(self.bin - x) < 1.25
                        and abs(y) < 0.21
                    ):
                        self.bin = None
                baja = (
                    (dx > 0.82)
                    & (dx < anticipar)
                    & (yy < 0.19)
                    & (z > 0.48)
                    & (z < 0.74)
                )
                if (
                    baja.sum() >= 2
                    and not alta.any()
                    and t >= self.hasta
                    and self.bin is None
                ):
                    self.bin = x + signo * (float(dx[baja].min()) + 0.185)
            if t < self.hasta:
                self.inicio = t
                self.accion = "Frenar por obstáculo"
                return [0, 0, 0], True
        if self.politica is None and nube is not None and f != 2:
            dx = (nube[:, 0] - x) * signo
            mask = (
                (nube[:, 0] > -0.25)
                & (dx > 0.5)
                & (dx < 2.15)
                & (np.abs(nube[:, 1]) < 0.17)
                & (nube[:, 2] > 0.41)
                & (nube[:, 2] < 0.76)
            )
            if self.bin is None and mask.sum() >= 4:
                self.bin = x + signo * float(dx[mask].min())
        if self.bin is not None and (x - self.bin) * signo > (
            self.politica[3] if self.politica else 0.82
        ):
            self.bin = None
        self.desvio = (
            -(self.politica[2] if self.politica else 0.58)
            if self.bin is not None
            else 0
        )
        vx = 0.64 * curva((t - self.inicio) / 0.55)
        if f < 2:
            vx = min(vx, max(0.12, 1.3 * (self.destinos[f] - [0.088, -0.088][f] - x)))
        vy = np.clip(-signo * 2 * (y - self.desvio), -0.43, 0.43)
        if self.desvio or abs(y) > 0.18:
            vx *= 0.68
        error = math.atan2(math.sin(yaw), -math.cos(yaw)) if f >= 3 else -yaw
        wz = np.clip(4 * error, -2.8, 2.8)
        self.accion = "Rodear" if self.desvio else "Regreso" if f >= 3 else "Avance"
        if f == 2 and (x > self.destinos[1] + 0.78 or abs(yaw) > 0.45):
            self.accion = "Giro"
            return [0.13, 0, -0.95], False
        return [vx, vy, wz], False
