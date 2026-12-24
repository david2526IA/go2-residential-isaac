"""Misión de inspección de una fuente lateral con sensores virtuales."""

import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from activa import Activa, sensor
from evaluar import controlador, escribir
from lectura import PESOS, Aproximacion
from locomocion import Go2
from protocolo import ROOT
from silencio import DIR, Silencio

VARIANTES = ("completa", "sin_silencio", "punto_fijo", "sin_freno")


class Mision:
    def __init__(self, sim, actor, fuente, lado, seed, variante, ruido):
        self.sim, self.fuente, self.lado = sim, fuente, lado
        self.rng = np.random.default_rng(seed + 100000)
        self.potencia = self.rng.uniform(0.5, 2)
        self.ruido = ruido
        self.historial = []
        self.estimaciones = []
        self.activa = (
            Activa(ROOT / "pesos/robusta.npz")
            if variante == "robusta"
            else (Activa() if variante != "punto_fijo" else None)
        )
        self.actor = (
            actor
            if variante == "sin_silencio"
            else Silencio(actor, json.loads((ROOT / "pesos/silencio.json").read_text()))
        )
        self.parada = Aproximacion(
            sim,
            self.marcha,
            2.4,
            None if variante == "sin_freno" else json.loads(PESOS.read_text()),
        )
        self.bloqueada = False

    def marcha(self, obs):
        obs[9] = min(obs[9], 0.55)
        return self.actor(obs)

    def __call__(self, obs):
        x, y = self.sim.d.qpos[:2]
        if not self.bloqueada:
            self.lectura = sensor(
                x, y, self.fuente, self.lado, self.potencia, self.rng, self.ruido
            )
            if self.activa:
                self.historial.append(self.lectura)
                if x - self.historial[0][0] >= 0.5:
                    a = min(self.historial, key=lambda r: abs(x - r[0] - 0.5))
                    pred = x + float(self.activa(a, self.lectura))
                    self.estimaciones.append(pred)
                    self.parada.meta = float(
                        np.clip(np.median(self.estimaciones[-10:]), 1.65, 3.15)
                    )
            self.bloqueada = self.parada.meta - x < 0.44
        return self.parada(obs)

    def medir(self, m, d, f):
        fase = (
            "freno"
            if self.bloqueada
            else ("busqueda" if self.estimaciones else "marcha")
        )
        f.update(
            fase=fase,
            meta=self.parada.meta,
            vel=float(np.linalg.norm(d.qvel[:3])),
            omega=float(np.linalg.norm(d.qvel[3:6])),
            rumbo=float(self.lectura[2]) if not self.bloqueada else "",
            nivel=float(self.lectura[3]) if not self.bloqueada else "",
        )


def correr(
    sim,
    actor,
    fuente=2.65,
    lado=1.1,
    seed=1225,
    suelo="normal",
    variante="completa",
    ruido=1.0,
    captura=None,
):
    if variante in ("corte_base", "corte_entrenado"):
        from cortes import Intermitente

        p = [400, 0.55, 0.44, 9] if variante == "corte_base" else json.loads(
            (ROOT / "pesos/cortes.json").read_text()
        )["parametros"]
        agente = Intermitente(sim, actor, seed, p)
        agente.fuente, agente.lado, agente.ruido = fuente, lado, ruido
    else:
        agente = Mision(sim, actor, fuente, lado, seed, variante, ruido)
    filas = sim.ejecutar(
        agente,
        (0, 0, 0),
        seed,
        suelo,
        captura,
        pasos=400,
        medir=agente.medir,
        vibracion=True,
    )
    ventana = filas[-50:]
    error = max(np.hypot(f["x"] - fuente, f["y"]) for f in ventana)
    vel = max(f["vel"] for f in ventana)
    omega = max(f["omega"] for f in ventana)
    tramo = filas[50:140]
    rms = np.mean([f["az_rms"] ** 2 for f in tramo]) ** 0.5 if tramo else None
    velocidad = (tramo[-1]["x"] - filas[49]["x"]) / 1.8 if len(tramo) == 90 else None
    caida = filas[-1]["caida"]
    resumen = dict(
        variante=variante,
        semilla=seed,
        fuente=fuente,
        lado=lado,
        suelo=suelo,
        ruido=ruido,
        meta=agente.parada.meta,
        error=float(error),
        vel=vel,
        omega=omega,
        vibracion=rms,
        velocidad=velocidad,
        caida=caida,
        exito=bool(not caida and error <= 0.1 and vel <= 0.03 and omega <= 0.1),
        trabajo_J=filas[-1]["trabajo_J"],
    )
    return resumen, filas


def iniciar():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def ensayo(args):
    return correr(sim, actor, *args)[0]


if __name__ == "__main__":
    casos = [
        (x, 1.0 + 0.1 * (seed % 3), seed, s, v, r)
        for x, s, seed in product(
            [1.95, 2.45, 2.85], ["normal", "deslizante"], range(12000, 12008)
        )
        for v, r in [(v, 1.0) for v in VARIANTES] + [("completa", 3.0)]
    ]
    with ProcessPoolExecutor(max_workers=12, initializer=iniciar) as pool:
        registros = list(pool.map(ensayo, casos))
    escribir(DIR / "evaluacion.csv", registros)
    for v, r in [(v, 1.0) for v in VARIANTES] + [("completa", 3.0)]:
        g = [f for f in registros if f["variante"] == v and f["ruido"] == r]
        print(
            v,
            r,
            sum(f["exito"] for f in g),
            sum(f["caida"] for f in g),
            *[
                np.mean([f[k] for f in g])
                for k in ("vibracion", "velocidad", "error", "trabajo_J")
            ],
        )
