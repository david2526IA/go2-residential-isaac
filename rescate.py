"""Recuperación lateral y reanudación tras un fallo parcial en la pata FR."""

import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from mision import ROOT, Go2, Mision, controlador, escribir
from protocolo import REPOSO

DIR = ROOT / "resultados/rescate"
PESOS = ROOT / "pesos/rescate.json"
PATAS = ("FL", "FR", "RL", "RR")
PLEGAR = np.array(
    [0.1, -0.1, 0.1, -0.1, 1.35, 1.35, 1.48, 1.48, -2.62, -2.62, -2.62, -2.62]
)


def postura(p):
    if len(p) == 12:
        return np.array(p)
    a, b, c, d, e, f = p
    return np.array([a, b, a, b, c, d, c + 0.12, d + 0.12, e, f, e, f])


class Rescate:
    def __init__(self, sim, actor, seed, par, golpe, politica, pata="FR"):
        self.pata = pata
        self.indices = [PATAS.index(pata) + j for j in (0, 4, 8)]
        self.sim = sim
        self.inspector = Mision(sim, actor, 2.65, 1.1, seed, "completa", 1.0)
        self.par = par
        self.golpe = golpe
        self.i = 0
        self.base = sim.m.body("base").id
        self.politica = politica
        self.fase = "marcha"
        self.detectada = None
        self.adaptar = True
        self.relocalizar = False
        self.pico = 0.0
        self.puntos = (
            [] if politica is None else [PLEGAR, *map(postura, politica), REPOSO]
        )

    def compensar(self, par):
        if self.adaptar and self.fase in ("apoyo", "reanudar", "centrar"):
            par[self.indices] *= min(2.0, 1 / max(0.01, self.par))

    def actuar(self, d, par, i):
        if i >= 65:
            par[self.indices] *= self.par
            self.pico = max(self.pico, float(np.max(abs(par[self.indices]))))
        d.xfrc_applied[self.base, 3] = self.golpe if 65 <= i < 71 else 0

    def __call__(self, obs):
        i = self.i
        self.i += 1
        if i < 65:
            return self.inspector(obs)
        if self.detectada is None and -obs[8] < 0.5:
            self.detectada = i
        if self.detectada is None:
            self.fase = "impacto"
            return obs[-12:] * 0.85
        t = i - self.detectada
        if t < 40 or self.politica is None:
            self.fase = "caida"
            return (PLEGAR - REPOSO) * 4
        if t < 100:
            self.fase = "recuperacion"
            j, w = divmod(t - 40, 15)
            return 4 * (
                (1 - w / 15) * self.puntos[j] + (w / 15) * self.puntos[j + 1] - REPOSO
            )
        if t < 125:
            self.fase = "apoyo"
            return np.zeros(12)
        self.fase = "reanudar"
        if self.relocalizar:
            # La red de localización se entrenó con |y| <= 10 cm.
            x, y = self.sim.d.qpos[:2]
            if t == 125:
                self.inspector.historial.clear()
                self.inspector.estimaciones.clear()
            if abs(y) > 0.10 or -obs[8] < 0.9:
                self.fase = "centrar"
                return self.inspector.parada(obs)
            # Evitar pares que mezclen posiciones a ambos lados de la caída.
            if self.inspector.historial and x < self.inspector.historial[-1][0]:
                self.inspector.historial.clear()
        return self.inspector(obs)

    def medir(self, m, d, f):
        self.inspector.medir(m, d, f)
        if self.fase != "reanudar":
            f.update(fase=self.fase, rumbo="", nivel="")
        elif not self.inspector.bloqueada:
            f["fase"] = "reanudar"
        f.update(
            pico_pata=self.pico,
            par_restante=self.par if self.i > 65 else 1.0,
            pata=self.pata,
            torque=float(d.xfrc_applied[self.base, 3]),
            rumbo_base=float(
                np.arctan2(d.body("base").xmat[3], d.body("base").xmat[0])
            ),
        )


def ejecutar(
    sim,
    actor,
    seed=1225,
    par=0.55,
    golpe=49.0,
    politica=None,
    suelo="normal",
    pasos=550,
    captura=None,
    adaptar=True,
    relocalizar=False,
    pata="FR",
):
    agente = Rescate(sim, actor, seed, par, golpe, politica, pata)
    agente.adaptar = adaptar
    agente.relocalizar = relocalizar
    filas = sim.ejecutar(
        agente,
        (0, 0, 0),
        seed,
        suelo,
        captura,
        pasos=pasos,
        medir=agente.medir,
        rescate=agente,
    )
    return filas


def inicio():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def coste(args):
    p, seed, par, g = args
    f = ejecutar(sim, actor, seed, par, g, p, pasos=194, adaptar=False)
    fase = [r for r in f if r["fase"] == "apoyo"][-10:]
    if not fase:
        return 50.0
    r = fase[-1]
    return (
        np.mean(
            [
                r["inclinacion"] / 20 + 12 * abs(0.27 - r["z"]) + 0.2 * r["omega"]
                for r in fase
            ]
        )
        + abs(r["y"]) * 1.3
        + abs(r["rumbo_base"])
        + 0.3 * abs(r["x"] - 0.6)
    )


def entrenar():
    rng = np.random.default_rng(907)
    media = np.array(
        [
            [0.9, -0.9, 1.3, 1.3, -2.5, -2.5],
            [0.8, -0.4, 3.0, 0.5, -2.0, -2.5],
            [0.5, -0.4, 1.5, 1.2, -2.4, -2.4],
        ]
    )
    sigma = np.tile([0.65, 0.65, 1.45, 1.45, 0.65, 0.65], (3, 1))
    datos = []
    with ProcessPoolExecutor(max_workers=14, initializer=inicio) as pool:
        for i in range(18):
            pop = np.clip(
                rng.normal(media, sigma, (44, 3, 6)),
                [-1, -1, -0.6, -0.6, -2.7, -2.7],
                [1, 1, 3.46, 3.46, -0.85, -0.85],
            )
            pop[0] = media
            casos = [
                (p, 5100 + 2 * i + j, 0.5 + 0.1 * j, 47 + 3 * j)
                for p in pop
                for j in range(2)
            ]
            valores = np.array(list(pool.map(coste, casos))).reshape(-1, 2).mean(axis=1)
            elite = pop[valores.argsort()[:8]]
            media = elite.mean(axis=0)
            sigma = np.maximum(elite.std(axis=0), 0.035)
            datos.append(
                dict(
                    generacion=i + 1,
                    mejor=float(valores.min()),
                    mediana=float(np.median(valores)),
                    p=elite[0].tolist(),
                )
            )
            print(i, valores.min(), np.median(valores), flush=True)
            (DIR / "entrenamiento.json").write_text(json.dumps(datos, indent=2))


if __name__ == "__main__":
    entrenar()
