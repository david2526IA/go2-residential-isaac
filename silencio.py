"""Optimización de una capa residual de marcha con vibración reducida."""

import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from evaluar import controlador, escribir
from locomocion import Go2
from protocolo import ROOT

DIR = ROOT / "resultados/mision"


class Silencio:
    def __init__(self, actor, p):
        self.actor = actor
        (
            self.filtro,
            self.escala,
            self.cadera,
            self.muslo,
            self.pantorrilla,
            self.compensa,
        ) = p

    def __call__(self, obs):
        entrada = obs.copy()
        entrada[9] *= self.escala
        a = self.actor(entrada) * np.repeat(
            [self.cadera, self.muslo, self.pantorrilla], 4
        )
        a[8:] += self.compensa * obs[2]
        return self.filtro * obs[-12:] + (1 - self.filtro) * a


def iniciar():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def ensayo(args):
    p, seed, suelo = args
    filas = sim.ejecutar(
        Silencio(actor, p), (0.55, 0, 0), seed, suelo, pasos=180, vibracion=True
    )
    if len(filas) < 180 or filas[-1]["caida"]:
        return 1000.0
    tramo = filas[40:]
    vx = (filas[-1]["x"] - filas[39]["x"]) / 2.8
    vib = np.mean([f["az_rms"] ** 2 for f in tramo]) ** 0.5
    return float(
        vib
        + 45 * abs(vx - 0.55)
        + 5 * abs(filas[-1]["y"])
        + 10 * max(0, 0.27 - min(f["z"] for f in tramo))
    )


if __name__ == "__main__":
    rng = np.random.default_rng(815)
    media = np.array([0.15, 1, 1, 1, 1, 0])
    sigma = np.array([0.17, 0.09, 0.08, 0.08, 0.08, 0.3])
    historia = []
    with ProcessPoolExecutor(max_workers=12, initializer=iniciar) as pool:
        for i in range(12):
            pop = np.clip(
                rng.normal(media, sigma, (24, 6)),
                [0, 0.8, 0.7, 0.7, 0.7, -1],
                [0.6, 1.3, 1.3, 1.3, 1.3, 1],
            )
            casos = [(p, 300 + i, s) for p in pop for s in ("normal", "deslizante")]
            costes = np.array(list(pool.map(ensayo, casos))).reshape(-1, 2).mean(axis=1)
            elite = pop[costes.argsort()[:6]]
            media = elite.mean(axis=0)
            sigma = np.maximum(elite.std(axis=0), 0.008)
            historia.append(
                dict(
                    generacion=i + 1,
                    mejor=costes.min(),
                    mediana=np.median(costes),
                    parametros=media.tolist(),
                )
            )
            print(historia[-1], flush=True)
    (ROOT / "pesos/silencio.json").write_text(
        json.dumps(media.tolist(), indent=2) + "\n"
    )
    escribir(DIR / "entrenamiento_silencio.csv", historia)
