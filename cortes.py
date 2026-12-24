"""Entrenamiento experimental ante cortes intermitentes del sensor de inspección."""

import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from mision import ROOT, Go2, Mision, controlador, escribir

OUT = ROOT / "salidas/cortes"


class Intermitente(Mision):
    def __init__(self, sim, actor, seed, p):
        rng = np.random.default_rng(seed + 30000)
        super().__init__(
            sim,
            actor,
            rng.uniform(1.85, 2.95),
            rng.uniform(0.9, 1.3),
            seed,
            "completa",
            2.0,
        )
        self.p = p
        self.cortes = np.zeros(400, dtype=bool)
        for start in rng.integers(60, 235, size=3):
            self.cortes[start : start + rng.integers(10, 36)] = True
        self.i = 0
        self.perdidas = 0

    def medir(self, m, d, f):
        super().medir(m, d, f)
        f["corte"] = int(self.cortes[self.i - 1])
        if f["corte"]:
            f["rumbo"] = f["nivel"] = ""

    def marcha(self, obs):
        if self.perdidas > self.p[0] and not self.bloqueada:
            obs[9] = min(obs[9], self.p[1])
        return super().marcha(obs)

    def __call__(self, obs):
        perdido = self.cortes[self.i]
        self.i += 1
        if perdido and not self.bloqueada:
            self.perdidas += 1
            if self.parada.meta - self.sim.d.qpos[0] < self.p[2]:
                self.bloqueada = True
            return self.parada(obs)
        self.perdidas = 0
        self.estimaciones = self.estimaciones[-int(self.p[3]) :]
        return super().__call__(obs)


def iniciar():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def episodio(args):
    p, seed = args
    agente = Intermitente(sim, actor, seed, p)
    filas = sim.ejecutar(
        agente,
        (0, 0, 0),
        seed,
        "normal" if seed % 2 else "deslizante",
        pasos=400,
        medir=agente.medir,
    )
    fin = filas[-50:]
    error = max(np.hypot(f["x"] - agente.fuente, f["y"]) for f in fin)
    v = max(f["vel"] for f in fin)
    omega = max(f["omega"] for f in fin)
    ok = not fin[-1]["caida"] and error <= 0.1 and v <= 0.03 and omega <= 0.1
    return dict(
        seed=seed,
        error_m=float(error),
        exito=bool(ok),
        coste=float(error + v + 0.2 * omega + 10 * fin[-1]["caida"]),
    )


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(411)
    media = np.array([9.0, 0.38, 0.35, 9.0])
    sigma = np.array([6, 0.1, 0.12, 4])
    with ProcessPoolExecutor(max_workers=6, initializer=iniciar) as pool:
        for i in range(14):
            pop = np.clip(
                rng.normal(media, sigma, (16, 4)),
                [0, 0.2, 0.08, 2],
                [30, 0.55, 0.55, 9],
            )
            filas = list(
                pool.map(
                    episodio, [(p, 21000 + 6 * i + j) for p in pop for j in range(6)]
                )
            )
            scores = np.array([f["coste"] for f in filas]).reshape(16, 6).mean(axis=1)
            elite = pop[scores.argsort()[:4]]
            media = elite.mean(axis=0)
            sigma = np.maximum(elite.std(axis=0), [1, 0.01, 0.015, 0.6])
            estado = dict(
                generacion=i + 1,
                total=14,
                parametros=media.tolist(),
                coste_medio=float(scores.mean()),
            )
            (OUT / "temporal.json").write_text(json.dumps(estado, indent=2))
            (OUT / "temporal.json").replace(OUT / "progreso.json")
            print(estado, flush=True)
        tabla = []
        for nombre, p in [("referencia", [400, 0.55, 0.44, 9]), ("aprendida", media)]:
            tabla.extend(
                dict(tipo=nombre, **f)
                for f in pool.map(episodio, [(p, j) for j in range(23000, 23080)])
            )
        escribir(OUT / "evaluacion.csv", tabla)
        print("Validación terminada", flush=True)
