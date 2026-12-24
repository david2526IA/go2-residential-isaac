"""Entrena y compara estrategias de parada ante una estación de lectura."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from evaluar import controlador, escribir
from locomocion import Go2
from protocolo import ROOT

PESOS = ROOT / "pesos/lectura.json"


class Aproximacion:
    """Supervisor con posición perfecta de simulador. La red PPO controla las patas."""

    def __init__(self, sim, actor, meta, p):
        self.sim, self.actor, self.meta, self.p = sim, actor, meta, p
        self.freno = None

    def __call__(self, obs):
        x, y = self.sim.d.qpos[:2]
        rot = self.sim.d.body("base").xmat
        yaw = np.arctan2(rot[3], rot[0])
        dx = self.meta - x
        if self.p is None:
            obs[9:12] = (0.8 if dx > 0 else 0, 0, 0)
            return self.actor(obs)
        umbral, k, lateral, giro, suavizado = self.p
        if self.freno is None and dx <= umbral:
            self.freno = obs[-12:].copy()
        if self.freno is not None:
            # Transición progresiva al regulador de postura PD.
            self.freno *= suavizado
            return self.freno
        obs[9:12] = (
            np.clip(k * dx, 0.25, 0.8),
            np.clip(-lateral * y, -0.3, 0.3),
            np.clip(-giro * yaw, -0.6, 0.6),
        )
        return self.actor(obs)


def iniciar():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def ensayo(args):
    p, meta, seed, suelo = args

    def medir(m, d, f):
        f["omega"] = float(np.linalg.norm(d.qvel[3:6]))
        f["vel"] = float(np.linalg.norm(d.qvel[:3]))

    filas = sim.ejecutar(
        Aproximacion(sim, actor, meta, p),
        (0, 0, 0),
        seed,
        suelo,
        pasos=300,
        medir=medir,
    )
    ventana = filas[-50:]
    error = max(np.hypot(f["x"] - meta, f["y"]) for f in ventana)
    omega = max(f["omega"] for f in ventana)
    vel = max(f["vel"] for f in ventana)
    caida = filas[-1]["caida"]
    return dict(
        meta_m=meta,
        semilla=seed,
        suelo=suelo,
        error_m=float(error),
        rad_s=omega,
        m_s=vel,
        caida=caida,
        estable=bool(not caida and error <= 0.1 and omega <= 0.1 and vel <= 0.03),
    )


def coste(r):
    return 100 * r["caida"] + 10 * r["error_m"] + r["rad_s"] + 4 * r["m_s"]


def entrenar(pool):
    rng = np.random.default_rng(42)
    media = np.array([0.12, 2, 1.5, 2, 0.8])
    sigma = np.array([0.08, 1, 0.9, 1, 0.12])
    for i in range(6):
        candidatos = np.clip(
            rng.normal(media, sigma, (16, 5)),
            [0.01, 0.5, 0, 0, 0.3],
            [0.35, 6, 5, 6, 0.98],
        )
        casos = [
            (p, meta, 800 + 2 * i + j, "normal")
            for p in candidatos
            for j, meta in enumerate([1.7, 2.5])
        ]
        valores = (
            np.array(list(map(coste, pool.map(ensayo, casos))))
            .reshape(-1, 2)
            .mean(axis=1)
        )
        elite = candidatos[valores.argsort()[:4]]
        media = elite.mean(axis=0)
        sigma = np.maximum(elite.std(axis=0), [0.005, 0.08, 0.08, 0.08, 0.01])
        print(i, valores.min(), media, flush=True)
    PESOS.write_text(json.dumps(media.tolist(), indent=2) + "\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--entrenar", action="store_true")
    args = cli.parse_args()
    with ProcessPoolExecutor(max_workers=10, initializer=iniciar) as pool:
        if args.entrenar:
            entrenar(pool)
        registros = []
        for nombre, p in [
            ("directa", None),
            ("manual", [0.12, 2, 1.5, 2, 0.8]),
            ("lectura", json.loads(PESOS.read_text())),
        ]:
            for suelo in ["normal", "deslizante"]:
                filas = list(
                    pool.map(
                        ensayo,
                        [
                            (p, meta, seed, suelo)
                            for meta in (2.0, 2.7)
                            for seed in range(9000, 9010)
                        ],
                    )
                )
                registros.extend(dict(politica=nombre, **f) for f in filas)
                print(
                    nombre,
                    suelo,
                    sum(r["estable"] for r in filas),
                    np.median([r["error_m"] for r in filas]),
                    flush=True,
                )
        escribir(ROOT / "resultados/lectura.csv", registros)
