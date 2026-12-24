"""Entrenamiento condicionado a la pata averiada y recuperación estabilizada."""

import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from activa import sensor
from evaluar_rescate import calificar
from rescate import (
    PATAS,
    PESOS,
    REPOSO,
    ROOT,
    Go2,
    Rescate,
    controlador,
)

DIR = ROOT / "resultados/cuatro"
MODELO = ROOT / "pesos/cuatro.json"


class Continuar(Rescate):
    def __init__(self, *args):
        super().__init__(*args)
        self.relocalizar = True
        self.listo = None
        self.firme = 0
        self.girar = None
        self.rayos = np.zeros((2, 2))
        self.vector = np.zeros(2)
        self.ajuste = None
        self.refuerzo = 0.0
        self.navegar = True
        self.piloto = False
        self.frenado = None
        self.postura_freno = None
        self.duracion = 15
        self.plegado = -2.62

    def compensar(self, par):
        if self.par and self.fase in (
            "recuperacion",
            "apoyo",
            "reanudar",
            "centrar",
            "freno",
        ):
            par[self.indices] /= self.par

    def __call__(self, obs):
        if self.detectada is None or self.i - self.detectada < 40:
            orden = super().__call__(obs)
            if (
                self.fase == "caida"
                and self.i - self.detectada <= 20
                and self.plegado != -2.62
            ):
                orden[9] = 4 * (self.plegado - REPOSO[9])
            return orden
        t = self.i - self.detectada
        if self.girar is None:
            self.girar = -obs[8] < 0.65
        if self.girar and t < 40 + 4 * self.duracion:
            self.i += 1
            self.fase = "recuperacion"
            j, w = divmod(t - 40, self.duracion)
            return 4 * (
                (1 - w / self.duracion) * self.puntos[j]
                + (w / self.duracion) * self.puntos[j + 1]
                - REPOSO
            )
        self.i += 1
        x, y, z = self.sim.d.qpos[:3]
        if self.listo is None:
            self.fase = "apoyo"
            self.firme = (
                self.firme + 1
                if z > 0.21 and -obs[8] > 0.94 and np.linalg.norm(obs[3:6]) < 1.0
                else 0
            )
            if self.firme >= 16:
                self.listo = self.i
                self.inspector.historial.clear()
                self.inspector.estimaciones.clear()
            return np.zeros(12)
        self.fase = "reanudar"
        if self.navegar:
            accion = self.reorientar(obs, x, y)
            if (
                self.postura_freno is not None
                and self.inspector.parada.freno is not None
            ):
                accion = accion + np.asarray(self.postura_freno)
            if (
                self.ajuste is not None
                and self.par < 0.48
                and self.inspector.parada.freno is None
            ):
                filtrado, hip, muslo, rodilla, escala = self.ajuste
                accion = accion * escala
                accion[self.indices] += np.array([hip, muslo, rodilla])
                accion = (1 - filtrado) * accion + filtrado * obs[-12:]
            if self.refuerzo and self.par < 0.48 and z < 0.22:
                # Extensión progresiva de rodillas ante una pérdida de altura.
                delta = self.refuerzo * min(1.0, (0.22 - z) / 0.055)
                accion[8:] += delta
                accion[4:8] -= 0.5 * delta
            return accion
        if abs(y) > 0.10 or -obs[8] < 0.9:
            self.fase = "centrar"
            return self.inspector.parada(obs)
        if self.inspector.historial and x < self.inspector.historial[-1][0]:
            self.inspector.historial.clear()
        return self.inspector(obs)

    def reorientar(self, obs, x, y):
        m = self.inspector
        if not self.piloto:
            if m.parada.freno is not None:
                return m.parada(obs)
            m.parada.p[0] = 0.012
            if self.frenado is not None:
                m.parada.p[0], m.parada.p[1], m.parada.p[4] = self.frenado
        if not m.bloqueada:
            m.lectura = sensor(x, y, m.fuente, m.lado, m.potencia, m.rng, m.ruido)
            ang = m.lectura[2]
            n = np.array([np.cos(ang), -np.sin(ang)])
            self.rayos += np.outer(n, n)
            self.vector += n * (n[0] * x + n[1] * y)
            if np.linalg.det(self.rayos) > 15:
                estimado = np.linalg.solve(self.rayos, self.vector)[0]
                m.estimaciones.append(float(estimado))
                if len(m.estimaciones) >= 8:
                    m.parada.meta = float(
                        np.clip(np.median(m.estimaciones[-8:]), 1.65, 3.15)
                    )
            m.bloqueada = (
                m.parada.meta - x < (0.32 if self.piloto else 0.19) and abs(y) < 0.13
            )
        rot = self.sim.d.body("base").xmat
        yaw = np.arctan2(rot[3], rot[0])
        if abs(y) > 0.12 or abs(yaw) > 0.42:
            self.fase = "centrar"
            # La orden de velocidad se expresa en el sistema del tronco.
            dx = np.clip(m.parada.meta - x, 0, 0.50)
            dy = np.clip(-1.5 * y, -0.44, 0.44)
            obs[9:12] = [
                np.clip(dx * rot[0] + dy * rot[3], -0.12, 0.53),
                np.clip(-dx * rot[3] + dy * rot[0], -0.32, 0.32),
                np.clip(-1.8 * yaw, -0.7, 0.7),
            ]
            return m.actor(obs)
        return m.parada(obs)


def correr(
    sim,
    actor,
    pata="FR",
    seed=1225,
    par=0.55,
    golpe=80.0,
    suelo="normal",
    variante="cuatro",
    captura=None,
    politica=None,
    pasos=550,
    piloto=False,
    entrenamiento=False,
):
    if politica is None:
        politica = (
            json.loads(MODELO.read_text())[pata]
            if variante == "cuatro"
            else json.loads(PESOS.read_text())
        )
    frenado = None
    postura_freno = None
    refuerzo = 0.0
    ajuste = None
    duracion = 15
    plegado = -2.62
    if isinstance(politica, dict):
        postura_freno = politica.get("postura_freno")
        if suelo == "normal" and par < 0.48:
            frenado = politica.get("frenado")
        refuerzo = politica.get("refuerzo", 0.0)
        ajuste = politica.get("ajuste")
        ajuste = politica.get(suelo, ajuste)
        plegado = politica.get("plegado", -2.62)
        duracion = politica["duracion"]
        politica = politica["posturas"]
    clase = Continuar if variante == "cuatro" else Rescate
    a = clase(sim, actor, seed, par, golpe, politica, pata)
    a.relocalizar = True
    a.navegar = not entrenamiento
    a.piloto = piloto
    a.frenado = frenado
    a.postura_freno = postura_freno
    a.refuerzo = refuerzo
    a.ajuste = ajuste
    a.duracion = duracion
    a.plegado = plegado
    f = sim.ejecutar(
        a, (0, 0, 0), seed, suelo, captura, pasos=pasos, medir=a.medir, rescate=a
    )
    return calificar(f, variante, seed, par, golpe, suelo, pata)


def inicio():
    global sim, actor
    sim = Go2()
    actor = controlador("ppo_altura")


def coste(t):
    p, pata, seed, par, g, suelo = t
    r, f = correr(
        sim, actor, pata, seed, par, g, suelo, politica=p, pasos=218, entrenamiento=True
    )
    fin = f[-18:]
    return (
        5 * (not r["levantado"])
        + 7 * r["recaida"]
        + np.mean(
            [
                x["inclinacion"] / 22
                + 12 * abs(0.27 - x["z"])
                + 0.14 * x["omega"]
                + 0.65 * abs(x["rumbo_base"])
                + 0.85 * abs(x["y"])
                + 0.6 * max(0, x["x"] - 1.05)
                for x in fin
            ]
        )
    )


def entrenar(pool, espejo=False):
    patas = ("RR",) if espejo else PATAS
    rng = np.random.default_rng(8149)
    original = np.array(json.loads(PESOS.read_text()))
    if espejo:
        original = original[:, [1, 0, 3, 2, 5, 4]]
        original[:, :2] *= -1
    medias = {p: original.copy() for p in patas}
    sigmas = {p: np.tile([0.22, 0.22, 0.38, 0.38, 0.24, 0.24], (3, 1)) for p in patas}
    historia = []
    for i in range(10):
        poblaciones = {}
        casos = []
        for pata in patas:
            pop = np.clip(
                rng.normal(medias[pata], sigmas[pata], (18, 3, 6)),
                [-1, -1, -0.6, -0.6, -2.7, -2.7],
                [1, 1, 3.46, 3.46, -0.85, -0.85],
            )
            pop[0] = medias[pata]
            pop[1] = original
            poblaciones[pata] = pop
            casos.extend(
                (
                    p,
                    pata,
                    61000 + i * 3 + j,
                    par,
                    g,
                    "normal" if (j + i) % 2 else "deslizante",
                )
                for p in pop
                for j, (par, g) in enumerate([(0.4, 79.0), (0.55, 80.0), (0.7, 81.0)])
            )
        valores = (
            np.array(list(pool.map(coste, casos)))
            .reshape(len(patas), 18, 3)
            .mean(axis=2)
        )
        for pata, v in zip(patas, valores):
            elite = poblaciones[pata][v.argsort()[:5]]
            medias[pata] = elite.mean(axis=0)
            sigmas[pata] = np.maximum(elite.std(axis=0), 0.018)
            historia.append(
                dict(
                    pata=pata,
                    generacion=i + 1,
                    coste=float(v.min()),
                    mediana=float(np.median(v)),
                    politica=elite[0].tolist(),
                )
            )
        print(i + 1, valores.min(axis=1), flush=True)
        (DIR / ("espejo.json" if espejo else "entrenamiento.json")).write_text(
            json.dumps(historia, indent=2)
        )
    return historia


if __name__ == "__main__":
    with ProcessPoolExecutor(max_workers=16, initializer=inicio) as pool:
        entrenar(pool)
        entrenar(pool, True)
