"""Transporte con una carga suspendida en dos ejes y los doce motores disponibles."""

import json

import mujoco as mj
import numpy as np

from lectura import PESOS as FRENADO
from lectura import Aproximacion
from protocolo import ROOT

DIR = ROOT / "resultados/carga"
PESOS = ROOT / "pesos/carga.json"


def escenario(masa):
    def crear(spec):
        for key in list(spec.keys):
            spec.delete(key)
        base = spec.body("base")

        def caja(b, pos, tam, color, peso):
            b.add_geom(
                type=mj.mjtGeom.mjGEOM_BOX,
                pos=pos,
                size=tam,
                rgba=color,
                mass=peso,
                contype=0,
                conaffinity=0,
            )

        gris = [0.09, 0.16, 0.22, 1]
        verde = [0.07, 0.75, 0.66, 1]
        amarillo = [1, 0.57, 0.03, 1]
        bastidor = base.add_body(name="soporte")
        caja(bastidor, [0, 0, 0.09], [0.148, 0.082, 0.014], gris, 0.06)
        for y in [-0.125, 0.125]:
            caja(bastidor, [0, y, 0.27], [0.009, 0.009, 0.19], verde, 0.045)
        caja(bastidor, [0, 0, 0.46], [0.015, 0.145, 0.012], gris, 0.05)
        caja(bastidor, [0, 0, 0.092], [0.035, 0.13, 0.01], verde, 0.02)
        b = base.add_body(name="muestra", pos=[0, 0, 0.452])
        for eje, axis in [("lateral", [1, 0, 0]), ("longitudinal", [0, 1, 0])]:
            b.add_joint(
                name=eje,
                type=mj.mjtJoint.mjJNT_HINGE,
                axis=axis,
                damping=0.022,
                frictionloss=0.0,
                armature=0.0001,
                limited=False,
            )
        caja(b, [0, 0, -0.10], [0.006, 0.006, 0.10], gris, 0.012)
        caja(b, [0, 0, -0.207], [0.064, 0.047, 0.051], amarillo, masa)
        for x in [-0.045, 0.045]:
            caja(b, [x, 0, -0.207], [0.005, 0.049, 0.053], gris, 0.002)
        caja(b, [0, 0, -0.155], [0.065, 0.048, 0.006], verde, 0.004)

    return crear


class Transporte:
    def __init__(self, s, a, p, meta):
        self.s = s
        self.actor = a
        self.p = p
        self.meta = meta
        self.freno = None
        self.vel = 0.0
        self.minima = 0.22
        self.fase = "marcha"
        self.base = Aproximacion(s, a, meta, json.loads(FRENADO.read_text()))

    def __call__(self, obs):
        if self.p is None:
            u = self.base(obs)
            if self.base.freno is not None:
                self.fase = "freno"
            return u
        vmax, acel, k, umbral, beta, angulo, omega, filtro = self.p
        d = self.s.d
        x, y = d.qpos[:2]
        dx = self.meta - x
        rot = d.body("base").xmat
        yaw = np.arctan2(rot[3], rot[0])
        if dx <= umbral and self.freno is None:
            self.freno = obs[-12:].copy()
        if self.freno is not None:
            self.fase = "freno"
            self.freno *= beta
            return self.freno
        if getattr(self, "perfil", None) is not None:
            limite, pendiente = self.perfil
            vmax = min(vmax, limite + pendiente * max(0.0, dx - 0.32))
        self.vel = min(self.vel + acel * 0.02, vmax, max(self.minima, k * dx))
        r = d.body("muestra").xmat
        ajuste = angulo * r[2] + omega * d.joint("longitudinal").qvel[0]
        obs[9:12] = (
            np.clip(self.vel + ajuste, 0.0, 0.9),
            np.clip(-2.2 * (y - getattr(self, "lateral", 0.0)), -0.25, 0.25),
            np.clip(-3 * yaw, -0.6, 0.6),
        )
        return (1 - filtro) * self.actor(obs) + filtro * obs[-12:]

    def medir(self, m, d, f):
        r = d.body("muestra").xmat
        f.update(
            balanceo=float(np.degrees(np.arccos(np.clip(r[8], -1, 1)))),
            fase=self.fase,
            vel=float(np.linalg.norm(d.qvel[:3])),
            omega=float(np.linalg.norm(d.qvel[3:6])),
        )


class Frenado(Transporte):
    """Reduce velocidad al acercarse y amortigua el péndulo con las patas en apoyo."""

    def __init__(self, s, a, p, meta):
        vmax, k, umbral, beta, self.gx, self.gy, self.gangulo, amin = p[:8]
        base = json.loads(PESOS.read_text())
        base[0], base[2], base[3], base[4] = vmax, k, umbral, beta
        if len(p) > 8:
            base[1], base[5], base[6], base[7] = p[8:12]
        self.pulso = p[12:20]
        if len(p) == 22:
            self.ganancias = tuple(p[20:])
        self.ciclo = 0
        super().__init__(s, a, base, meta)
        self.minima = amin

    def __call__(self, obs):
        u = super().__call__(obs)
        if self.freno is None:
            return u
        d = self.s.d
        r = d.body("muestra").xmat
        x = self.gx * d.joint("longitudinal").qvel[0] + self.gangulo * r[2]
        y = self.gy * d.joint("lateral").qvel[0] - self.gangulo * r[5]
        if len(self.pulso) and self.ciclo < 40:
            j, t = divmod(self.ciclo, 8)
            xy = np.array([[0.0, 0.0], *np.reshape(self.pulso, (4, 2)), [0.0, 0.0]])
            dx, dy = (1 - t / 8) * xy[j] + t / 8 * xy[j + 1]
            x += dx
            y += dy
            self.ciclo += 1
        u = u.copy()
        u[4:8] += np.clip(x, -0.35, 0.35)
        u[:4] += np.clip(y, -0.35, 0.35)
        return u


class Reparto(Frenado):
    """Centrar el tronco sobre los apoyos una vez iniciada la frenada."""

    def __init__(self, sim, actor, p, referencia, meta, ajuste):
        super().__init__(sim, actor, p, referencia)
        self.destino = meta
        self.ajuste = ajuste[:3]
        self.lateral = ajuste[3]
        self.integral = np.zeros(2)
        self.pasos_freno = 0

    def __call__(self, obs):
        u = super().__call__(obs)
        if self.freno is None:
            return u
        self.pasos_freno += 1
        inicio, gx, gy = self.ajuste
        if self.pasos_freno >= inicio:
            x, y = self.s.d.qpos[:2]
            paso = np.clip([(self.destino - x) * gx, y * gy], -0.016, 0.016)
            self.integral = np.clip(self.integral + paso, -0.65, 0.65)
            u[4:8] += self.integral[0]
            u[:4] += self.integral[1]
        return u


def correr(
    sim,
    actor,
    masa=0.5,
    seed=220000,
    suelo="normal",
    variante="carga",
    captura=None,
    politica=None,
    fuente=2.65,
):
    if variante == "reparto":
        if politica is None:
            politica = json.loads((ROOT / "pesos/reparto.json").read_text())[suelo][
                min(15, max(0, int(masa * 4 + 0.5) - 1))
            ]
        politica, ajuste = politica
    if variante == "agil" and politica is None:
        politica = json.loads((ROOT / "pesos/agil.json").read_text())
    if variante == "estable" and politica is None:
        politica = json.loads((ROOT / "pesos/estable.json").read_text())
    if variante == "carga" and politica is None:
        politica = json.loads(PESOS.read_text())
    if variante == "amortiguada" and politica is None:
        politica = json.loads((ROOT / "pesos/frenado.json").read_text())
    if isinstance(politica, dict):
        politica = politica[suelo]
        if variante == "agil" and isinstance(politica[0], list):
            # Perfil más próximo en intervalos de 250 g, con corrección continua de masa.
            politica = politica[min(len(politica) - 1, max(0, int(masa * 4 + 0.5) - 1))]
    perfil = None
    referencia = fuente
    if politica is not None and len(politica) in (24, 26):
        if len(politica) == 26:
            perfil = politica[24:]
        referencia += politica[22] + politica[23] * (masa - 2)
        politica = politica[:22]
    t = (
        Reparto(sim, actor, politica, referencia, fuente, ajuste)
        if variante == "reparto"
        else (
            Frenado if variante in ("amortiguada", "estable", "agil") else Transporte
        )(sim, actor, politica, referencia)
    )
    t.perfil = perfil
    f = sim.ejecutar(t, (0, 0, 0), seed, suelo, captura, pasos=450, medir=t.medir)
    fin = f[-50:]
    err = max(float(np.hypot(x["x"] - fuente, x["y"])) for x in fin)
    estable = max(x["vel"] for x in fin) <= 0.03 and max(x["omega"] for x in fin) <= 0.1
    pico = max(x["balanceo"] for x in f)
    rms = float(np.mean([x["balanceo"] ** 2 for x in f]) ** 0.5)
    llega = next((x["t"] for x in f if x["fase"] == "freno"), 9.0)
    exito = (
        not f[-1]["caida"]
        and estable
        and err <= 0.1
        and len(f) == 450
        and t.fase == "freno"
    )
    parada = None
    if exito:
        for x in reversed(f):
            if (
                x["fase"] != "freno"
                or x["vel"] > 0.03
                or x["omega"] > 0.1
                or np.hypot(x["x"] - fuente, x["y"]) > 0.1
            ):
                break
            parada = x["t"]
    freno = [x["balanceo"] for x in f if x["fase"] == "freno"]
    zona = [x["balanceo"] for x in f if x["x"] >= fuente - 0.65]
    return dict(
        variante=variante,
        semilla=seed,
        masa=masa,
        suelo=suelo,
        meta=fuente,
        exito=exito,
        caida=f[-1]["caida"],
        error=err,
        estable=estable,
        pico=pico,
        pico_freno=max(freno, default=None),
        pico_zona=max(zona, default=None),
        rms_freno=float(np.mean(np.square(freno)) ** 0.5) if freno else None,
        rms=rms,
        freno_s=llega,
        parada_s=parada,
        final=max(x["balanceo"] for x in fin),
        trabajo_J=f[-1]["trabajo_J"],
    ), f
