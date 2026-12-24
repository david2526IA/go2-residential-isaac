"""Entrada de odometría para las políticas G01. PhysX mantiene el estado físico."""

import json
from types import SimpleNamespace

import numpy as np

from protocolo import ROOT

CARGAS = ("transporte", "amortiguada", "estable", "agil", "centrado")
MARCHAS = ("trote", "cem", "ppo_base", "ppo_altura", "silencio", "precision")
PLANES = ("tripode", "continua")
DESCARGAS = ("ventral", "dorsal", "frontal", "cinta", "formatos", "precision_cinta")
MODOS = (
    *DESCARGAS,
    "reparto",
    "inspeccion",
    "cortes",
    "rescate",
    "averia",
    *CARGAS,
    *MARCHAS,
    *PLANES,
    "cruce",
    "robusta",
)
PATAS = ("FL", "FR", "RL", "RR")


class Odometria:
    def __init__(self):
        # Los controladores heredados consultan exclusivamente posición y matriz del tronco.
        self.d = self
        self.m = self
        self.id = 0
        self.qpos = np.zeros(3)
        self.xmat = np.eye(3).ravel()

    def joint(self, name):
        return SimpleNamespace(
            qvel=[self.omega[{"longitudinal": 1, "lateral": 0}[name]]]
        )

    def body(self, name):
        if name == "muestra":
            return self.muestra
        if name != "base":
            raise KeyError(name)
        return self


class Ensayo:
    def __init__(self, modo, pata, actor, muestra=None, masa=1.0):
        from cortes import Intermitente
        from cuatro import Continuar
        from mision import Mision

        self.odom = Odometria()
        self.modo = modo
        self.pata = pata
        self.rescate = modo in ("rescate", "averia", *PLANES)
        self.pasos = 550 if self.rescate else 400
        self.muestra = muestra
        self.balanceo = 0.0
        if modo in MARCHAS:
            from evaluar import controlador
            from lectura import PESOS, Aproximacion
            from silencio import Silencio

            self.agente = actor
            if modo == "silencio":
                self.agente = Silencio(
                    actor, json.loads((ROOT / "pesos/silencio.json").read_text())
                )
            elif modo == "precision":
                self.agente = Aproximacion(
                    self.odom, actor, 2.65, json.loads(PESOS.read_text())
                )
            else:
                self.agente = controlador(modo)
        elif modo in CARGAS:
            from carga import Frenado, Reparto, Transporte

            self.pasos = 450
            fichero = {
                "transporte": "carga",
                "amortiguada": "frenado",
                "centrado": "reparto",
            }.get(modo, modo)
            p = json.loads((ROOT / "pesos" / f"{fichero}.json").read_text())
            if isinstance(p, dict):
                p = p["normal"]
            if modo in ("agil", "centrado") and isinstance(p[0], list):
                p = p[int(masa * 4) - 1]
            if modo == "centrado":
                p, ajuste = p
            ref = 2.65
            perfil = None
            if len(p) in (24, 26):
                if len(p) == 26:
                    perfil = p[24:]
                ref += p[22] + p[23] * (masa - 2)
                p = p[:22]
            if modo == "centrado":
                self.agente = Reparto(self.odom, actor, p, ref, 2.65, ajuste)
            else:
                self.agente = (Transporte if modo == "transporte" else Frenado)(
                    self.odom, actor, p, ref
                )
            self.agente.perfil = perfil
        elif modo in ("inspeccion", "robusta", "cruce"):
            self.freno = None
            self.lateral = -1.05
            if modo == "cruce":
                self.pasos = 610
            self.agente = Mision(
                self.odom,
                actor,
                2.65,
                1.1,
                1225,
                "robusta" if modo == "robusta" else "completa",
                1.0,
            )
        elif modo == "cortes":
            p = json.loads((ROOT / "pesos/cortes.json").read_text())["parametros"]
            self.agente = Intermitente(self.odom, actor, 1225, p)
            self.agente.fuente = 2.65
            self.agente.lado = 1.1
        elif self.rescate:
            if modo in PLANES:
                from isaac_marcha import Plan

                self.plan = Plan(pata, modo == "continua")
                self.pasos = 108 + len(self.plan.q)
            cfg = json.loads((ROOT / "pesos/cuatro.json").read_text())[pata]
            par = 0.55 if modo == "rescate" else 0.0
            self.agente = Continuar(
                self.odom, actor, 1225, par, 0.0, cfg["posturas"], pata
            )
            for name in ("duracion", "plegado", "postura_freno", "refuerzo", "ajuste"):
                if name in cfg:
                    setattr(self.agente, name, cfg[name])
            self.agente.relocalizar = True
        else:
            raise ValueError(modo)

    def paso(self, it, robot, p, rot, obs):
        self.odom.qpos[:] = p
        self.odom.xmat = rot.as_matrix().ravel()
        if self.rescate and 65 <= it < 71 and self.agente.detectada is None:
            # Perturbación física reproducible. El regulador no modifica la pose.
            robot.set_velocities(angular_velocities=np.array([[12.0, 0, 0]], dtype="f"))
            robot.set_dof_max_efforts(
                23.5 * self.agente.par, dof_indices=self.agente.indices
            )
        if self.modo in PLANES and it >= 108:
            return self.plan.paso(it - 108, p, rot, obs), self.modo
        if self.modo in MARCHAS:
            if self.modo != "precision":
                obs[9] = np.clip(1.7 * (2.65 - p[0]), 0, 0.52)
            return self.agente(obs), self.modo
        if self.modo in CARGAS:
            from scipy.spatial.transform import Rotation

            q = self.muestra.get_world_poses()[1].numpy()[0]
            r = Rotation.from_quat(np.roll(q, -1)).as_matrix()
            self.odom.muestra = SimpleNamespace(xmat=r.ravel())
            self.odom.omega = (
                rot.inv().apply(self.muestra.get_velocities()[1].numpy()[0]) - obs[3:6]
            )
            self.balanceo = max(
                self.balanceo, float(np.degrees(np.arccos(np.clip(r[2, 2], -1, 1))))
            )
            return self.agente(obs), self.agente.fase
        if self.modo == "cruce" and 0.58 < p[0] < 1.53 and self.lateral < 0.85:
            if self.freno is None:
                self.freno = obs[-12:].copy()
            self.freno *= 0.79
            return self.freno, "Ceder el paso"
        a = self.agente(obs)
        if self.rescate:
            return a, self.agente.fase
        corte = self.modo == "cortes" and self.agente.cortes[it]
        return (
            a,
            "Sin señal"
            if corte
            else "Frenar"
            if self.agente.parada.freno is not None
            else "Inspección",
        )
