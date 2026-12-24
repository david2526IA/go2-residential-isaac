"""Banco de descarga PhysX. Una pista basculante con velocidad superficial."""

import json

import numpy as np
from isaacsim.core.experimental.prims import RigidPrim
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

from isaac_carga import caja
from isaac_control import curva
from protocolo import ROOT


def pesos(nombre):
    return json.loads((ROOT / "pesos" / f"{nombre}.json").read_text())


def cuerpo(stage, path, pos, mass):
    body = UsdGeom.Xform.Define(stage, path)
    body.AddTranslateOp().Set(pos)
    body.AddOrientOp().Set(Gf.Quatf(1))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(mass)
    return body.GetPrim()


def union(stage, kind, name, a, b, pos):
    j = kind.Define(stage, name)
    if name == "/Reten":
        j.CreateCollisionEnabledAttr(True)
    j.CreateExcludeFromArticulationAttr(True)
    j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pos))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    return j


class Descarga:
    pasos = 750
    rescate = False

    def __init__(self, stage, modo, index):
        self.modo = modo
        self.pasos = 900 if modo == "dorsal" else 750
        self.parada = self.suelta = None
        self.ventral = modo == "ventral"
        self.signo = -1 if modo == "dorsal" else 1
        self.belt = modo in ("cinta", "formatos", "precision_cinta")
        self.surface = None
        self.motor = pesos("cinta")["parametros"]
        self.masa = (1.0, 1.75, 2.5)[index]
        self.tipo = "SML"[index] if modo in ("formatos", "precision_cinta") else "M"
        self.frenada = 0.50
        self.size = {
            "S": (0.110, 0.080, 0.080),
            "M": (0.131, 0.099, 0.113),
            "L": (0.180, 0.140, 0.120),
        }[self.tipo]
        self.meta = 3.35
        self.obj = self.meta - (0 if self.ventral else 1.005 * self.signo)
        self.giro = 0.0
        if modo in ("formatos", "precision_cinta"):
            f = pesos("formatos")
            k = f["seleccion"][f"{self.tipo}{self.masa}"]
            if modo == "precision_cinta":
                k, dx, self.giro = pesos("precision_cinta")[
                    f"{self.tipo}-{self.masa}-normal"
                ]
                self.obj -= dx
            self.motor = f["candidatos"][k]
        self.params = pesos("descarga")["parametros"]
        self.vel = 0.0
        self.rebote = 0.0
        self.contacto = False
        soporte = "/Go2/base"
        altura = -0.135 if self.ventral else 0.145
        offset = altura
        if not self.ventral:
            soporte = "/Rampa"
            body = cuerpo(
                stage, soporte, (0.55 if modo == "dorsal" else 0, 0, 0.4 + altura), 0.39
            )
            pista = caja(
                stage, "/Rampa/Pista", (0.39 * self.signo, 0, 0), (1.10, 0.194, 0.016)
            )
            pista.MakeVisible()
            pista.CreateDisplayColorAttr([(0.045, 0.065, 0.078)])
            for i, y in enumerate((-0.094, 0.094)):
                r = caja(
                    stage,
                    f"/Rampa/Guia{i}",
                    (0.39 * self.signo, y, 0.015),
                    (1.10, 0.006, 0.035),
                )
                r.MakeVisible()
                r.CreateDisplayColorAttr([(0.79, 0.33, 0.045)])
            j = union(
                stage,
                UsdPhysics.RevoluteJoint,
                "/Eje",
                "/Go2/base",
                soporte,
                (0, 0, altura),
            )
            j.CreateAxisAttr("Y")
            d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
            d.CreateStiffnessAttr(3.0)
            d.CreateDampingAttr(0.06)
            d.CreateMaxForceAttr(18.0)
            self.angulo = d.CreateTargetPositionAttr(0.0)
            offset = 0.011 + self.size[2] / 2
            if self.belt:
                api = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(body)
                self.surface = api.CreateSurfaceVelocityAttr(Gf.Vec3f(0))
            mat = UsdShade.Material.Define(stage, "/Deslizante")
            m = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
            fr = 0.21 if self.belt else 0.20
            m.CreateStaticFrictionAttr(fr + 0.03)
            m.CreateDynamicFrictionAttr(fr)
            PhysxSchema.PhysxMaterialAPI.Apply(
                mat.GetPrim()
            ).CreateFrictionCombineModeAttr("min")
            UsdShade.MaterialBindingAPI.Apply(pista.GetPrim()).Bind(
                mat, materialPurpose="physics"
            )
        z = 0.4 + offset + (0 if self.ventral else altura)
        cuerpo(stage, "/Bulto", (0.55 if modo == "dorsal" else 0, 0, z), self.masa)
        b = caja(stage, "/Bulto/Carton", (0, 0, 0), self.size)
        b.MakeVisible()
        b.CreateDisplayColorAttr([(0.56, 0.30, 0.124)])
        tape = UsdGeom.Cube.Define(stage, "/Bulto/Cinta")
        tape.CreateSizeAttr(1.0)
        tape.AddScaleOp().Set((0.03, self.size[1] + 0.001, self.size[2] + 0.001))
        tape.CreateDisplayColorAttr([(0.22, 0.123, 0.051)])
        self.lock = union(
            stage, UsdPhysics.FixedJoint, "/Reten", soporte, "/Bulto", (0, 0, offset)
        ).CreateJointEnabledAttr(True)
        self.bulto = RigidPrim("/Bulto")

    def posicion(self):
        return self.bulto.get_world_poses()[0].numpy()[0].copy()

    def paso(self, it, robot, p, rot, obs):
        t = it * 0.02
        margen, flex, sesgo, duracion = self.params
        pos = self.posicion()
        w, x, y, z = self.bulto.get_world_poses()[1].numpy()[0]
        normal = np.array(
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]
        )
        hueco = pos[2] - abs(normal) @ self.size / 2
        if self.suelta is not None:
            if hueco < 0.003:
                self.contacto = True
            if self.contacto:
                self.rebote = max(self.rebote, float(hueco))
        if self.parada is None and p[0] >= self.obj - margen:
            self.parada = t
            self.ultimo = obs[-12:].copy()
            robot.set_dof_gains(60.0, 1.6)
        if self.parada is None:
            obs[9:12] = [
                min(0.6, max(0.3, (self.obj - p[0]) * 1.3)) * curva(t / 0.65),
                np.clip(-2 * p[1], -0.22, 0.22),
                -3 * rot.as_matrix()[1, 0] + self.giro,
            ]
            return self.actor(obs), "Aproximación"
        u = t - self.parada
        v = u - 1 - duracion
        self.ultimo *= 0.90
        h = curva((u - 1) / duracion) * (
            1 - curva((v - (0.4 if self.ventral else 4.6)) / 1.2)
        )
        if not self.ventral:
            h *= self.motor[3] if self.belt else 0.86
            theta = (
                (0.45 if self.belt else 0.395)
                * curva((v + 0.7) / 0.55)
                * (1 - curva((v - 4.6) / 0.8))
            )
            self.angulo.Set(float(np.degrees(theta) * self.signo))
            if self.belt:
                rapido, lento, inicio, _, _ = self.motor[:5]
                dist = float(pos[0] - p[0]) - self.frenada
                self.vel = (
                    (rapido + (lento - rapido) * curva((dist - inicio) / 0.12))
                    * curva((v + 0.48) / 0.45)
                    if not self.contacto and v < 4.6
                    else 0.0
                )
                self.surface.Set(Gf.Vec3f(-float(self.vel), 0, 0))
        if (
            self.suelta is None
            and (v >= 0 if self.ventral else v >= -0.70)
            and -obs[8] > 0.98
        ):
            self.lock.Set(False)
            self.suelta = t
        target = np.array(
            [0] * 4 + [flex + sesgo] * 2 + [flex - sesgo] * 2 + [-2 * flex] * 4
        )
        return (
            self.ultimo + 4 * h * target,
            "Recoger"
            if self.contacto
            else "Depositar"
            if self.suelta is not None
            else "Descenso",
        )

    def resultado(self):
        pos = self.posicion()
        q = self.bulto.get_world_poses()[1].numpy()[0]
        return {
            "formato": self.tipo,
            "carga_kg": self.masa,
            "posicion_bulto": pos.tolist(),
            "error": float(np.linalg.norm(pos[:2] - [self.meta, 0])),
            "suelta": self.suelta,
            "rebote_m": self.rebote,
            "depositado": bool(
                self.contacto
                and abs(pos[2] - self.size[2] / 2) < 0.01
                and sum(q[1:3] ** 2) < 0.01
            ),
        }
