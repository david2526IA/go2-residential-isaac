"""Ejecución física en MuJoCo. La red opera a 50 Hz y el actuador a 500 Hz."""

import mujoco as mj
import numpy as np

from protocolo import ARTICULACIONES, DT, PASOS, REPOSO, ROOT

SUELOS = {"normal": 0.8, "deslizante": 0.35, "adherente": 1.0, "resaltes": 0.8}


class Go2:
    def __init__(self, escena=None):
        spec = mj.MjSpec.from_file(str(ROOT / "unitree_go2/scene.xml"))
        for i in range(5):
            spec.worldbody.add_geom(
                name=f"resalte{i}",
                type=mj.mjtGeom.mjGEOM_BOX,
                size=[0.065, 2.0, 0.01],
                pos=[0.72 + i * 0.55, 0, 0.01],
                rgba=[0.93, 0.55, 0.18, 1.0],
            )
        if escena:
            escena(spec)
        m = self.m = spec.compile()
        self.resaltes = [m.geom(f"resalte{i}").id for i in range(5)]
        self.d = mj.MjData(m)
        self.q = np.array([m.joint(n).qposadr[0] for n in ARTICULACIONES])
        self.v = np.array([m.joint(n).dofadr[0] for n in ARTICULACIONES])
        self.u = np.array(
            [m.actuator(n.removesuffix("_joint")).id for n in ARTICULACIONES]
        )
        assert m.nu == 12 and np.isclose(m.opt.timestep * 10, DT)
        # El par ya incorpora la regulación PD. Evitar el amortiguamiento pasivo duplicado.
        m.dof_damping[self.v] = 0
        m.dof_frictionloss[self.v] = 0
        m.dof_armature[self.v] = 0.003
        self.pies = [m.geom(n).id for n in ("FL", "FR", "RL", "RR")]

    def estado(self):
        d = self.d
        rot = d.body("base").xmat.reshape(3, 3)
        return rot.T @ d.qvel[:3], d.qvel[3:6], -rot[2]

    def ejecutar(
        self,
        actor,
        orden,
        semilla=100,
        suelo="normal",
        captura=None,
        pasos=PASOS,
        medir=None,
        vibracion=False,
        entorno=None,
        rescate=None,
    ):
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        rng = np.random.default_rng(semilla)
        m.geom_friction[self.pies, 0] = SUELOS[suelo]
        # Modificar el plano de contacto mediante su máscara, sin mover geometría estática.
        activo = suelo == "resaltes"
        m.geom_contype[self.resaltes] = int(activo)
        m.geom_conaffinity[self.resaltes] = int(activo)
        m.geom_rgba[self.resaltes, 3] = int(activo)
        d.qpos[2] = 0.4
        d.qpos[self.q] = REPOSO + rng.uniform(-0.025, 0.025, 12)
        mj.mj_forward(m, d)
        accion = np.zeros(12)
        kp, kd = getattr(actor, "ganancias", (25.0, 0.5))
        filas = []
        trabajo = 0.0
        for i in range(pasos):
            vel, omega, g = self.estado()
            obs = np.concatenate(
                (vel, omega, g, orden, d.qpos[self.q] - REPOSO, d.qvel[self.v], accion)
            )
            if actor is not None:
                accion = actor(obs)
            destino = REPOSO + 0.25 * accion
            if getattr(actor, "objetivo_directo", None) is not None:
                destino = actor.objetivo_directo
            aceleracion = 0.0
            for _ in range(10):
                dq = d.qvel[self.v]
                par = kp * (destino - d.qpos[self.q]) - kd * dq
                if rescate:
                    rescate.compensar(par)
                # Curva par-velocidad del actuador DC de Isaac Lab.
                limite = np.clip(dq / 30, -1.0, 1.0)
                par = np.clip(
                    par,
                    -23.5 * np.minimum(1, 1 + limite),
                    23.5 * np.minimum(1, 1 - limite),
                )
                if rescate:
                    rescate.actuar(d, par, i)
                d.ctrl[self.u] = par
                trabajo += float(np.maximum(par * dq, 0).sum()) * m.opt.timestep
                if entorno:
                    entorno.mover(d)
                mj.mj_step(m, d)
                if entorno:
                    entorno.contactos(d)
                if vibracion:
                    aceleracion += float(d.qacc[2]) ** 2
            vel, omega, g = self.estado()
            inclinacion = float(np.degrees(np.arccos(np.clip(-g[2], -1, 1))))
            caida = bool(d.qpos[2] < 0.15 or inclinacion > 60)
            filas.append(
                dict(
                    t=round((i + 1) * DT, 3),
                    x=float(d.qpos[0]),
                    y=float(d.qpos[1]),
                    z=float(d.qpos[2]),
                    vx=float(vel[0]),
                    vy=float(vel[1]),
                    giro=float(omega[2]),
                    inclinacion=inclinacion,
                    trabajo_J=trabajo,
                    caida=caida,
                )
            )
            if vibracion:
                filas[-1]["az_rms"] = (aceleracion / 10) ** 0.5
            if medir:
                medir(m, d, filas[-1])
            if captura and (i % 2 == 1 or (caida and not rescate)):
                captura(m, d, filas[-1])
            if caida and not rescate:
                break
        return filas
