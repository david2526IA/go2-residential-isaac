"""Go2 en PhysX. Ejecutar con el intérprete de Isaac Sim 6."""

import json
import os
import time
import traceback
from pathlib import Path

import numpy as np
from isaacsim import SimulationApp

from protocolo import ARTICULACIONES, REPOSO, Actor

motion = (
    [
        "--/renderer/raytracingMotion/enabled=true",
        "--/renderer/raytracingMotion/enableHydraEngineMasking=true",
        "--/renderer/raytracingMotion/enabledForHydraEngines=0,1,2,3,4",
    ]
    if os.getenv("MOTION_BVH") == "1"
    else []
)
exp = ""
if os.getenv("FISICA") == "1":
    lab = Path(os.environ.get("ISAACLAB", Path.home() / "IsaacLab"))
    path = lab / "apps/isaaclab.python.headless.kit"
    if path.exists():
        out = Path(__file__).resolve().parent / "salidas/rtx/g01_fisica.kit"
        out.write_text(
            "".join(
                l
                for l in path.read_text().splitlines(True)
                if not l.startswith('"isaaclab')
            )
        )
        exp = str(out)
        motion += [
            "--enable",
            "isaacsim.core.experimental.prims",
            "--enable",
            "isaacsim.core.simulation_manager",
        ]
app = SimulationApp(
    {
        "headless": True,
        "limit_cpu_threads": 6,
        "renderer": "RaytracedLighting",
        "width": 640,
        "height": 360,
        "multi_gpu": False,
        "disable_viewport_updates": True,
        "extra_args": motion
        + [
            "--/rtx/rendermode=RaytracedLighting",
            "--/physics/numThreads=1",
            "--/app/asyncRendering=false",
            "--/rtx/materialDb/syncLoads=true",
            "--/rtx/hydra/materialSyncLoads=true",
        ],
    },
    experience=exp,
)
import isaacsim.core.experimental.utils.app as au
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager as Sim
from pxr import Gf, PhysxSchema
from scipy.spatial.transform import Rotation

root = Path(__file__).resolve().parent
cache = root / "salidas/rtx"
stage = omni.usd.get_context().get_stage()


def log(*a):
    print("G01", *a, flush=True)


def main():
    Sim.setup_simulation(dt=0.005, device="cpu")
    from isaac_carga import barrio, fisica, registrar_contactos
    from isaac_control import Ruta

    portales = ((3.0, 9.0), (3.0, 15.0), (9.0, 15.0))[int(os.getenv("RUTA", "0"))]
    masas = ((0.35, 0.55), (0.45, 0.45), (0.55, 0.35))[int(os.getenv("CARGA", "1"))]
    from isaac_politicas import CARGAS, DESCARGAS, MODOS, PATAS, Ensayo

    modo = os.getenv("MODO", "reparto")
    pata = os.getenv("PATA", "FR")
    if modo not in MODOS or pata not in PATAS:
        raise ValueError("Configuración desconocida")
    reparto = modo == "reparto"
    if reparto and os.getenv("FISICA"):
        raise ValueError("El reparto necesita LiDAR RTX")
    sensor = os.getenv("SENSOR", "rtx") if reparto else "rtx"
    if sensor not in ("rtx", "fusion", "camara", "lidar"):
        raise ValueError(sensor)
    ruta = Ruta(
        portales,
        json.loads((root / "resultados/vision/politica.json").read_text())["p"]
        if sensor != "rtx"
        else None,
    )
    obstaculo = (5.4, 0.0)
    go = stage.DefinePrim("/Go2", "Xform")
    go.GetReferences().AddReference(str(cache / "go2.usd"))
    go.GetAttribute("xformOp:translate").Set(
        Gf.Vec3d(0.55 if modo == "dorsal" else 0, 0, 0.4)
    )
    PhysxSchema.PhysxArticulationAPI.Apply(
        stage.GetPrimAtPath("/Go2/base")
    ).CreateEnabledSelfCollisionsAttr(False)
    drives, locks, paquetes = fisica(stage, masas if reparto else None, obstaculo)
    from isaac_carga import carro, pendulo

    movil = carro(stage) if modo == "cruce" else None

    masa = (0.5, 1.0, 2.0)[int(os.getenv("CARGA", "1"))]
    muestra = pendulo(stage, masa) if modo in CARGAS else None
    descarga = None
    if modo in DESCARGAS:
        from isaac_descarga import Descarga

        descarga = Descarga(stage, modo, int(os.getenv("CARGA", "1")))
    vis = None
    if not os.getenv("FISICA"):
        barrio(stage, cache, obstaculo, reparto)
        from isaac_sensores import Vista, barrido

        vis = Vista(stage, root, app, sensor in ("fusion", "camara"))
    contactos = set()
    suscripcion = registrar_contactos(stage, contactos)
    robot = Articulation("/Go2")
    au.play(commit=True)
    Sim.initialize_physics()
    log(robot.dof_names)
    idx = [robot.dof_names.index(s) for s in ARTICULACIONES]
    robot.set_dof_gains(25.0, 0.5)
    robot.set_dof_positions(REPOSO.astype("f")[None, :], dof_indices=idx)
    robot.set_dof_position_targets(REPOSO.astype("f")[None, :], dof_indices=idx)
    actor = Actor()
    ensayo = None if reparto else descarga or Ensayo(modo, pata, actor, muestra, masa)
    if descarga:
        descarga.actor = actor
    if modo in ("trote", "cem"):
        robot.set_dof_gains(*ensayo.agente.ganancias)
    a = np.zeros(12)
    nube = None
    quiet = False
    import cv2

    carpeta = cache / os.getenv("CORRIDA", "mision")
    carpeta.mkdir(exist_ok=True)
    file = (carpeta / "datos.ndjson").open("w")
    t0 = time.monotonic()
    pose_anterior = None
    tiempo = -1.0
    pico = 0.0
    metros = 0.0
    previo = None
    muestras = 0
    inicio_lidar = None
    marcas = []
    log("Inicio de control")
    for it in range(ensayo.pasos if ensayo else 4400):
        p, q = [v.numpy()[0].copy() for v in robot.get_world_poses()]
        rot = Rotation.from_quat(np.roll(q, -1))
        v, w = [rot.inv().apply(x.numpy()[0]) for x in robot.get_velocities()]
        g = rot.inv().apply([0, 0, -1])
        joints = robot.get_dof_positions().numpy()[0, idx]
        dq = robot.get_dof_velocities().numpy()[0, idx]
        t = it * 0.02
        yaw = rot.as_euler("xyz")[2]
        pico = max(pico, float(np.degrees(np.arccos(np.clip(-g[2], -1.0, 1.0)))))
        if previo is not None:
            metros += float(np.linalg.norm(p[:2] - previo))
        previo = p[:2].copy()
        if vis and it % 5 == 0:
            ret = vis.render(p)
            ims = vis.images()
            if (
                ims is not None
                and ret is not None
                and ret.numElements
                and ret.timestampNs > tiempo
                and pose_anterior is not None
            ):
                tiempo = ret.timestampNs
                pp, rr, info = pose_anterior
                nube, local, medidas = barrido(ret, pp, rr)
                if sensor in ("fusion", "camara"):
                    from isaac_vision import camara

                    cam = camara(pp, rr, vis.depth.get_data())
                    medidas.update(profundidad=len(cam), sensor=sensor)
                    nube = cam if sensor == "camara" else np.vstack([nube, cam])
                img = np.hstack(ims)
                nombre = f"{muestras:05d}.jpg"
                cv2.imwrite(str(carpeta / nombre), img, [cv2.IMWRITE_JPEG_QUALITY, 94])
                if inicio_lidar is None:
                    inicio_lidar = time.monotonic()
                # Plazos absolutos para no acumular la latencia de render.
                espera = inicio_lidar + muestras / 10 - time.monotonic()
                if espera > 0:
                    time.sleep(espera)
                ahora = time.monotonic()
                marcas.append(ahora)
                marcas = marcas[-21:]
                hz = (
                    (len(marcas) - 1) / (ahora - marcas[0]) if len(marcas) > 1 else None
                )
                info.update(
                    medidas,
                    imagen=nombre,
                    wall=round(ahora - t0, 5),
                    hz_wall=round(hz, 3) if hz else None,
                    perfil="L2-aprox",
                )

                info["nube"] = (local[::4, :2] * 100).astype(int).tolist()
                file.write(json.dumps(info) + "\n")
                file.flush()
                live = dict(info, carpeta=carpeta.name)
                (cache / "live.tmp").write_text(json.dumps(live))
                (cache / "live.tmp").replace(cache / "live.json")
                muestras += 1
            pose_anterior = (
                p,
                rot,
                {
                    "t": round(t, 3),
                    "x": float(p[0]),
                    "y": float(p[1]),
                    "z": float(p[2]),
                    "yaw": float(yaw),
                    "v": float(v[0]),
                    "accion": ruta.accion,
                    "sueltas": int(descarga.suelta is not None)
                    if descarga
                    else len(ruta.eventos),
                    **(
                        {
                            "bulto": descarga.posicion().tolist(),
                            "cinta_m_s": descarga.vel,
                        }
                        if descarga
                        else {}
                    ),
                    "desvio": ruta.desvio,
                    "modo": modo,
                    "paquetes": paquetes.get_world_poses()[0].numpy().tolist()
                    if reparto
                    else [],
                },
            )
        if it % 50 == 0:
            log(
                it,
                p.round(3),
                round(yaw, 3),
                ruta.accion,
                paquetes.get_world_poses()[0].numpy().round(3).flatten()
                if reparto
                else modo,
            )
        if movil is not None:
            ensayo.lateral = float(np.clip((t - 2.6) * 0.69, -1.05, 1.05))
            movil.Set(Gf.Vec3d(1.53, ensayo.lateral, 0.28))
        if ensayo:
            a, ruta.accion = ensayo.paso(
                it,
                robot,
                p,
                rot,
                np.r_[v, w, g, [0.0, 0.0, 0.0], joints - REPOSO, dq, a],
            )
            robot.set_dof_position_targets(
                (REPOSO + 0.25 * a).astype("f")[None, :], dof_indices=idx
            )
            Sim.step(steps=4)
            continue
        if it >= 25 and (tiempo < 0 or t - tiempo * 1e-9 > 0.45):
            log("Parada por ausencia de barrido")
            break
        if p[2] < 0.16 or ruta.fin:
            break
        cmd, stop = ruta.ordenar(t, p, yaw, nube, drives, locks)
        nube = None
        if stop != quiet:
            robot.set_dof_gains(58.0 if stop else 25.0, 1.9 if stop else 0.5)
            quiet = stop
        if stop:
            a *= 0.84
        else:
            a = actor(np.r_[v, w, g, cmd, joints - REPOSO, dq, a])
        robot.set_dof_position_targets(
            (REPOSO + 0.25 * a).astype("f")[None, :], dof_indices=idx
        )
        Sim.step(steps=4)
    if ensayo:
        file.close()
        er = float(np.linalg.norm(p[:2] - [2.65, 0]))
        upright = bool(p[2] > 0.22 and -g[2] > 0.9)
        cayo = bool(pico > 60)
        resumen = {
            "modo": modo,
            "pata": pata if ensayo.rescate else None,
            "tiempo": t,
            "metros": metros,
            "pico": pico,
            "fin": p.tolist(),
            "error": er,
            "carga_kg": masa if modo in CARGAS else None,
            "balanceo_grados": ensayo.balanceo if modo in CARGAS else None,
            "caida": cayo,
            "erguido": upright,
            "muestras": muestras,
            "real": time.monotonic() - t0,
            "exito": bool(
                er < 0.20 and upright and cayo == ensayo.rescate and not contactos
            ),
        }
        if descarga:
            resumen.update(descarga.resultado())
            resumen["exito"] = bool(
                resumen["depositado"]
                and resumen["error"] < 0.20
                and upright
                and not cayo
                and not contactos
            )
        (carpeta / "resultado.json").write_text(json.dumps(resumen, indent=2))
        log("FIN", resumen)
        au.stop()
        return
    log("FIN", it, p, ruta.eventos, paquetes.get_world_poses()[0].numpy())
    file.close()
    pos, ori = [j.numpy() for j in paquetes.get_world_poses()]
    errores = np.linalg.norm(
        pos[:, :2] - np.array([[x, 0.51] for x in ruta.destinos]), axis=1
    )
    exitos = (
        (errores < 0.20)
        & (np.abs(pos[:, 2] - 0.433) < 0.012)
        & ((ori[:, 1:3] ** 2).sum(axis=1) < 0.01)
    )
    resumen = {
        "modo": modo,
        "sensor": sensor,
        "contactos": sorted(contactos),
        "motion_bvh": bool(motion),
        "portales": portales,
        "masas": masas,
        "exito": bool(
            not contactos
            and muestras > 0
            and ruta.fin
            and exitos.all()
            and np.linalg.norm(p[:2]) < 0.35
            and pico < 60
        ),
        "tiempo": t,
        "metros": metros,
        "pico": pico,
        "fin": p.tolist(),
        "posiciones": pos.tolist(),
        "errores": errores.tolist(),
        "entregas": exitos.tolist(),
        "sueltas": ruta.eventos,
        "muestras": muestras,
        "real": time.monotonic() - t0,
    }
    (carpeta / "resultado.json").write_text(json.dumps(resumen, indent=2))
    au.stop()
    del suscripcion


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()
