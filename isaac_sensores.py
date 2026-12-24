"""Cámaras y sensor de barrido RTX nativos de Isaac Sim 6."""

import carb
import cv2
import numpy as np
import omni.replicator.core as rep
from isaacsim.sensors.experimental.rtx import (
    Lidar,
    LidarSensor,
    parse_generic_model_output_data,
)
from pxr import Gf, UsdGeom, UsdLux


class Vista:
    def __init__(self, stage, root, app, profundidad=False):
        self.app = app
        self.stage = stage
        self.root = root
        dom = UsdLux.DomeLight.Define(stage, "/LuzCielo")
        dom.CreateTextureFileAttr(str(root / "escenario/residencial/cielo.hdr"))
        dom.CreateIntensityAttr(535.0)
        sun = UsdLux.DistantLight.Define(stage, "/Sol")
        sun.CreateIntensityAttr(2290.0)
        sun.CreateAngleAttr(1.1)
        sun.CreateColorAttr(Gf.Vec3f(1, 0.85, 0.67))
        sun.AddRotateXYZOp().Set((37, -32, -19))
        self.cams = []
        self.products = []
        for name, f in [("Seguimiento", 31), ("Cenital", 30)]:
            c = UsdGeom.Camera.Define(stage, "/" + name)
            c.CreateFocalLengthAttr(f)
            c.CreateHorizontalApertureAttr(32.0)
            c.CreateClippingRangeAttr((2.72 if name == "Cenital" else 0.035, 100))
            op = c.AddTransformOp()
            rp = rep.create.render_product("/" + name, (800, 640))
            self.products.append(rp)
            rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach([rp])
            self.cams.append((op, rgb))
        if profundidad:
            c = UsdGeom.Camera.Define(stage, "/Go2/base/Profundidad")
            c.CreateFocalLengthAttr(10.0)
            c.CreateHorizontalApertureAttr(21.0)
            c.CreateVerticalApertureAttr(12.6)
            c.CreateClippingRangeAttr((0.05, 4.0))
            c.AddTransformOp().Set(
                Gf.Matrix4d()
                .SetLookAt(
                    Gf.Vec3d(0.31, 0, 0.042),
                    Gf.Vec3d(1.31, 0, 0.042),
                    Gf.Vec3d(0, 0, 1),
                )
                .GetInverse()
            )
            rp = rep.create.render_product("/Go2/base/Profundidad", (200, 120))
            self.products.append(rp)
            self.depth = rep.AnnotatorRegistry.get_annotator("distance_to_camera")
            self.depth.attach([rp])
        self.lidar = Lidar(
            "/Go2/base/Lidar",
            translations=[[0.31, 0, -0.038]],
            tick_rate=10,
            accumulate_outputs=True,
        )
        from perfil_l2 import configurar

        configurar(self.lidar.prims[0])
        self.sensor = LidarSensor(self.lidar, annotators=["generic-model-output"])
        for attr in self.lidar.prims[0].GetAttributes():
            if (
                "omni:sensor:Core" in attr.GetName()
                and "emitterState" not in attr.GetName()
            ):
                print("G01 attr", attr.GetName(), attr.Get(), flush=True)

    def render(self, p):
        for (op, _), delta, up in zip(
            self.cams, [(1.34, -2.05, 0.67), (0, 0, 3.8)], [(0, 0, 1), (0, 1, 0)]
        ):
            target = Gf.Vec3d(float(p[0]), float(p[1]), 0.34)
            op.Set(
                Gf.Matrix4d()
                .SetLookAt(target + Gf.Vec3d(*delta), target, Gf.Vec3d(*up))
                .GetInverse()
            )
        settings = carb.settings.get_settings()
        settings.set_bool("/app/player/playSimulations", False)
        self.app.update()
        settings.set_bool("/app/player/playSimulations", True)
        data, _ = self.sensor.get_data("generic-model-output")
        if data is None or not data.size:
            return None
        return parse_generic_model_output_data(data)

    def images(self):
        ims = [a.get_data() for _, a in self.cams]
        if any(im is None or im.size == 0 for im in ims):
            return None
        return [cv2.cvtColor(im, cv2.COLOR_RGBA2BGR) for im in ims]


def barrido(gmo, p, rot):
    """Convierte azimut, elevación y distancia de GenericModelOutput al marco de la acera."""
    mask = (gmo.z >= 0.05) & (gmo.z < 8) & np.isfinite(gmo.z)
    az = np.deg2rad(gmo.x[mask])
    el = np.deg2rad(gmo.y[mask])
    d = gmo.z[mask]
    h = d * np.cos(el)
    local = np.column_stack((h * np.cos(az), h * np.sin(az), d * np.sin(el)))
    world = (local + np.array([0.31, 0, -0.038], dtype="f")) @ rot.as_matrix().astype(
        "f"
    ).T + p
    ok = (world[:, 2] > 0.08) & (world[:, 2] < 1.7) & (d > 0.32)
    az = az[ok]
    dist = d[ok]
    deg = np.deg2rad(25)

    def minimo(sector):
        return round(float(dist[sector].min()), 3) if sector.any() else None

    metrics = {
        "t_lidar": round(gmo.timestampNs * 1e-9, 5),
        "retornos": len(d),
        "filtrados": len(dist),
        "frente": minimo(np.abs(az) <= deg),
        "izquierda": minimo((az > deg) & (az <= np.pi / 2)),
        "derecha": minimo((az < -deg) & (az >= -np.pi / 2)),
        "minimo": minimo(np.ones(len(dist), bool)),
    }
    return world[ok], local[ok][:: max(1, len(dist) // 1800)], metrics
