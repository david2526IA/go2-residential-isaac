"""Seguimiento articular en PhysX. Convenciones de las referencias originales de G01."""

import numpy as np

from protocolo import REPOSO, ROOT


def desviacion(ref, p, rot, obs):
    # MuJoCo guarda las articulaciones por pata y la velocidad lineal en el mundo.
    orden = np.arange(12).reshape(3, 4).T.ravel()
    from scipy.spatial.transform import Rotation

    dr = Rotation.from_quat(np.roll(ref[3:7], -1)).inv() * rot
    return np.r_[
        p - ref[:3],
        dr.as_rotvec(),
        (obs[12:24] + REPOSO)[orden] - ref[7:19],
        rot.apply(obs[:3]) - ref[19:22],
        obs[3:6] - ref[22:25],
        obs[24:36][orden] - ref[25:37],
    ]


class Plan:
    def __init__(self, pata, continua):
        with np.load(ROOT / f"pesos/continua/{pata}.npz", allow_pickle=False) as data:
            self.q = data["q"]
            self.ref = data["ref"]
            self.k = data["K"] if continua else None
        self.indices = np.arange(3) * 4 + ("FL", "FR", "RL", "RR").index(pata)

    def paso(self, j, p, rot, obs):
        q = self.q[j].copy()
        if self.k is not None:
            u = np.clip(-self.k[j] @ desviacion(self.ref[j], p, rot, obs), -0.35, 0.35)
            u[self.indices] = 0
            q += u
        return 4 * (q - REPOSO)
