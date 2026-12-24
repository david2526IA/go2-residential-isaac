"""Elementos físicos con masas en kg y longitudes en metros. Las mallas son solo visuales."""

from isaacsim.core.experimental.prims import RigidPrim
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade


def caja(stage, path, xyz, size):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    c.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    PhysxSchema.PhysxCollisionAPI.Apply(c.GetPrim()).CreateContactOffsetAttr(0.002)
    c.MakeInvisible()
    return c


def fisica(stage, masas, obstaculo):
    caja(stage, "/Suelo", (5, 0, -0.05), (80, 40, 0.1))
    caja(stage, "/Furgoneta", (-3.15, 0, 1.25), (4.9, 2, 2.5))
    caja(stage, "/Bordillo", (6, -1.34, 0.03), (48, 0.13, 0.06))
    caja(stage, "/Hidrante", (6.63, -1.03, 0.39), (0.32, 0.28, 0.78))
    for i, x in enumerate([3.0, 9.0, 15.0]):
        caja(stage, f"/Casa{i}", (x + 0.87, 4.35, 1.6), (5.3, 6, 3.2))
        caja(stage, f"/Buzon{i}", (x, 0.51, 0.1915), (0.57, 0.46, 0.383))
        caja(stage, f"/Tope{i}", (x, 0.731, 0.423), (0.57, 0.018, 0.08))
        caja(stage, f"/Farola{i}", (x - 2.13, 1.29, 1.9), (0.11, 0.11, 3.8))
        for j, dx in enumerate([-0.99, 2.65]):
            caja(stage, f"/Jardin{i}_{j}", (x + dx, 1.033, 0.061), (1.38, 0.41, 0.122))
    bin = UsdGeom.Cylinder.Define(stage, "/Papelera")
    bin.CreateHeightAttr(0.69)
    bin.CreateRadiusAttr(0.185)
    bin.AddTranslateOp().Set((*obstaculo, 0.346))
    UsdPhysics.CollisionAPI.Apply(bin.GetPrim())
    bin.MakeInvisible()
    if masas is None:
        return [], [], None
    drives = []
    locks = []
    for i, x in enumerate([0.088, -0.088]):
        caja(stage, f"/Go2/base/Pista{i}", (x, 0.047, 0.099), (0.172, 0.374, 0.018))
        for name, offset, mass, dims in [
            ("Paquete", (x, 0, 0.161), masas[i], (0.144, 0.122, 0.10)),
            ("Pala", (x, -0.076, 0.149), 0.055, (0.132, 0.012, 0.074)),
        ]:
            path = f"/{name}{i}"
            obj = UsdGeom.Xform.Define(stage, path)
            obj.AddTranslateOp().Set((x, offset[1], offset[2] + 0.4))
            obj.AddOrientOp().Set(Gf.Quatf(1))
            UsdPhysics.RigidBodyAPI.Apply(obj.GetPrim())
            UsdPhysics.MassAPI.Apply(obj.GetPrim()).CreateMassAttr(mass)
            caja(stage, path + "/Forma", (0, 0, 0), dims)
            if name == "Paquete":
                joint = UsdPhysics.FixedJoint.Define(stage, f"/Cierre{i}")
                joint.CreateCollisionEnabledAttr(True)
                locks.append(joint.CreateJointEnabledAttr(True))
            else:
                joint = UsdPhysics.PrismaticJoint.Define(stage, f"/Motor{i}")
                joint.CreateAxisAttr("Y")
                joint.CreateLowerLimitAttr(0.0)
                joint.CreateUpperLimitAttr(0.47)
                drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
                drive.CreateStiffnessAttr(1400.0)
                drive.CreateDampingAttr(10.0)
                drive.CreateMaxForceAttr(18.0)
                drives.append(drive.CreateTargetPositionAttr(0.0))
            joint.CreateExcludeFromArticulationAttr(True)
            joint.CreateBody0Rel().SetTargets(["/Go2/base"])
            joint.CreateBody1Rel().SetTargets([path])
            joint.CreateLocalPos0Attr(Gf.Vec3f(*offset))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0))
    return drives, locks, RigidPrim("/Paquete[01]")


def barrio(stage, cache, obstaculo, reparto=True):
    stage.DefinePrim("/Barrio", "Xform").GetReferences().AddReference(
        str(cache / "Residencial.usdc")
    )
    source = Usd.Stage.Open(str(cache / "Residencial.usdc"))
    for i in range(1, 20):
        stage.GetPrimAtPath("/Barrio/body" + str(i)).SetActive(False)
    for i in range(4):
        stage.GetPrimAtPath("/Barrio/link" + str(i)).SetActive(False)
    stage.GetPrimAtPath("/Barrio/contenedor").GetAttribute("xformOp:translate").Set(
        (*obstaculo, 0.0)
    )

    def malla(path, i, xyz):
        ref = stage.DefinePrim(path + "/Modelo", "Xform")
        ref.GetReferences().AddReference(
            str(cache / "Residencial.usdc"), "/Barrio/body" + str(i)
        )
        ref.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*xyz))
        ref.GetAttribute("xformOp:rotateXYZ").Set(Gf.Vec3f(0))
        # External subprim references discard bindings outside the subtree.
        for child in Usd.PrimRange(ref):
            if not child.IsA(UsdGeom.Mesh):
                continue
            suffix = child.GetPath().MakeRelativePath(ref.GetPath())
            original = source.GetPrimAtPath("/Barrio/body" + str(i) + "/" + str(suffix))
            targets = original.GetRelationship("material:binding").GetTargets()
            if targets:
                mat = stage.GetPrimAtPath(targets[0])
                UsdShade.MaterialBindingAPI.Apply(child).Bind(UsdShade.Material(mat))

    for i, x in enumerate([0.088, -0.088] if reparto else []):
        stage.DefinePrim(f"/Go2/base/Soporte{i}", "Xform")
        malla(f"/Go2/base/Soporte{i}", 14 + 2 * i, (x, 0, 0.099))
        malla(f"/Pala{i}", 15 + 2 * i, (0, 0, 0))
        malla(f"/Paquete{i}", 18 + i, (0, 0, 0))
    names = ["base"] + [
        leg + "_" + part
        for leg in ["FL", "FR", "RL", "RR"]
        for part in ["hip", "thigh", "calf"]
    ]
    for ob in stage.GetPrimAtPath("/Go2").GetChildren():
        mesh = ob.GetChild("visuals")
        if mesh:
            mesh.SetActive(False)
    for i, name in enumerate(names, 1):
        malla("/Go2/" + name, i, (0, 0, 0))


def registrar_contactos(stage, contactos):
    """Registra contactos con la papelera, incluso entre dos muestras de cámara."""
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    for ob in stage.GetPrimAtPath("/Go2").GetChildren():
        if ob.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(ob).CreateThresholdAttr(0)

    def report(headers, data):
        for h in headers:
            if any(
                str(PhysicsSchemaTools.intToSdfPath(c)) == "/Papelera"
                for c in (h.collider0, h.collider1)
            ):
                contactos.add("Papelera")
            if any(
                str(PhysicsSchemaTools.intToSdfPath(c)) == "/Carro"
                for c in (h.collider0, h.collider1)
            ):
                contactos.add("Carro")

    return get_physx_simulation_interface().subscribe_contact_report_events(report)


def pendulo(stage, masa):
    """Carga suspendida sobre una rótula PhysX con torsión bloqueada."""

    def pieza(path, pos, size, color):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(pos)
        c.AddScaleOp().Set(size)
        c.CreateDisplayColorAttr([color])

    gris = (0.055, 0.10, 0.14)
    pieza("/Go2/base/Placa", (0, 0, 0.09), (0.296, 0.164, 0.028), gris)
    for i, y in enumerate([-0.125, 0.125]):
        pieza(
            "/Go2/base/Barra" + str(i),
            (0, y, 0.27),
            (0.018, 0.018, 0.38),
            (0.03, 0.43, 0.32),
        )
    pieza("/Go2/base/Eje", (0, 0, 0.46), (0.03, 0.29, 0.024), gris)
    obj = UsdGeom.Xform.Define(stage, "/Muestra")
    obj.AddTranslateOp().Set((0, 0, 0.645))
    obj.AddOrientOp().Set(Gf.Quatf(1))
    UsdPhysics.RigidBodyAPI.Apply(obj.GetPrim())
    UsdPhysics.MassAPI.Apply(obj.GetPrim()).CreateMassAttr(masa)
    c = caja(stage, "/Muestra/Paquete", (0, 0, 0), (0.128, 0.094, 0.102))
    c.MakeVisible()
    c.CreateDisplayColorAttr([(0.92, 0.36, 0.025)])
    pieza("/Muestra/Varilla", (0, 0, 0.107), (0.012, 0.012, 0.20), gris)
    joint = UsdPhysics.Joint.Define(stage, "/Suspension")
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateBody0Rel().SetTargets(["/Go2/base"])
    joint.CreateBody1Rel().SetTargets(["/Muestra"])
    joint.CreateLocalPos0Attr((0, 0, 0.452))
    joint.CreateLocalPos1Attr((0, 0, 0.207))
    for axis in ["transX", "transY", "transZ", "rotZ"]:
        limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), axis)
        limit.CreateLowAttr(1.0)
        limit.CreateHighAttr(-1.0)
    for axis in ["rotX", "rotY"]:
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), axis)
        drive.CreateDampingAttr(0.022 * 3.14159265 / 180)
        drive.CreateStiffnessAttr(0.0)
    return RigidPrim("/Muestra")


def carro(stage):
    """Carga cinemática cruzando la acera, con colisión física."""
    c = caja(stage, "/Carro", (1.53, -1.05, 0.28), (0.42, 0.36, 0.48))
    c.MakeVisible()
    c.CreateDisplayColorAttr([(0.49, 0.21, 0.056)])
    UsdPhysics.RigidBodyAPI.Apply(c.GetPrim()).CreateKinematicEnabledAttr(True)
    return c.GetPrim().GetAttribute("xformOp:translate")
