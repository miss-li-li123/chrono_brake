"""BMW_E90 headless 自检：确认小车模型能构建、跑制动、初位置合适。"""
import sys
sys.path.insert(0, "/Users/zzz/Desktop/chrono_brake_test/chrono/build/bin")
import pychrono as chrono
import pychrono.vehicle as veh

CHRONO_DATA = "/Users/zzz/Desktop/chrono_brake_test/chrono/data"
chrono.SetChronoDataPath(CHRONO_DATA + "/")
veh.SetVehicleDataPath(CHRONO_DATA + "/vehicle/")

def run(mu):
    sys2 = chrono.ChSystemSMC()
    car = veh.BMW_E90()
    car.SetContactMethod(chrono.ChContactMethod_SMC)
    car.SetChassisFixed(False)
    car.SetInitPosition(chrono.ChCoordsysd(chrono.ChVector3d(0,0,0.7), chrono.ChQuaterniond(1,0,0,0)))
    car.SetInitFwdVel(0.0)
    car.SetTireType(veh.TireModelType_TMEASY)
    car.SetTireStepSize(1e-3)
    car.SetChassisCollisionType(veh.CollisionType_NONE)
    car.Initialize()
    s = car.GetSystem()
    s.SetGravitationalAcceleration(chrono.ChVector3d(0,0,-9.81))

    terrain = veh.RigidTerrain(s)
    mat = chrono.ChContactMaterialSMC()
    mat.SetFriction(mu); mat.SetRestitution(0.01); mat.SetYoungModulus(1e7)
    terrain.AddPatch(mat, chrono.CSYSNORM, 400.0, 400.0)
    terrain.Initialize()

    di = veh.DriverInputs()
    di.m_steering=0; di.m_throttle=0; di.m_braking=0; di.m_clutch=0
    t=0.0; step=2e-3; stopped=False; braking=False
    v0=None; bx0=None; bt=0.0
    body = car.GetChassisBody()
    x0 = body.GetPos().x
    print(f"构建成功 mu={mu}, 初始位置 z={body.GetPos().z:.2f}")
    while t<15.0:
        v = body.GetPosDt().x
        if not braking and v>=15.0:
            braking=True; v0=v; bx0=body.GetPos().x
            di.m_throttle=0; di.m_braking=1.0
            print(f"[急刹] v0={v:.2f} m/s")
        elif not braking:
            di.m_throttle=0.6; di.m_braking=0
        if braking:
            if not stopped and abs(v)<0.3 and t>1.0:
                stopped=True
                print(f"[已停] mu={mu} 制动时间={t:5.2f}s 制动距离={body.GetPos().x-bx0:.2f}m")
            bt+=step
        car.Synchronize(t, di, terrain); terrain.Synchronize(t)
        car.Advance(step); terrain.Advance(step)
        t+=step
    print(f"结束 mu={mu} 最终位置z={body.GetPos().z:.2f}")

if __name__=="__main__":
    run(0.9)
    run(0.6)
    run(0.1)
    print("ALL OK")