"""
Chrono 整车(BMW_E90 小车) 可视化紧急制动仿真
带 Irrlicht 3D 渲染窗口：实时显示宝马车在给定附着系数 μ 地面上的急刹过程。
用法: python brake_visual_bmw.py [mu]
  mu 默认 0.6 (干路)。窗口可交互(鼠标中键环绕/滚轮缩放)。
运行后：小车先加速到约15m/s，然后急刹到停，打印实时速度/距离。
"""
import sys, os, math

BUILD_BIN = "/Users/zzz/Desktop/chrono_brake_test/chrono/build/bin"
sys.path.insert(0, BUILD_BIN)

import pychrono as chrono
import pychrono.vehicle as veh
import pychrono.irrlicht as irr

CHRONO_DATA = "/Users/zzz/Desktop/chrono_brake_test/chrono/data"
chrono.SetChronoDataPath(CHRONO_DATA + "/")
veh.SetVehicleDataPath(CHRONO_DATA + "/vehicle/")

MU = float(sys.argv[1]) if len(sys.argv) > 1 else 0.6
STEP = 2e-3
TIRE_STEP = 1e-3
RENDER_STEP = 1/50
TARGET_SPEED = 15.0   # 目标巡航速度 m/s
STOP_SPEED = 0.3
MAX_TIME = 30.0       # 冰面可能很久才能停

def main():
    car = veh.BMW_E90()
    car.SetContactMethod(chrono.ChContactMethod_SMC)
    car.SetChassisFixed(False)
    car.SetInitPosition(chrono.ChCoordsysd(chrono.ChVector3d(0,0,0.7), chrono.ChQuaterniond(1,0,0,0)))
    car.SetInitFwdVel(0.0)
    car.SetTireType(veh.TireModelType_TMEASY)
    car.SetTireStepSize(TIRE_STEP)
    car.SetChassisCollisionType(veh.CollisionType_NONE)
    car.Initialize()
    # 可视化内容(Initialize后)
    car.SetChassisVisualizationType(chrono.VisualizationType_MESH)
    car.SetSuspensionVisualizationType(chrono.VisualizationType_PRIMITIVES)
    car.SetSteeringVisualizationType(chrono.VisualizationType_PRIMITIVES)
    car.SetWheelVisualizationType(chrono.VisualizationType_MESH)
    car.SetTireVisualizationType(chrono.VisualizationType_MESH)

    sys = car.GetSystem()
    sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0,0,-9.81))

    # 地形
    terrain = veh.RigidTerrain(sys)
    mat = chrono.ChContactMaterialSMC()
    mat.SetFriction(MU); mat.SetRestitution(0.01); mat.SetYoungModulus(1e7)
    terrain.AddPatch(mat, chrono.CSYSNORM, 400.0, 400.0)
    terrain.Initialize()

    # 交互式 driver (程控)
    driver = veh.ChInteractiveDriver(car.GetVehicle())
    driver.Initialize()
    driver.SetThrottle(0.0); driver.SetBraking(0.0)
    driver.SetInputMode(driver.InputMode_LOCK)

    # 可视化窗口
    vis = veh.ChWheeledVehicleVisualSystemIrrlicht()
    vis.SetWindowTitle(f'Chrono BMW E90 紧急制动  μ={MU}')
    vis.SetWindowSize(1400, 900)
    vis.SetChaseCamera(chrono.ChVector3d(0.0,0.0,1.0), 6.0, 0.5)
    vis.Initialize()
    vis.AddLightDirectional()
    vis.AddSkyBox()
    vis.AttachVehicle(car.GetVehicle())
    vis.AttachDriver(driver)

    # 状态
    t = 0.0
    braking_started = False
    braked_v0 = 0.0
    brake_time = 0.0
    brake_x0 = 0.0
    stopped = False
    render_steps = max(1, int(round(RENDER_STEP/STEP)))
    step = 0
    body = car.GetChassisBody()
    x0 = body.GetPos().x

    print(f"\n=== BMW_E90 紧急制动  μ={MU}  (目标 {TARGET_SPEED} m/s ≈ {TARGET_SPEED*3.6:.0f} km/h) ===")
    print("关闭窗口或按 Esc 退出。\n")

    while vis.Run() and t < MAX_TIME:
        pos = body.GetPos()
        v = body.GetPosDt().x

        # 控制
        if not braking_started:
            if v < TARGET_SPEED:
                driver.SetThrottle(0.6); driver.SetBraking(0.0)
            else:
                braking_started = True
                braked_v0 = v
                brake_x0 = pos.x
                print(f"\n[到达目标速度 {v:.2f} m/s] 突发紧急制动!  μ={MU}")
                driver.SetThrottle(0.0)
        else:
            driver.SetBraking(1.0)
            brake_time += STEP
            if not stopped and abs(v) < STOP_SPEED and t > 1.0:
                stopped = True
                dist = pos.x - brake_x0
                print(f"\n=== 已停(μ={MU}) ===")
                print(f"  制动时车速: {braked_v0:.2f} m/s ({braked_v0*3.6:.0f} km/h)")
                print(f"  制动时间:   {brake_time:.2f} s")
                print(f"  制动距离:   {dist:.2f} m")

        # 打印
        if step % max(1,int(0.5/STEP)) == 0:
            print(f"  t={t:5.2f}s  v={v:6.2f} m/s ({v*3.6:6.1f} km/h)  距离={pos.x-x0:7.2f} m  {'[制动中]' if braking_started else '[加速中]'}")

        # 渲染
        if step % render_steps == 0:
            vis.BeginScene(); vis.Render(); vis.EndScene()

        # 同步推进
        driver.Synchronize(t); terrain.Synchronize(t); car.Synchronize(t, driver.GetInputs(), terrain)
        vis.Synchronize(t, driver.GetInputs())
        driver.Advance(STEP); terrain.Advance(STEP); car.Advance(STEP); vis.Advance(STEP)
        t += STEP; step += 1

    print("\n仿真结束。")

if __name__ == "__main__":
    main()