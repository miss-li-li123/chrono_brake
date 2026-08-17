"""
Chrono 整车(HMMWV) 可视化紧急制动仿真
带 Irrlicht 3D 渲染窗口：实时显示车辆在给定附着系数 μ 地面上的急刹过程。
用法: python brake_visual.py [mu]
  mu 默认 0.6 (干路)。窗口可交互(鼠标中键环绕/滚轮缩放)。
运行后：车辆先加速到约15m/s，然后急刹到停，打印实时速度/距离。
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
MAX_TIME = 25.0

def main():
    contact = chrono.ChContactMethod_SMC
    hmmwv = veh.HMMWV_Full()
    hmmwv.SetContactMethod(contact)
    hmmwv.SetChassisFixed(False)
    hmmwv.SetInitPosition(chrono.ChCoordsysd(chrono.ChVector3d(0,0,1.0), chrono.ChQuaterniond(1,0,0,0)))
    hmmwv.SetInitFwdVel(0.0)
    hmmwv.SetEngineType(veh.EngineModelType_SIMPLE)
    hmmwv.SetTransmissionType(veh.TransmissionModelType_AUTOMATIC_SIMPLE_MAP)
    hmmwv.SetDriveType(veh.DrivelineTypeWV_AWD)
    hmmwv.SetSteeringType(veh.SteeringTypeWV_PITMAN_ARM)
    hmmwv.SetTireType(veh.TireModelType_FIALA)
    hmmwv.SetTireStepSize(TIRE_STEP)
    hmmwv.SetChassisCollisionType(veh.CollisionType_NONE)
    hmmwv.Initialize()
    # 可视化(Initialize后)
    hmmwv.SetChassisVisualizationType(chrono.VisualizationType_MESH)
    hmmwv.SetSuspensionVisualizationType(chrono.VisualizationType_PRIMITIVES)
    hmmwv.SetSteeringVisualizationType(chrono.VisualizationType_PRIMITIVES)
    hmmwv.SetWheelVisualizationType(chrono.VisualizationType_MESH)
    hmmwv.SetTireVisualizationType(chrono.VisualizationType_MESH)

    sys = hmmwv.GetSystem()
    sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0,0,-9.81))

    # 地形
    terrain = veh.RigidTerrain(sys)
    mat = chrono.ChContactMaterialSMC()
    mat.SetFriction(MU); mat.SetRestitution(0.01); mat.SetYoungModulus(1e7)
    patch = terrain.AddPatch(mat, chrono.CSYSNORM, 400.0, 400.0)
    terrain.Initialize()

    # 交互式 driver (用 set throttle/braking 程控)
    driver = veh.ChInteractiveDriver(hmmwv.GetVehicle())
    driver.Initialize()
    driver.SetThrottle(0.0); driver.SetBraking(0.0)
    driver.SetInputMode(driver.InputMode_LOCK)  # 程控输入

    # 可视化窗口
    vis = veh.ChWheeledVehicleVisualSystemIrrlicht()
    vis.SetWindowTitle(f'Chrono HMMWV 紧急制动  μ={MU}')
    vis.SetWindowSize(1400, 900)
    vis.SetChaseCamera(chrono.ChVector3d(0.0,0.0,1.6), 6.0, 0.5)
    vis.Initialize()
    vis.AddLightDirectional()
    vis.AddSkyBox()
    vis.AttachVehicle(hmmwv.GetVehicle())
    vis.AttachDriver(driver)

    # 状态
    t = 0.0
    prev_v = 0.0
    x0 = None
    braking_started = False
    braked_v0 = 0.0
    brake_time = 0.0
    brake_x0 = 0.0   # 制动开始时的位置
    stopped = False
    render_steps = max(1, int(round(RENDER_STEP/STEP)))
    step = 0

    print(f"\n=== 开始仿真  μ={MU}  (目标速度 {TARGET_SPEED} m/s ≈ {TARGET_SPEED*3.6:.0f} km/h) ===")
    print("关闭窗口或按 Esc 退出。\n")

    while vis.Run() and t < MAX_TIME:
        body = hmmwv.GetChassisBody()
        pos = body.GetPos()
        v = body.GetPosDt().x
        if x0 is None: x0 = pos.x

        # 控制策略
        if not braking_started:
            if v < TARGET_SPEED:
                driver.SetThrottle(0.6); driver.SetBraking(0.0)
            else:
                # 达到目标速度 -> 开始急刹
                braking_started = True
                braked_v0 = v
                brake_x0 = pos.x   # 记录制动起点
                print(f"\n[到达目标速度 {v:.2f} m/s] 突发紧急制动!  μ={MU}")
                driver.SetThrottle(0.0)
        else:
            # 刹车保持
            driver.SetBraking(1.0)
            brake_time += STEP
            if not stopped and abs(v) < STOP_SPEED and t > 1.5:
                stopped = True
                dist = pos.x - brake_x0   # 纯制动距离
                print(f"\n=== 已停  μ={MU} ===")
                print(f"  制动时车速: {braked_v0:.2f} m/s ({braked_v0*3.6:.0f} km/h)")
                print(f"  制动时间:   {brake_time:.2f} s")
                print(f"  制动距离:   {dist:.2f} m")

        # 每 5 步打印一次速度/距离
        if step % max(1,int(0.2/STEP)) == 0:
            print(f"  t={t:5.2f}s  v={v:6.2f} m/s ({v*3.6:6.1f} km/h)  距离起点={pos.x-x0:7.2f} m  {'[制动中]' if braking_started else '[加速中]'}")

        # 可视化帧
        if step % render_steps == 0:
            vis.BeginScene(); vis.Render(); vis.EndScene()

        # 同步推进
        driver.Synchronize(t); terrain.Synchronize(t); hmmwv.Synchronize(t, driver.GetInputs(), terrain)
        vis.Synchronize(t, driver.GetInputs())
        driver.Advance(STEP); terrain.Advance(STEP); hmmwv.Advance(STEP); vis.Advance(STEP)
        t += STEP; step += 1

    print("\n仿真结束。")

if __name__ == "__main__":
    main()