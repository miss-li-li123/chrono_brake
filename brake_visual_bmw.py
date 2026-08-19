"""
Chrono 整车(BMW_E90 小车) 可视化紧急制动仿真
带 Irrlicht 3D 渲染窗口：实时显示宝马车在给定附着系数 μ 地面上的急刹过程。
用法: python brake_visual_bmw.py [mu]
  mu 默认 0.6 (干路)。窗口可交互(鼠标中键环绕/滚轮缩放)。
运行后：小车先加速到约15m/s，然后急刹到停，打印实时速度/距离。
"""
import sys, os, math, argparse

BUILD_BIN = "/Users/zzz/Desktop/chrono_brake_test/chrono/build/bin"
sys.path.insert(0, BUILD_BIN)

import pychrono as chrono
import pychrono.vehicle as veh
import pychrono.irrlicht as irr

CHRONO_DATA = "/Users/zzz/Desktop/chrono_brake_test/chrono/data"
chrono.SetChronoDataPath(CHRONO_DATA + "/")
veh.SetVehicleDataPath(CHRONO_DATA + "/vehicle/")

# 命令行参数: 用法如  python brake_visual_bmw.py 0.6 --side left --dist 9 --height 3.2
_ap = argparse.ArgumentParser(description="Chrono BMW E90 紧急制动侧视可视化")
_ap.add_argument("mu", nargs="?", type=float, default=0.6, help="地面附着系数(默认0.6)")
_ap.add_argument("--side", choices=["right", "left"], default="right",
                 help="相机所在侧(默认 right=车辆右侧)")
_ap.add_argument("--dist", type=float, default=9.0, help="相机到车侧向距离(m, 默认9)")
_ap.add_argument("--height", type=float, default=3.2, help="相机高度(m, 默认3.2)")
_args = _ap.parse_args()
MU = _args.mu
CAM_SIDE = _args.side
CAM_DIST = _args.dist
CAM_HEIGHT = _args.height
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

    # 地形: 刚性地平(仅物理, 关闭自带网格可视化) + 一个贴"道路"纹理的盒子(可视化)
    terrain = veh.RigidTerrain(sys)
    mat = chrono.ChContactMaterialSMC()
    mat.SetFriction(MU); mat.SetRestitution(0.01); mat.SetYoungModulus(1e7)
    terrain.AddPatch(mat, chrono.CSYSNORM, 400.0, 400.0, 1.0, False, 1.0, False)  # visualization=False 关闭绿色网格
    terrain.Initialize()

    # 道路外观: 大薄盒贴"黑色沥青+车道线"纹理(仅可视化, 不影响制动)
    road_tex = "/Users/zzz/Desktop/chrono_brake_test/road_texture.png"
    road_box = chrono.ChBodyEasyBox(400, 400, 0.02, 1000, True, False)
    road_box.SetPos(chrono.ChVector3d(0, 0, -0.01))
    road_box.SetFixed(True)
    ro_mat = chrono.ChVisualMaterial()
    ro_mat.SetKdTexture(road_tex)
    ro_mat.SetDiffuseColor(chrono.ChColor(0.25, 0.26, 0.27))  # 深灰底色(若贴图未载入亦是灰黑)
    ro_mat.SetTextureScale(6.0, 6.0)   # 重复贴图,车道线在局部可见
    # 车道线与行驶方向对齐: 车沿 +X 行驶, 把道路盒绕竖直轴转 90°,
    # 使纹理车道线与 +X 平行(几何为400×400对称薄片, 旋转不改变外形)
    road_rot_q = chrono.ChQuaterniond()
    road_rot_q.SetFromAngleZ(math.pi / 2)
    road_box.SetRot(road_rot_q)
    shapes = road_box.GetVisualShape(0)
    if shapes.GetNumMaterials() > 0:
        shapes.SetMaterial(0, ro_mat)
    else:
        shapes.AddMaterial(ro_mat)
    sys.Add(road_box)

    # 交互式 driver (程控)
    driver = veh.ChInteractiveDriver(car.GetVehicle())
    driver.Initialize()
    driver.SetThrottle(0.0); driver.SetBraking(0.0)
    driver.SetInputMode(driver.InputMode_LOCK)

    # 可视化窗口
    vis = veh.ChWheeledVehicleVisualSystemIrrlicht()
    vis.SetWindowTitle(f'Chrono BMW E90 紧急制动  μ={MU}')
    vis.SetWindowSize(1400, 900)
    # 不确定 chase 相机角度, 改用手动侧视相机(每帧由 update_camera 设定)固定跟随
    vis.SetChaseCamera(chrono.ChVector3d(0.0, 0.0, 0.5), 12.0, 2.2)
    vis.Initialize()
    vis.AddLightDirectional()
    vis.AddSkyBox()
    vis.AttachVehicle(car.GetVehicle())
    vis.AttachDriver(driver)

    # --- 视频录制: 每个渲染帧用 WriteImageToFile 存盘, 结束后 ffmpeg 合成 ---
    rec_dir = "/Users/zzz/Desktop/chrono_brake_test/record/frames"
    os.makedirs(rec_dir, exist_ok=True)
    for f in os.listdir(rec_dir):
        try: os.remove(os.path.join(rec_dir, f))
        except OSError: pass
    rec_frame_count = 0
    print("[录制] 视频帧将输出到:", rec_dir)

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

    # 手动侧视相机: 相机固定在车侧(-Y=右, +Y=左), 注视车体, 车沿+X行驶 =>屏幕上从左往右移动
    cam_y = -CAM_DIST if CAM_SIDE == "right" else CAM_DIST
    CAM_OFF = chrono.ChVector3d(0.0, cam_y, CAM_HEIGHT)
    CAM_LOOK_OFF = chrono.ChVector3d(0.0, 0.0, 0.9)  # 注视车体中心略高
    def update_camera():
        p = body.GetPos()
        vis.SetCameraPosition(chrono.ChVector3d(p.x + CAM_OFF.x, CAM_OFF.y, CAM_OFF.z))
        vis.SetCameraTarget(chrono.ChVector3d(p.x + CAM_LOOK_OFF.x, CAM_LOOK_OFF.y, CAM_LOOK_OFF.z))

    # 记录数据绘图
    rec_t, rec_v, rec_x, rec_throttle = [], [], [], []

    print(f"\n=== BMW_E90 紧急制动  μ={MU}  (目标 {TARGET_SPEED} m/s ≈ {TARGET_SPEED*3.6:.0f} km/h) ===")
    print("关闭窗口或按 Esc 退出。\n")

    while vis.Run() and t < MAX_TIME:
        pos = body.GetPos()
        v = body.GetPosDt().x
        # 记录(采样降频避免过大数组)
        rec_t.append(t); rec_v.append(v); rec_x.append(pos.x)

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

        # 渲染(每 render_steps 一步), 并逐帧存盘用于合成视频
        if step % render_steps == 0:
            update_camera()
            vis.BeginScene(); vis.Render(); vis.EndScene()
            try:
                vis.WriteImageToFile(f"{rec_dir}/{rec_frame_count:04d}.png")
                rec_frame_count += 1
            except Exception as e:
                print("录帧失败:", e)

        # 同步推进
        driver.Synchronize(t); terrain.Synchronize(t); car.Synchronize(t, driver.GetInputs(), terrain)
        vis.Synchronize(t, driver.GetInputs())
        driver.Advance(STEP); terrain.Advance(STEP); car.Advance(STEP); vis.Advance(STEP)
        t += STEP; step += 1

    print("\n仿真结束。")

    # --- 用 ffmpeg 把录制帧合成 mp4 视频 ---
    fps = round(1.0 / RENDER_STEP)
    frames = [f for f in sorted(os.listdir(rec_dir)) if f.lower().endswith((".png", ".jpg"))]
    print(f"[视频] 共 {len(frames)} 帧, 合成 {fps} fps mp4 ...")
    rec_pattern = os.path.join(rec_dir, "%04d.png")
    out_mp4 = f"/Users/zzz/Desktop/chrono_brake_test/record/bmw_brake_mu{MU}.mp4"
    if os.path.exists(out_mp4):
        try:
            os.remove(out_mp4)
        except OSError:
            pass
    if frames:
        cmd = (f'ffmpeg -y -framerate {fps} -i "{rec_pattern}" -c:v libx264 -pix_fmt yuv420p '
               f'-crf 18 -preset medium "{out_mp4}"')
        r = os.system(cmd)
        print("[视频] ffmpeg exit:", r)
        if os.path.exists(out_mp4):
            print("[视频] 已生成:", out_mp4, f"({os.path.getsize(out_mp4)/1e6:.1f} MB)")
    else:
        print("[视频] 无帧生成, 跳过")

if __name__ == "__main__":
    main()