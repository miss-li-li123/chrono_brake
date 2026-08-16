"""
Chrono 整车多体动力学 - 附着系数 vs 紧急制动能力 扫描脚本
使用官方 HMMWV_Full 整车模型（含底盘/双横臂悬架/转向/SHAFTS传动/制动/轮胎）
对不同地面附着系数 mu 执行"初速急刹"仿真，记录制动距离与减速度。
"""
import math
import os
import sys

# 关键：加载自编译的 Chrono Python 绑定
BUILD_BIN = "/Users/zzz/Desktop/chrono_brake_test/chrono/build/bin"
sys.path.insert(0, BUILD_BIN)
os.environ.setdefault("PYTHONPATH", BUILD_BIN)

import pychrono as chrono
import pychrono.vehicle as veh

# Chrono 数据路径（源码编译，数据在仓库 data/ 而非 build/data）
CHRONO_DATA = "/Users/zzz/Desktop/chrono_brake_test/chrono/data"
chrono.SetChronoDataPath(CHRONO_DATA + "/")
veh.SetVehicleDataPath(CHRONO_DATA + "/vehicle/")

INIT_SPEED = 20.0      # 初始车速 m/s (72 km/h)
STEP_SIZE  = 2e-3      # 仿真步长
TIRE_STEP  = 1e-3
STOP_VEL   = 0.2       # 判定"停车"的速度阈值 m/s
MAX_TIME   = 30.0      # 最长仿真时间

contact_method = chrono.ChContactMethod_SMC

def run_brake_test(mu, tag=""):
    """在附着系数 mu 的刚性地面上，从 INIT_SPEED 初速急刹，返回时间/速度/位移时间序列和制动距离。"""
    # --- 系统 ---
    if contact_method == chrono.ChContactMethod_SMC:
        system = chrono.ChSystemSMC()
    else:
        system = chrono.ChSystemNSC()
    system.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -9.81))
    system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)

    # --- 整车(HMMWV: 双横臂悬架 + 转向 + SHAFTS传动 + 制动 + 轮胎) ---
    # HMMWV_Full 内部自建 system；用 GetSystem() 获取
    hmmwv = veh.HMMWV_Full()
    hmmwv.SetContactMethod(contact_method)
    hmmwv.SetChassisFixed(False)
    hmmwv.SetInitPosition(chrono.ChCoordsysd(chrono.ChVector3d(0, 0, 1.0),
                                             chrono.ChQuaterniond(1, 0, 0, 0)))
    hmmwv.SetInitFwdVel(INIT_SPEED)      # 初速 (紧急制动从该速度开始)
    hmmwv.SetEngineType(veh.EngineModelType_SIMPLE)
    hmmwv.SetTransmissionType(veh.TransmissionModelType_AUTOMATIC_SIMPLE_MAP)
    hmmwv.SetDriveType(veh.DrivelineTypeWV_AWD)
    hmmwv.SetSteeringType(veh.SteeringTypeWV_PITMAN_ARM)
    hmmwv.SetTireType(veh.TireModelType_FIALA)   # Fiala 轮胎
    hmmwv.SetTireStepSize(TIRE_STEP)
    # 关闭底盘碰撞
    hmmwv.SetChassisCollisionType(veh.CollisionType_NONE)
    hmmwv.Initialize()

    # 可视化类型须在 Initialize 之后设置(官方 demo 顺序)
    hmmwv.SetChassisVisualizationType(chrono.VisualizationType_NONE)
    hmmwv.SetSuspensionVisualizationType(chrono.VisualizationType_NONE)
    hmmwv.SetWheelVisualizationType(chrono.VisualizationType_NONE)
    hmmwv.SetTireVisualizationType(chrono.VisualizationType_NONE)

    system = hmmwv.GetSystem()
    system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    system.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -9.81))

    # --- 地形: 刚性地平, 摩擦=mu ---
    terrain = veh.RigidTerrain(system)
    patch_mat = chrono.ChContactMaterialSMC()
    patch_mat.SetFriction(mu)
    patch_mat.SetRestitution(0.01)
    patch_mat.SetYoungModulus(1e7)
    patch = terrain.AddPatch(patch_mat,
                              chrono.CSYSNORM, 200.0, 200.0)
    terrain.Initialize()

    # 司机输入
    driver_inputs = veh.DriverInputs()
    driver_inputs.m_steering = 0.0
    driver_inputs.m_throttle = 0.0
    driver_inputs.m_braking  = 0.0
    driver_inputs.m_clutch   = 0.0

    # 记录（制动段才有意义）
    times = []      # 相对时间(从制动开始)
    speeds = []
    dists = []
    t = 0.0
    brake_on = False
    init_x = None
    v0 = None
    stopped_at = None
    low_streak = 0

    # --- 仿真主循环: 先稳定, 再急刹 ---
    STAB = 1.0   # 稳定段时长: 让车辆下落到地面并稳定滚动
    while t < MAX_TIME:
        veh_chassis_body = hmmwv.GetChassisBody()
        pos = veh_chassis_body.GetPos()
        v = veh_chassis_body.GetPosDt().x

        # 稳定段: 不制动, 让接触/滚动稳定
        if not brake_on and t >= STAB:
            # 此刻速度为实际初速 v0, 记录制动起点
            brake_on = True
            v0 = v
            init_x = pos.x

        # 设定油门/制动
        if not brake_on:
            driver_inputs.m_throttle = 0.0
            driver_inputs.m_braking  = 0.0
        else:
            driver_inputs.m_throttle = 0.0
            driver_inputs.m_braking  = 1.0   # 紧急制动

        if brake_on:
            times.append(t - STAB)
            speeds.append(v)
            dists.append(pos.x - init_x)
            # 判停: 连续多步低速
            if abs(v) < STOP_VEL:
                low_streak += 1
            else:
                low_streak = 0
            if low_streak >= 30:
                stopped_at = t - STAB
                break

        # 同步 + 推进
        hmmwv.Synchronize(t, driver_inputs, terrain)
        terrain.Synchronize(t)
        hmmwv.Advance(STEP_SIZE)
        terrain.Advance(STEP_SIZE)
        t += STEP_SIZE

    # 制动距离 = 停车时位移
    if stopped_at is None:
        stopped_at = t
    # 找到停车时刻索引
    stop_idx = len(times) - 1
    for i, sp in enumerate(speeds):
        if abs(sp) < STOP_VEL:
            stop_idx = i
            break
    brake_dist = dists[stop_idx] if stop_idx < len(dists) else (dists[-1] if dists else 0.0)
    stop_time = times[stop_idx] if stop_idx < len(times) else stopped_at
    # 平均减速度 (实际初速 v0 → 0 / 停时)
    avg_dec = (v0 or INIT_SPEED) / stop_time if stop_time > 0 else 0.0
    # 峰值减速度: 从速度序列差分, 再滑窗平均降噪
    accels = []
    for i in range(1, len(speeds)):
        accels.append(-(speeds[i] - speeds[i-1]) / STEP_SIZE)
    win = 20
    filt = []
    for i in range(len(accels)):
        lo = max(0, i - win)
        filt.append(sum(accels[lo:i+1]) / (i - lo + 1))
    peak_dec = max(filt) if filt else avg_dec

    return {
        "mu": mu, "stop_time": stop_time, "brake_dist": brake_dist,
        "v0": v0 or INIT_SPEED, "avg_dec": avg_dec, "peak_dec": peak_dec,
        "times": times, "speeds": speeds,
        "dists": dists, "accels": accels,
    }


if __name__ == "__main__":
    print("=== Chrono 整车制动仿真 ===")
    # 快速自检: 单次
    r = run_brake_test(0.6, tag="dry")
    print(f"mu=0.6 -> 停时={r['stop_time']:.2f}s 距离={r['brake_dist']:.2f}m 平均减速度={r['avg_dec']:.2f}m/s2 峰值减速度={r['peak_dec']:.2f}m/s2", flush=True)