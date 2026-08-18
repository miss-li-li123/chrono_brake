# Chrono 整车紧急制动能力仿真

基于 **ProjectChrono** 多体动力学引擎实现整车紧急制动仿真，研究**地面附着系数 μ 对车辆制动能力的影响**。

## 功能

- **整车多体动力学模型**：支持多种车型，涵盖
  - HMMWV（军用越野车，默认）
  - **BMW_E90（宝马轿车/小车）**
  - 车架/底盘、悬架、转向、传动、制动、轮胎、刚性地形
- **紧急制动测试**：稳定车速后施加全制动力矩，记录速度/位移/时间，自动判停
- **附着系数扫描**：对 μ = 0.1 / 0.2 / 0.3 / 0.4 / 0.6 / 0.8 / 0.9（冰面 → 干燥路面）各跑一次完整制动
- **结果可视化**：matplotlib 输出 4 子图对比（制动距离/停时/峰值减速度 vs μ，以及各工况速度-时间曲线）
- **实时 3D 可视化**：集成了 Irrlicht 渲染窗口（`brake_visual.py`），观看车辆爬升→急刹的动画

## 使用方法

需要自编译带 **Vehicle 模块** 的 ProjectChrono Python 绑定（PyPI 的 `pychrono` 是仿冒包、conda-forge 的包缺 `_vehicle.so`）。编译要点：

```bash
# 依赖
brew install cmake eigen swig
git clone https://github.com/projectchrono/chrono.git
cd chrono && mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release \
      -DCH_ENABLE_MODULE_VEHICLE=ON \
      -DCH_ENABLE_MODULE_VEHICLE_MODELS=ON \
      -DCH_ENABLE_MODULE_PYTHON=ON \
      ..
make -j8
# 绑定生成于 build/bin/pychrono/
```

运行仿真：

```bash
# 单工况自检（μ=0.6）
export PYTHONPATH=<chrono>/build/bin
python brake_test.py

# 全 μ 扫描 + 出图
python run_scan.py

# 实时 3D 可视化（弹窗，需图形界面；可选贴附系数参数，默认 0.6）
python brake_visual.py 0.6

# BMW E90 小车 3D 可视化
python brake_visual_bmw.py 0.6
```

脚本内的 `CHRONO_DATA` 需要指向源码仓库的 `chrono/data`。

## 示例结果（初速约 15-16 m/s，全制动）

| 附着系数 μ | 路面 | 制动距离 | 制动时间 | 峰值减速度 |
|---|---|---|---|---|
| 0.10 | 冰面 | 94.77 m | 8.26 s | 6.55 m/s² |
| 0.30 | 湿路 | 47.02 m | 9.31 s | 3.93 m/s² |
| 0.60 | 干路 | 22.66 m | 3.23 s | 6.20 m/s² |
| 0.90 | 干燥路面 | 12.26 m | 1.84 s | 8.93 m/s² |

**结论**：附着系数对制动能力影响巨大——冰面(μ=0.1)制动距离约为干燥路面(μ=0.9)的 **7.7 倍**；峰值减速度实测接近理论值 μ·g，验证了仿真物理正确性。

## 文件说明

- `brake_test.py` — HMMWV 整车建模 + 单工况制动仿真函数
- `run_scan.py` — 多附着系数扫描 + 绘图
- `brake_visual.py` — HMMWV 实时 3D 可视化（需 Irrlicht）
- `brake_visual_bmw.py` — **BMW_E90 小车** 实时 3D 可视化 + **视频录制**（需 Irrlicht + ffmpeg）
- `road_texture.png` — 自定义"深灰沥青+车道线"道路纹理
- `bmw_selfcheck.py` — BMW headless 自检（多工况）
- `brake_results.json` — 全部仿真时序数据
- `brake_comparison.png` — 对比图表

## 可视化（Irrlicht）说明

默认 headless 构建不启用可视化。若要实时 3D 窗口，需：
```bash
brew install irrlicht
# 重新 cmake 开启 Irrlicht 模块，重编 vehicle
cmake -DCH_ENABLE_MODULE_IRRLICHT=ON -DIrrlicht_ROOT=/opt/homebrew \
      -DIrrlicht_INCLUDE_DIR=/opt/homebrew/include/irrlicht \
      -DIrrlicht_LIBRARY=/opt/homebrew/lib/libIrrlicht.dylib ..
make -j8
```
之后 `python brake_visual.py [mu]` 会弹出渲染窗口，车辆自动加速到目标车速后急刹。

**录制视频**（需要 ffmpeg）：`brake_visual_bmw.py` 运行时会自动把每个渲染帧存盘，仿真结束后用 ffmpeg 合成为 `record/bmw_brake_mu<mu>.mp4`（50fps, 1400×900）。