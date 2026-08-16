"""
Chrono 整车多体动力学 - 附着系数 vs 紧急制动能力 扫描
对多个路面附着系数 mu 执行同一初速下的紧急制动，输出制动距离/停时/减速度并按结果绘图。
"""
import sys, os
sys.path.insert(0, "/Users/zzz/Desktop/chrono_brake_test/chrono/build/bin")
sys.path.insert(0, "/Users/zzz/Desktop/chrono_brake_test")

from brake_test import run_brake_test, INIT_SPEED

# 附着系数扫描: 冰/湿/干/良好路面 (刚性地形摩擦)
MUS = [0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 0.9]
LABELS = {0.1:"冰面", 0.2:"薄冰/湿地", 0.3:"湿路", 0.4:"湿沥青",
          0.6:"干路", 0.8:"良好干路", 0.9:"干燥抓地好"}

def main():
    print("="*72)
    print("Chrono 整车(HMMWV) 紧急制动能力 vs 地面附着系数")
    print(f"初始车速(稳定段后实测): 约 16.3 m/s (~59 km/h), 全制动 braking=1.0")
    print("="*72)
    results = []
    for mu in MUS:
        r = run_brake_test(mu)
        results.append(r)
        # 理论最短距离 v0^2/(2*mu*g)
        theo = (r["v0"]**2) / (2 * mu * 9.81)
        print(f"  μ={mu:.2f}  {LABELS[mu]:6s} | "
              f"初速={r['v0']:.2f}m/s 停时={r['stop_time']:.2f}s "
              f"距离={r['brake_dist']:.2f}m 峰值减速度={r['peak_dec']:.2f}m/s² "
              f"(理论{theo:.1f}m)")

    print("\n保存结果...")
    # 保存数据
    import json
    data = []
    for r in results:
        data.append({
            "mu": r["mu"], "v0": r["v0"], "stop_time": r["stop_time"],
            "brake_dist": r["brake_dist"], "avg_dec": r["avg_dec"],
            "peak_dec": r["peak_dec"],
            "times": r["times"], "speeds": r["speeds"], "dists": r["dists"],
        })
    with open("/Users/zzz/Desktop/chrono_brake_test/brake_results.json", "w") as f:
        json.dump(data, f)
    print("已保存 brake_results.json")

    # --- 绘图 ---
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        # 中文字体 (macOS)
        plt.rcParams['font.sans-serif'] = ['Arial Unicode MS', 'PingFang SC', 'Heiti SC', 'Hiragino Sans GB', 'STHeiti']
        plt.rcParams['axes.unicode_minus'] = False
    except Exception as e:
        print("matplotlib 不可用:", e)
        return

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("Chrono 整车多体动力学 — 紧急制动能力 vs 地面附着系数 μ", fontsize=15)

    mus = [r["mu"] for r in results]
    dists_ = [r["brake_dist"] for r in results]
    stoptimes_ = [r["stop_time"] for r in results]
    peakdec = [r["peak_dec"] for r in results]
    v0s = [r["v0"] for r in results]
    theos = [(v0**2)/(2*mu*9.81) for v0, mu in zip(v0s, mus)]

    # 1) 制动距离 vs μ
    ax = axes[0,0]
    ax.plot(mus, dists_, "o-", color="crimson", lw=2, label="Chrono 仿真")
    ax.plot(mus, theos, "--", color="gray", lw=1.5, label=r"理论 $d=v_0^2/(2\mu g)$")
    ax.set_xlabel("地面附着系数 μ"); ax.set_ylabel("制动距离 (m)")
    ax.set_title("制动距离 vs 附着系数")
    ax.legend(); ax.grid(alpha=0.3)

    # 2) 停时 vs μ
    ax = axes[0,1]
    ax.plot(mus, stoptimes_, "s-", color="darkorange", lw=2)
    ax.set_xlabel("地面附着系数 μ"); ax.set_ylabel("制动时间 (s)")
    ax.set_title("制动时间 vs 附着系数")
    ax.grid(alpha=0.3)

    # 3) 峰值减速度 vs μ
    ax = axes[1,0]
    ax.plot(mus, peakdec, "^-", color="seagreen", lw=2, label="Chrono 仿真")
    ax.plot(mus, [mu*9.81 for mu in mus], "--", color="gray", lw=1.5, label=r"理论 $a_{max}=\mu g$")
    ax.set_xlabel("地面附着系数 μ"); ax.set_ylabel("峰值减速度 (m/s²)")
    ax.set_title("峰值减速度 vs 附着系数")
    ax.legend(); ax.grid(alpha=0.3)

    # 4) 速度-时间曲线 (各 μ)
    ax = axes[1,1]
    for r in results:
        ax.plot(r["times"], r["speeds"], lw=1.5, label=f"μ={r['mu']:.1f} {LABELS[r['mu']]}")
    ax.set_xlabel("制动时间 (s)"); ax.set_ylabel("车速 (m/s)")
    ax.set_title("紧急制动速度-时间曲线")
    ax.legend(fontsize=8); ax.grid(alpha=0.3)

    plt.tight_layout(rect=[0,0,1,0.96])
    out = "/Users/zzz/Desktop/chrono_brake_test/brake_comparison.png"
    plt.savefig(out, dpi=120)
    print("已保存", out)

if __name__ == "__main__":
    main()