#!/usr/bin/env python3
"""ĐO TRỄ CHUỖI ĐIỀU KHIỂN từ tệp ghi_tre_csv của uav_simple (xem include/uav_research/chung/gz_ghi_tre.hpp).

Cách dùng: python3 do_tre.py <tệp_tre.csv> [t_bat_dau_s t_ket_thuc_s]
  (khoảng thời gian tính từ dòng đầu tệp; mặc định bỏ 15 s đầu (chờ, cất cánh) và lấy tới hết)

Kết quả:
  1. u → lenh : trễ truyền node → uXRCE-DDS → PX4 → cầu gz (trễ thuần, tương quan chéo của đạo hàm)
  2. lenh → quay : mô hình động cơ Gazebo, khớp  quay(t) = k · lọc_bậc1_τ( lenh(t − d) )
  3. u → quay : cả chuỗi phía chấp hành (cùng mô hình như 2)
  4. odometry : chu kỳ phát và trễ từ lúc Gazebo đóng tem tới lúc node nhận
Chỉ là phép đo trên mô phỏng; không suy ra trễ của Pixhawk thật.
"""
import sys

import numpy as np
import pandas as pd

DT = 0.001  # lưới lấy mẫu chung 1 ms


def doc(path):
    d = pd.read_csv(path)
    d["t"] = (d.ns - d.ns.min()) * 1e-9
    return {k: g.sort_values("t").reset_index(drop=True) for k, g in d.groupby("loai")}


def luoi(g, cot, t):
    """Giữ mẫu bậc 0 (giá trị gần nhất trước đó) trên lưới t."""
    i = np.searchsorted(g.t.values, t, side="right") - 1
    i = np.clip(i, 0, len(g) - 1)
    return g[cot].values[i]


def tre_thuan(a, b, max_lag_s=0.2):
    """Trễ (s) để b khớp a dịch phải: tương quan chéo của đạo hàm (bỏ thành phần chậm/lệch)."""
    da, db = np.diff(a), np.diff(b)
    da = (da - da.mean()) / (da.std() + 1e-12)
    db = (db - db.mean()) / (db.std() + 1e-12)
    n = int(max_lag_s / DT)
    c = [np.dot(da[: len(da) - k], db[k:]) / (len(da) - k) for k in range(n)]
    k = int(np.argmax(c))
    return k * DT, c[k]


try:
    from scipy.signal import lfilter
except ImportError:  # sudo apt install python3-scipy
    lfilter = None


def loc_bac1(x, tau):
    """Lọc bậc 1 rời rạc (Euler lùi), điều kiện đầu = x[0]."""
    if tau <= 0:
        return x.copy()
    a = DT / (tau + DT)
    if lfilter is not None:
        return lfilter([a], [1, -(1 - a)], x - x[0]) + x[0]
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    return y


def khop_bac1(vao, ra):
    """Tìm d (trễ thuần), τ (bậc 1), k (hệ số) cực tiểu sai số bình phương. Trả về d, τ, k, R²."""
    tot = None
    for d in np.arange(0.0, 0.081, 0.002):
        n = int(round(d / DT))
        x = np.r_[np.full(n, vao[0]), vao[: len(vao) - n]]
        for tau in np.arange(0.0, 0.151, 0.005):
            y = loc_bac1(x, tau)
            A = np.c_[y, np.ones_like(y)]
            hs, *_ = np.linalg.lstsq(A, ra, rcond=None)
            e = ra - A @ hs
            r2 = 1 - e.var() / ra.var()
            if tot is None or r2 > tot[3]:
                tot = (d, tau, hs[0], r2)
    return tot


def main():
    s = doc(sys.argv[1])
    for k in ("u", "lenh", "quay", "odo"):
        if k not in s:
            sys.exit(f"Thiếu dòng loại '{k}' trong tệp (kiểm tra plugin JointStatePublisher / tên topic).")
    t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
    t1 = float(sys.argv[3]) if len(sys.argv) > 3 else min(g.t.max() for g in s.values())
    t = np.arange(t0, t1, DT)
    print(f"Khoảng phân tích: {t0:.1f}–{t1:.1f} s ({len(t)} mẫu 1 ms)")
    for k in ("u", "lenh", "quay", "odo"):
        g = s[k][(s[k].t >= t0) & (s[k].t <= t1)]
        print(f"  {k:5s}: {len(g):6d} dòng, chu kỳ trung vị {np.median(np.diff(g.t.values)) * 1e3:.2f} ms")

    print("\n1. u → lenh (trễ truyền node → PX4 → Gazebo, trễ thuần):")
    for i in range(4):
        tr, c = tre_thuan(luoi(s["u"], f"v{i}", t), luoi(s["lenh"], f"v{i}", t))
        print(f"   rotor {i}: {tr * 1e3:5.1f} ms (tương quan {c:.2f})")

    print("\n2. lenh → quay (mô hình động cơ Gazebo; SDF: timeConstantUp 0,03 / Down 0,05 s):")
    for i in range(4):
        d, tau, k, r2 = khop_bac1(luoi(s["lenh"], f"v{i}", t), luoi(s["quay"], f"v{i}", t))
        print(f"   rotor {i}: trễ thuần {d * 1e3:4.0f} ms, τ {tau * 1e3:4.0f} ms, hệ số {k:.4f}, R² {r2:.3f}")

    print("\n3. u → quay (cả chuỗi chấp hành):")
    for i in range(4):
        d, tau, k, r2 = khop_bac1(luoi(s["u"], f"v{i}", t), luoi(s["quay"], f"v{i}", t))
        print(f"   rotor {i}: trễ thuần {d * 1e3:4.0f} ms, τ {tau * 1e3:4.0f} ms, R² {r2:.3f}")

    print("\n4. Odometry thật (đo trạng thái):")
    q = s["quay"].dropna(subset=["sim"])
    o = s["odo"].dropna(subset=["sim"])
    if len(q) and len(o):
        lech = (q.t - q.sim).min()  # quy đổi sim → đồng hồ node, lấy bản tin đến nhanh nhất
        tre = (o.t - (o.sim + lech)).values
        print(f"   chu kỳ phát {np.median(np.diff(o.sim.values)) * 1e3:.1f} ms; trễ nhận trung vị {np.median(tre) * 1e3:.1f} ms,"
              f" p95 {np.percentile(tre, 95) * 1e3:.1f} ms (so với joint_state nhanh nhất)")
    else:
        print("   không có tem thời gian sim trong bản tin → không tính được")
    print("\nCộng thêm: node chạy 100 Hz → giữ mẫu trung bình ~5 ms giữa lúc nhận trạng thái và lúc tính lệnh.")


if __name__ == "__main__":
    main()
