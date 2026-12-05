#!/usr/bin/env python3
"""TỔNG HỢP MA TRẬN THÍ NGHIỆM x650 (kết quả của chay_ma_tran.sh).

Đọc gazebo_logs/ma_tran_x650/x650_<bdk>_<kịch bản>_g<lần>.csv, tính chỉ số trên ĐOẠN BAY QUỸ ĐẠO:
  - case1 (c1_* = 1×, c1x05_* = 0,5×): stage 3 (sau cất cánh tới trước bay về), giống các bảng X500 trước đây.
  - tron_yaw: 24 s kể từ lúc bắt đầu quỹ đạo (stage 3 + 3 s chờ).
Chỉ số: RMS và max ‖e_x‖ (cm), số mẫu bão hòa, thời điểm cuối cùng Ψ ≥ 0,01 (yaw/tư thế hội tụ hẳn), ‖θ̄_R‖ max.
  Dao động tư thế cuối chuyến (bổ sung 25/11): góc sai tư thế lớn nhất θ = arccos(1 − Ψ) (độ) và độ lệch chuẩn Mz (N.m)
  trên 14 s cuối của đoạn đo. Lý do: Ψ < 0,01 (θ < 8,1°) vẫn để lọt dao động yaw của P06 (θ tới khoảng 6,5°).
BỘ THỬ CHUẨN (bổ sung 01/12/2026, chỉ ca case1; ngưỡng thống nhất với người dùng 01/12):
  e_cuoi  : sai số TB 5 s cuối stage 3 (cm)              → đạt nếu ≤ 2 cm
  e_max   : max stage 3 (cm, cột max_cm)                  → ≤ 15 cm
  e_cc    : max lúc cất cánh (stage 7) (cm)               → chỉ báo, nằm trong điều kiện an toàn
  sự kiện : mốc t0 = lần đầu dist_active / tai_tach / loe_active bật (ca tai05, gio, mom, tha05, loe)
    e_dinh: max trong [t0, t0 + 5 s) (cm)
    t_ph  : từ t0 tới lúc sai số < max(2 cm; 1,5 × RMS 5 s trước t0) và GIỮ ≥ 3 s, trong stage 3 → ≤ 5 s
            (nan = không phục hồi trong chuyến → không đạt)
  bh_lt   : đoạn bão hòa liên tục dài nhất khi đã cất cánh (s) → ≤ 0,5 s
  ha_ngang: sai số NGANG lớn nhất khi hạ (stage 4) (cm); Ψ max khi hạ → hạ an toàn nếu ≤ 15 cm và Ψ < 0,5
            (dùng sai số ngang vì đích độ cao khi hạ đặt dưới mặt đất 10 cm, sai số 3D luôn ~10 cm khi chạm đất)
  dat     : 1 nếu đạt mọi ngưỡng áp dụng.
  Chẩn đoán (không chấm): tỉ lệ thời gian ‖θ̄_R‖ ≥ 0,99·B_THETA_R; độ lệch chuẩn phần tần cao (> ~2 Hz) của M_x, M_y.
  Ngưỡng là GIẢ ĐỊNH của bộ thử (chưa gắn yêu cầu nhiệm vụ) — so sánh chính bằng các số liên tục.
Ghi: tong_hop_tung_lan.csv, tong_hop_trung_binh.csv và in bảng TB ± ĐLC ra màn hình.
Chỉ dùng thư viện chuẩn + numpy.
"""
import csv
import glob
import os
import sys
import re
from collections import defaultdict

import numpy as np

# Thư mục dữ liệu: tham số dòng lệnh (thư mục con trong ma_tran_x650, hoặc đường dẫn đầy đủ), mặc định bo_thu_chuan.
#   python3 tong_hop_ma_tran.py nen_tang      → đọc ma_tran_x650/nen_tang
GOC = os.path.expanduser("~/báo/06_ket_qua (log, đồ thị Gazebo)/gazebo_logs/ma_tran_x650")
_arg = next((a for a in sys.argv[1:] if not a.startswith("-")), "bo_thu_chuan")
THU_MUC = os.environ.get("MA_TRAN_DIR", _arg if os.path.isabs(_arg) else os.path.join(GOC, _arg))
B_THETA_R = 0.3          # chặn chiếu θ̄_R dùng cho P06/P11 trong chay_ma_tran.sh
NG = {"e_max": 15.0, "e_cuoi": 2.0, "t_ph": 5.0, "bh_lt": 0.5, "ha_ngang": 15.0, "psi_ha": 0.5}
MAU = re.compile(r"x650_(p01|p02|p06c|p06gx\d+W0|p06gx\d+|p06|p07gx\d+|p07gR\d+|p07enf|p07e|p07|p11gx\d+R0|p11gx\d+W0|p11gx\d+r\d+|p11B2|p11g[xR]\d+|p11|p02ki\d+)_(c1(?:x\d+)?_(?:dung|m26|k11|tai05|gio|mom|mang05|tha05|lech05|lech13t|lech13|lech26t|lech26|loe|tre40|tre25|tre)(?:_ekf)?|tron_yaw(?:_ekf)?|zsin_(?:dung|lech13))_g(\d+)\.csv$")


def doc(duong_dan):
    with open(duong_dan, newline="") as f:
        r = csv.reader(f)
        cot = next(r)
        so = np.array([[float(v) for v in dong] for dong in r if len(dong) == len(cot)])
    d = {c: so[:, i] for i, c in enumerate(cot)}
    # Chuyến chạy bằng EKF2 (state_source_gazebo = 0): đo bằng sai số THẬT (cột gt_pos_err), giữ sai số theo EKF2
    # ở cột position_error_ekf. Chuyến cũ không có cột gt_* thì giữ nguyên.
    # Bỏ lệch khung GT − EKF đo lúc còn trên đất (stage 0): quỹ đạo đặt tương đối điểm cất cánh nên lệch khung
    # cố định này không làm UAV bay sai; chỉ phần EKF trôi/nhiễu SAU khi cất cánh mới là sai số thật (sửa 27/11).
    if "gt_pos_err" in d and "state_source_gazebo" in d and (d["state_source_gazebo"] < 0.5).all():
        d["position_error_ekf"] = d["position_error"]
        G = np.column_stack([d["gt_x"], d["gt_y"], d["gt_z"]])
        K = np.column_stack([d["x"], d["y"], d["z"]])
        lech = (G - K)[d["stage"] == 0].mean(axis=0)
        d["lech_khung_z_cm"] = np.full(len(G), lech[2] * 100.0)
        d["position_error"] = np.linalg.norm(G - lech - np.column_stack([d["xd"], d["yd"], d["zd"]]), axis=1)
        P = G - lech
    else:
        P = np.column_stack([d["x"], d["y"], d["z"]])
    d["e_ngang"] = np.hypot(P[:, 0] - d["xd"], P[:, 1] - d["yd"])
    return d


def doan_dai_nhat(co, t):
    """Thời gian (s) của đoạn liên tục dài nhất có co = True."""
    tot, bd = 0.0, None
    for i in range(len(co)):
        if co[i] and bd is None:
            bd = t[i]
        if bd is not None and (not co[i] or i == len(co) - 1):
            tot = max(tot, (t[i] if co[i] else t[i - 1]) - bd)
            bd = None
    return tot


def bo_thu(d):
    """Chỉ số bộ thử chuẩn (xem đầu tệp). d: dữ liệu một chuyến case1."""
    t, st = d["t"], d["stage"]
    e = d["position_error"] * 100.0
    bay = st == 3
    tb = t[bay]
    o = {"e_cuoi_cm": float(e[bay & (t >= tb.max() - 5.0)].mean()),
         "e_cc_cm": float(e[st == 7].max()) if (st == 7).any() else float("nan"),
         "e_dinh_cm": float("nan"), "t_ph_s": float("nan"), "t0_su_kien": float("nan")}
    # Mốc sự kiện
    moc = [t[d[c] > 0.5].min() for c in ("dist_active", "tai_tach", "loe_active") if c in d and (d[c] > 0.5).any()]
    if moc:
        t0 = min(moc)
        o["t0_su_kien"] = float(t0)
        w = bay & (t >= t0) & (t < t0 + 5.0)
        o["e_dinh_cm"] = float(e[w].max())
        truoc = bay & (t >= t0 - 5.0) & (t < t0)
        dai = max(2.0, 1.5 * float(np.sqrt(np.mean(e[truoc] ** 2)))) if truoc.any() else 2.0
        sau = bay & (t >= t0)
        ts, es = t[sau], e[sau]
        tren = np.where(es >= dai)[0]
        # Sau mẫu cuối cùng ≥ dải, sai số nằm trong dải tới hết stage 3; cần ≥ 3 s để tính là đã phục hồi.
        # Tìm mốc sớm nhất k sao cho [ts[k], ts[k] + 3 s] không có mẫu nào ≥ dải.
        for k in range(len(ts)):
            if es[k] >= dai:
                continue
            j = np.searchsorted(ts, ts[k] + 3.0, side="right")
            if ts[-1] < ts[k] + 3.0:
                break
            if not (es[k:j] >= dai).any():
                o["t_ph_s"] = float(ts[k] - t0)
                break
        o["dai_phuc_hoi_cm"] = dai
    # Bão hòa liên tục khi đã cất cánh
    bay_all = np.isin(st, (7, 3, 5, 4))
    o["bh_lt_s"] = float(doan_dai_nhat(d["saturated"][bay_all] > 0.5, t[bay_all]))
    # Hạ cánh
    ha = st == 4
    o["ha_ngang_cm"] = float(d["e_ngang"][ha].max() * 100.0) if ha.any() else float("nan")
    o["psi_ha_max"] = float(d["Psi"][ha].max()) if ha.any() else float("nan")
    # Chẩn đoán
    if "thR_x" in d:
        nR = np.linalg.norm(np.column_stack([d["thR_x"], d["thR_y"], d["thR_z"]]), axis=1)
        o["thR_cham_chan"] = float((nR[bay_all] >= 0.99 * B_THETA_R).mean())
    else:
        o["thR_cham_chan"] = float("nan")
    w = np.isin(st, (3, 5))
    def tan_cao(x):  # trừ trung bình trượt 0,5 s (100 Hz → 50 mẫu) → giữ phần > ~2 Hz
        k = np.ones(50) / 50.0
        return float((x - np.convolve(x, k, mode="same"))[25:-25].std())
    o["M_tan_cao"] = float(np.hypot(tan_cao(d["Mx"][w]), tan_cao(d["My"][w])))
    return o


def danh_gia(o, e_max):
    """1 nếu đạt mọi ngưỡng áp dụng, kèm chuỗi lý do trượt."""
    truot = []
    if e_max > NG["e_max"]: truot.append("e_max")
    if o["e_cuoi_cm"] > NG["e_cuoi"]: truot.append("e_cuoi")
    if not np.isnan(o["t0_su_kien"]) and not (o["t_ph_s"] <= NG["t_ph"]): truot.append("t_ph")
    if o["bh_lt_s"] > NG["bh_lt"]: truot.append("bao_hoa")
    if not (o["ha_ngang_cm"] <= NG["ha_ngang"] and o["psi_ha_max"] < NG["psi_ha"]): truot.append("ha_canh")
    return (0 if truot else 1), "+".join(truot)


def chi_so(d, kb):
    t, st = d["t"], d["stage"]
    bay = st == 3
    if kb == "tron_yaw":
        t0 = t[bay].min() + 3.0
        m = (t >= t0) & (t <= t0 + 24.0)
    else:
        t0 = t[bay].min()
        m = bay
    e = d["position_error"][m] * 100.0
    psi = d["Psi"][m]
    tt = t[m] - t0
    xau = np.where(psi >= 0.01)[0]
    cuoi = tt >= tt.max() - 14.0
    out = {
        "rms_cm": float(np.sqrt(np.mean(e ** 2))),
        "max_cm": float(e.max()),
        "bao_hoa": int(d["saturated"][m].sum()),
        "goc_cuoi_max_deg": float(np.degrees(np.arccos(np.clip(1.0 - psi[cuoi], -1.0, 1.0))).max()),
        "Mz_cuoi_dlc": float(d["Mz"][m][cuoi].std()),
        "psi_hoi_tu_s": float(tt[xau[-1]]) if len(xau) else 0.0,
        "thR_max": float(np.linalg.norm(np.column_stack([d["thR_x"][m], d["thR_y"][m], d["thR_z"][m]]), axis=1).max())
        if "thR_x" in d else float("nan"),
        "rms_5s_sau_nhieu_cm": float("nan"), "max_5s_sau_nhieu_cm": float("nan"), "rms_sau_5s_cm": float("nan"),
        "thx_cuoi": float("nan"), "thR_cuoi": float("nan"),
    }
    if kb != "tron_yaw":
        o = bo_thu(d)
        o["dat"], o["truot"] = danh_gia(o, out["max_cm"])
        out.update(o)
    # Kịch bản có nhiễu ngoài đổi giữa chuyến: tách 5 s ngay sau khi nhiễu bật (hồi phục) và phần còn lại của quỹ đạo.
    if "dist_active" in d and (d["dist_active"] > 0.5).any():
        t_on = t[d["dist_active"] > 0.5].min()
        t_het = t[m].max()
        e_all = d["position_error"] * 100.0
        w1 = m & (t >= t_on) & (t < t_on + 5.0)
        w2 = m & (t >= t_on + 5.0) & (t <= t_het)
        if w1.any():
            out["rms_5s_sau_nhieu_cm"] = float(np.sqrt(np.mean(e_all[w1] ** 2)))
            out["max_5s_sau_nhieu_cm"] = float(e_all[w1].max())
        if w2.any():
            out["rms_sau_5s_cm"] = float(np.sqrt(np.mean(e_all[w2] ** 2)))
        # Ước lượng nhiễu cuối đoạn đo (5 s cuối): ‖θ̄_x‖ (N), ‖θ̄_R‖ (N.m) — so với nhiễu thật đã đặt.
        w3 = m & (t >= t_het - 5.0)
        if "thR_x" in d and w3.any():
            out["thx_cuoi"] = float(np.linalg.norm(np.column_stack([d["thx_x"][w3], d["thx_y"][w3], d["thx_z"][w3]]), axis=1).mean())
            out["thR_cuoi"] = float(np.linalg.norm(np.column_stack([d["thR_x"][w3], d["thR_y"][w3], d["thR_z"][w3]]), axis=1).mean())
    return out


def main():
    hang = []
    for p in sorted(glob.glob(os.path.join(THU_MUC, "x650_*.csv"))):
        k = MAU.search(os.path.basename(p))
        if not k:
            continue
        bdk, kb, lan = k.group(1), k.group(2), int(k.group(3))
        try:
            c = chi_so(doc(p), kb)
        except Exception as loi:  # tệp hỏng/chưa đủ: báo và bỏ qua
            print("Bỏ qua", os.path.basename(p), loi)
            continue
        hang.append({"bdk": bdk, "kich_ban": kb, "lan": lan, **c})
    if not hang:
        print("Chưa có CSV nào trong", THU_MUC)
        return
    ten = ["bdk", "kich_ban", "lan", "rms_cm", "max_cm", "bao_hoa", "goc_cuoi_max_deg", "Mz_cuoi_dlc", "psi_hoi_tu_s", "thR_max",
           "rms_5s_sau_nhieu_cm", "max_5s_sau_nhieu_cm", "rms_sau_5s_cm",
           "thx_cuoi", "thR_cuoi"]
    ten_bt = ["e_cuoi_cm", "e_cc_cm", "t0_su_kien", "e_dinh_cm", "t_ph_s", "dai_phuc_hoi_cm", "bh_lt_s", "ha_ngang_cm",
              "psi_ha_max", "thR_cham_chan", "M_tan_cao", "dat", "truot"]
    ten += ten_bt
    with open(os.path.join(THU_MUC, "tong_hop_tung_lan.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=ten, restval="")
        w.writeheader()
        w.writerows(hang)

    nhom = defaultdict(list)
    for h in hang:
        nhom[(h["kich_ban"], h["bdk"])].append(h)
    tb = []
    for (kb, bdk), ds in sorted(nhom.items()):
        r = np.array([h["rms_cm"] for h in ds])
        tb.append({
            "kich_ban": kb, "bdk": bdk, "so_lan": len(ds),
            "rms_tb_cm": r.mean(), "rms_dlc_cm": r.std(ddof=1) if len(r) > 1 else 0.0,
            "max_tb_cm": np.mean([h["max_cm"] for h in ds]),
            "bao_hoa_tb": np.mean([h["bao_hoa"] for h in ds]),
            "psi_hoi_tu_tb_s": np.mean([h["psi_hoi_tu_s"] for h in ds]),
            "goc_cuoi_max_tb_deg": np.mean([h["goc_cuoi_max_deg"] for h in ds]),
            "Mz_cuoi_dlc_tb": np.mean([h["Mz_cuoi_dlc"] for h in ds]),
            "rms_5s_sau_nhieu_tb_cm": np.mean([h["rms_5s_sau_nhieu_cm"] for h in ds]),
            "max_5s_sau_nhieu_tb_cm": np.mean([h["max_5s_sau_nhieu_cm"] for h in ds]),
            "rms_sau_5s_tb_cm": np.mean([h["rms_sau_5s_cm"] for h in ds]),
            "thx_cuoi_tb": np.mean([h["thx_cuoi"] for h in ds]),
            "thR_cuoi_tb": np.mean([h["thR_cuoi"] for h in ds]),
            # Bộ thử chuẩn: TB các chỉ số liên tục; t_ph lấy giá trị XẤU NHẤT (nan nếu có lần không phục hồi);
            # đạt = số lần đạt / số lần.
            **({} if "dat" not in ds[0] else {
                "e_cuoi_tb_cm": np.mean([h["e_cuoi_cm"] for h in ds]),
                "e_cc_tb_cm": np.mean([h["e_cc_cm"] for h in ds]),
                "e_dinh_tb_cm": np.mean([h["e_dinh_cm"] for h in ds]),
                "t_ph_xau_nhat_s": (float("nan") if any(np.isnan(h["t_ph_s"]) for h in ds) else max(h["t_ph_s"] for h in ds))
                if not np.isnan(ds[0]["t0_su_kien"]) else float("nan"),
                "bh_lt_max_s": max(h["bh_lt_s"] for h in ds),
                "M_tan_cao_tb": np.mean([h["M_tan_cao"] for h in ds]),
                "thR_cham_chan_tb": np.mean([h["thR_cham_chan"] for h in ds]),
                "dat": f"{sum(h['dat'] for h in ds)}/{len(ds)}",
                "truot": ";".join(sorted({h["truot"] for h in ds if h["truot"]})),
            }),
        })
    cot_tb = list(dict.fromkeys(k for h in tb for k in h))
    with open(os.path.join(THU_MUC, "tong_hop_trung_binh.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cot_tb, restval="")
        w.writeheader()
        for h in tb:
            w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in h.items()})

    print(f"{'kịch bản':12s} {'bộ':7s} {'n':>2s} {'RMS TB ± ĐLC (cm)':>18s} {'max TB':>7s} {'bão hòa':>8s} {'Ψ hội tụ (s)':>12s} {'θ cuối (°)':>10s} {'σMz cuối':>9s}"
          f" {'5s sau nhiễu RMS/max':>21s} {'sau đó RMS':>11s} {'‖θ̄x‖/‖θ̄R‖ cuối':>17s}")
    for h in tb:
        nh = "" if np.isnan(h["rms_5s_sau_nhieu_tb_cm"]) else \
            f" {h['rms_5s_sau_nhieu_tb_cm']:10.2f}/{h['max_5s_sau_nhieu_tb_cm']:<10.2f} {h['rms_sau_5s_tb_cm']:11.2f}" + \
            ("" if np.isnan(h["thR_cuoi_tb"]) else f" {h['thx_cuoi_tb']:8.2f}/{h['thR_cuoi_tb']:<8.3f}")
        print(f"{h['kich_ban']:12s} {h['bdk']:7s} {h['so_lan']:2d} {h['rms_tb_cm']:9.2f} ± {h['rms_dlc_cm']:5.2f}"
              f" {h['max_tb_cm']:7.2f} {h['bao_hoa_tb']:8.0f} {h['psi_hoi_tu_tb_s']:12.1f} {h['goc_cuoi_max_tb_deg']:10.2f} {h['Mz_cuoi_dlc_tb']:9.3f}{nh}")
    # Bảng bộ thử chuẩn
    bt = [h for h in tb if "dat" in h]
    if bt:
        print(f"\nBỘ THỬ CHUẨN (ngưỡng: e_max ≤ {NG['e_max']:g}, e_cuối ≤ {NG['e_cuoi']:g} cm, t_ph ≤ {NG['t_ph']:g} s,"
              f" bão hòa liên tục ≤ {NG['bh_lt']:g} s, hạ ngang ≤ {NG['ha_ngang']:g} cm)")
        print(f"{'kịch bản':16s} {'bộ':7s} {'RMS':>6s} {'max':>6s} {'e_cuối':>6s} {'e_cc':>6s} {'e_đỉnh':>6s} {'t_ph':>5s}"
              f" {'bh':>5s} {'M_tc':>6s} {'chặn':>5s} {'đạt':>4s}  trượt")
        for h in bt:
            f = lambda v, w=6, p=2: (" " * (w - 1) + "-") if np.isnan(v) else f"{v:{w}.{p}f}"
            print(f"{h['kich_ban']:16s} {h['bdk']:7s} {h['rms_tb_cm']:6.2f} {h['max_tb_cm']:6.2f} {f(h['e_cuoi_tb_cm'])}"
                  f" {f(h['e_cc_tb_cm'])} {f(h['e_dinh_tb_cm'])} {f(h['t_ph_xau_nhat_s'], 5, 1)} {h['bh_lt_max_s']:5.2f}"
                  f" {h['M_tan_cao_tb']:6.3f} {f(h['thR_cham_chan_tb'], 5, 2)} {h['dat']:>4s}  {h['truot']}")
    print("Đã ghi tong_hop_tung_lan.csv, tong_hop_trung_binh.csv trong", THU_MUC)


if __name__ == "__main__":
    main()
