#!/usr/bin/env bash
# CHẠY TỰ ĐỘNG MA TRẬN THÍ NGHIỆM trên x650: 4 bộ điều khiển (BO) × các kịch bản × SO_LAN lần (trạng thái thật).
# Mặc định Case I 0,5× (TOC_DO=1.0 để chạy bộ 1×).
# Cách dùng (tab node bay, đã source ~/ros2_px4_ws/install/setup.bash; Agent + PX4 gz_x650 đã chạy, thấy "Ready for takeoff!"):
#   bash ~/ros2_px4_ws/src/p01/tools/chay_ma_tran.sh            # mặc định 3 lần
#   SO_LAN=1 bash ~/ros2_px4_ws/src/p01/tools/chay_ma_tran.sh   # chạy thử 1 lần
#   KICH_BAN="c1x05_tai05 c1x05_gio" bash …/chay_ma_tran.sh     # chỉ chạy một số kịch bản
# Thứ tự xen kẽ theo vòng (lần 1 của mọi ca, rồi lần 2, ...) để trôi theo thời gian của PX4 chia đều cho các bộ.
# Ca nào đã có CSV đủ dòng thì bỏ qua → dừng giữa chừng rồi chạy lại sẽ tiếp tục từ ca còn thiếu.
# Một chuyến quá 120 s (node treo) → script DỪNG: đưa PX4 về chờ (commander mode auto:loiter, commander disarm) rồi chạy lại.
# Xong thì chạy: python3 ~/ros2_px4_ws/src/p01/tools/tong_hop_ma_tran.py
set -u
SO_LAN=${SO_LAN:-3}
# TOC_DO: tốc độ Case I. Mặc định 0,5× theo quy ước so sánh (GHI_CHU 21/11: ở 1× giới hạn vật lý lấn át khác biệt
# giữa các luật điều khiển). TOC_DO=1.0 → các ca c1_* (bộ đã chạy 25/11); 0.5 → c1x05_*.
TOC_DO=${TOC_DO:-0.5}
if [ "$TOC_DO" = "1.0" ]; then TEN_C1=c1; else TEN_C1="c1x$(echo "$TOC_DO" | tr -d '.')"; fi
# THU_MUC: thư mục con trong ma_tran_x650 để ghi kết quả (mặc định bo_thu_chuan). Dữ liệu cũ P01/P02/P06/P11: nen_tang/.
#   Ví dụ: THU_MUC=bo_thu_chuan/p07 BO="p07" bash …/chay_ma_tran.sh
GOC=~/"báo/06_ket_qua (log, đồ thị Gazebo)/gazebo_logs/ma_tran_x650"
OUT="$GOC/${THU_MUC:-bo_thu_chuan}"
mkdir -p "$OUT"
cd "$OUT" || exit 1

# Gắn odometry thật (bỏ qua nếu đã gắn)
bash ~/ros2_px4_ws/src/p01/tools/gan_odom_gazebo.sh x650 || { echo "LỖI: chưa có odometry Gazebo"; exit 1; }

# Kịch bản: tên → tham số
declare -A KB
KB[${TEN_C1}_dung]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO"
KB[${TEN_C1}_m26]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p mass_kg:=2.6"
KB[${TEN_C1}_k11]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p motor_k_scale:=1.1"
KB[tron_yaw]="-p reference_mode:=circle_yaw"
# Nhiễu ngoài đổi giữa chuyến (Gazebo ApplyLinkWrench; quỹ đạo Case I chạy từ t = 10 s): bật tại t = 15 s, giữ tới lúc hạ.
KB[${TEN_C1}_tai05]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p payload_kg:=0.5 -p dist_t_on:=15.0"
KB[${TEN_C1}_gio]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p dist_fx:=2.0 -p dist_t_on:=15.0"
# Mômen nhiễu hằng 0,2 N.m quanh trục x (Bắc) của thế giới từ t = 15 s (≈ khối tâm lệch 6,8 mm: 0,2 / (3,0·9,81)).
# Chọn < B_theta_R 0,3 để phép chiếu chống windup không cắt ước lượng θ̄_R. Hướng mũi Case I cố định nên tương đương mômen hệ thân.
KB[${TEN_C1}_mom]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p dist_tx:=0.2 -p dist_t_on:=15.0"
# TẢI THẬT 0,5 kg (DetachableJoint, vật "tai" gắn cứng dưới bụng, có khối lượng quán tính — khác *_tai05 chỉ là lực):
#   *_mang05: gắn từ dưới đất, mang suốt chuyến (tải chưa biết ngay từ lúc cất cánh).
#   *_tha05 : gắn từ dưới đất, thả tại t = 15 s (tải giảm đột ngột khi đang bám quỹ đạo).
# Script gắn vật trước mỗi chuyến và cất ra bãi đỗ sau chuyến (gan_tai / cat_tai bên dưới).
KB[${TEN_C1}_mang05]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO"
KB[${TEN_C1}_tha05]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p tai_tach_t:=15.0"
#   *_lech05: như mang05 nhưng vật lệch 4 cm về phía mũi (trục x thân) → thêm khối lượng VÀ lệch khối tâm:
#             mômen 0,5·9,81·0,04 ≈ 0,20 N.m quay theo thân (khác *_mom: mômen hằng trong hệ thế giới, không có khối lượng).
KB[${TEN_C1}_lech05]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO"
# Cơ cấu chấp hành (node đổi lệnh rotor sau phân bổ, bộ điều khiển không biết):
# (06/12/2026) awk luôn chạy LC_ALL=C: locale tiếng Việt in "0,1" → ROS nhận chuỗi, node chết (InvalidParameterType).
#   *_loe: rotor 0 còn 90 % lực từ t = 15 s.   *_tre: thêm trễ bậc 1 τ = 0,05 s cho mọi rotor suốt chuyến.
KB[${TEN_C1}_loe]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p loe_motor:=0 -p loe_eta:=0.9 -p loe_t_on:=15.0"
KB[${TEN_C1}_tre]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p motor_lag_tau:=0.05"
# 01/12/2026: P11 MẤT ỔN ĐỊNH ở τ = 0,05 s (dao động roll ~1,4 Hz tăng dần từ lúc cất cánh, lật ở t ≈ 9 s) → *_tre25: τ = 0,025 s.
KB[${TEN_C1}_tre25]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p motor_lag_tau:=0.025"
# ===== THÍ NGHIỆM PHÂN BIỆT (05/12/2026, xem GHI_CHU_CHUNG "Thay đổi cách thí nghiệm") =====
# B2 — biên độ tải lệch: cùng vật 0,5 kg (plugin chỉ gắn được vật tên "tai"), chỉ đổi độ lệch d theo trục x thân.
#   r_C = 0,5·d/3,5; r_C/l (l = 0,23 m): lech05 d 4 cm → 2,5 %; lech13 d 13 cm → 8 %; lech26 d 26 cm → 16 %.
#   Mômen quanh GC lúc treo 0,5·9,81·d: 0,20 / 0,64 / 1,28 N.m (P11 chặn B_theta_R 0,3 → dùng thêm p11B2).
#   *_lechNNt: như lechNN nhưng thả tải ở t = 15 s (mất cả khối lượng lẫn lệch khối tâm).
KB[${TEN_C1}_lech13]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO"
KB[${TEN_C1}_lech26]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO"
KB[${TEN_C1}_lech13t]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p tai_tach_t:=15.0"
KB[${TEN_C1}_lech26t]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p tai_tach_t:=15.0"
# B1 — f biến thiên, r_C cố định: treo, z hình sin A 0,5 m, chu kỳ 2 s, 8 chu kỳ (f ≈ m(9,81 ± 4,9)).
#   zsin_dung: không tải (mốc); zsin_lech13: tải lệch 13 cm.
KB[zsin_dung]="-p reference_mode:=z_sin"
KB[zsin_lech13]="-p reference_mode:=z_sin"
# C — trễ lớn hơn: τ = 0,04 s.
KB[${TEN_C1}_tre40]="-p reference_mode:=case1 -p case1_speed:=$TOC_DO -p motor_lag_tau:=0.04"
# D (06/12/2026) — nhiễu lực biến thiên theo thời gian, TREO 2 m (tách khỏi sai số do quỹ đạo): lực theo x NED bật t = 10 s,
#   giữ tới khi chạm đất; treo 40 s. treo_buoc: bậc 2 N; treo_sin<f>: 2 N·sin(2π f t), f = 0,1 / 0,5 / 1 Hz.
#   treo_sin1_tre25: như treo_sin1 + trễ motor 25 ms (quét độ lợi). Lực đã gửi ghi ở cột dist_fx_lenh.
#   Tắt nhiễu t = 40 s (06/12, sau chuyến p11gx2R0_treo_sin01): nếu giữ tới chạm đất, lúc hạ cánh θ̄/Δ̂ đứng yên mà lực
#   sin vẫn đổi → trôi > 0,5 m, script báo DỪNG dù đoạn treo hợp lệ. Cửa sổ chấm điểm: t 10–40 s.
TREO_D="-p reference_mode:=hover -p hover_time_s:=40.0 -p dist_t_on:=10.0 -p dist_t_off:=40.0"
KB[treo_buoc]="$TREO_D -p dist_fx:=2.0"
KB[treo_sin01]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=0.1"
KB[treo_sin05]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=0.5"
KB[treo_sin1]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=1.0"
KB[treo_sin1_tre25]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=1.0 -p motor_lag_tau:=0.025"
#   06/12 23:10: offline + Gazebo cho thấy luật thích nghi có ĐỈNH khuếch đại nhiễu ở 0,2–0,3 Hz, 1 Hz không phân biệt
#   → thêm 0,3 Hz (đỉnh) và quét độ lợi dưới trễ ở 0,3 Hz thay cho 1 Hz.
KB[treo_sin03]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=0.3"
KB[treo_sin03_tre25]="$TREO_D -p dist_sin_amp:=2.0 -p dist_sin_hz:=0.3 -p motor_lag_tau:=0.025"
# Ca *_ekf: giống ca gốc nhưng bộ điều khiển dùng EKF2 (state_source:=px4); sai số thật ghi ở cột gt_pos_err.
for k in "${!KB[@]}"; do KB[${k}_ekf]="${KB[$k]}"; done
nguon() { case "$1" in *_ekf) echo px4;; *) echo gazebo;; esac; }
# tron_yaw không phụ thuộc TOC_DO: đã có đủ 3 lần thì được bỏ qua.
THU_TU_KB=${KICH_BAN:-"${TEN_C1}_dung ${TEN_C1}_m26 ${TEN_C1}_k11 tron_yaw ${TEN_C1}_tai05 ${TEN_C1}_gio"}
# BO: chọn bộ điều khiển, ví dụ BO="p06c" bash …/chay_ma_tran.sh
#   p06c = P06 với c2 = 1,96 (= c3 của trục yaw). c2 mặc định 5,06 tính theo trục roll (kR_x, J1) nhưng P06 dùng chung
#   cho cả yaw → vòng thích nghi yaw tuyến tính có cặp cực 0,43 Hz, ζ = 0,07 (khớp dao động Mz 0,43 Hz đo trong tron_yaw).
THU_TU_BDK=${BO:-"p01 p02 p06 p11"}
#   p11gx05 / p11gx8: P11 với gamma_x 0,5 / 8 (mặc định 2); p11gR02 / p11gR2: P11 với gamma_R 0,2 / 2 (mặc định 0,5).
#   p02ki8: P02 với ki = 8 (mặc định 1·m = 3), cùng hệ số tích phân lực với P11 gamma_x = 8 (so sánh công bằng).
#   Quét mức chung: BO="p11gx2 p11gx4 p11gx8 p11gx16 p02ki2 p02ki4 p02ki8 p02ki16"
#   P07 (khung hình học): BO="p07gx2 p07gx4 p07gx8 p07gx16" (quét), p07 (gamma_x 2). Bản Euler đúng bài: p07e, p07enf.
#   D01 (bộ quan sát nhiễu): BO="d01l4 d01l8 d01l16 d01l32" (quét l_dob, rad/s).
ten_ctrl() { case "$1" in p11B*) echo p11;; p06c) echo p06;; p06g*) echo p06;; p11g*) echo p11;; p02ki*) echo p02;; p07e*) echo p07e;; p07*) echo p07;; d01*) echo d01;; *) echo "$1";; esac; }
# P06/P11: chặn ‖θ̄_R‖ ≤ 0,3 N.m (chống windup, xem NHAT_KY 25/11)
them_bdk() { case "$1" in p06|p11) echo "-p B_theta_R:=0.3";; p06c) echo "-p B_theta_R:=0.3 -p c2:=1.96";;
  p11gx05) echo "-p B_theta_R:=0.3 -p gamma_x:=0.5";;  p11gx8) echo "-p B_theta_R:=0.3 -p gamma_x:=8.0";;
  p02ki8) echo "-p ki:=8.0";;
  p11gR02) echo "-p B_theta_R:=0.3 -p gamma_R:=0.2";;
  # Thí nghiệm phân biệt (05/12/2026):
  #   p11B2: P11 nâng chặn B_theta_R lên 2,0 N.m (B2: tách "thua do chặn" với "thua do ước lượng gộp").
  #   p11gx<N>W0: P11 γ_x = N, BỎ e_Ω trong luật θ̄_R (k_eW = 0) (C). p06gx<N>W0: như trên cho P06.
  #   p11gx<N>r<M>: P11 γ_x = N, γ_R = M/100 (vd p11gx4r10 → γ_R 0,10) (C: quét γ_R).
  p11B2) echo "-p B_theta_R:=2.0";;
  p11gx[0-9]*W0) n=${1#p11gx}; echo "-p B_theta_R:=0.3 -p gamma_x:=${n%W0}.0 -p k_eW:=0.0";;
  p06gx[0-9]*W0) n=${1#p06gx}; echo "-p B_theta_R:=0.3 -p gamma_x:=${n%W0}.0 -p k_eW:=0.0";;
  p11gx[0-9]*r[0-9]*) n=${1#p11gx}; echo "-p B_theta_R:=0.3 -p gamma_x:=${n%%r*}.0 -p gamma_R:=$(LC_ALL=C awk "BEGIN{print ${n#*r}/100}")";;  p11gR2) echo "-p B_theta_R:=0.3 -p gamma_R:=2.0";;
  # p11gx<N>R0 (05/12/2026): P11 γ_x = N, TẮT thích nghi mômen (γ_R = 0) — kiểm θ̄_R có phải nguyên nhân lật ở tre25.
  p11gx[0-9]*R0) n=${1#p11gx}; echo "-p B_theta_R:=0.3 -p gamma_x:=${n%R0}.0 -p gamma_R:=0.0";;
  # Quét hệ số tích phân lực chung (01/12/2026): p11gx<N> → gamma_x = N, p02ki<N> → ki = N (N nguyên, vd p11gx16, p02ki2).
  p11gx[0-9]*) echo "-p B_theta_R:=0.3 -p gamma_x:=${1#p11gx}.0";;
  p02ki[0-9]*) echo "-p ki:=${1#p02ki}.0";;
  # P07 (02/12/2026): p07gx<N> → gamma_x = N; p07e = bản Euler + PD; p07enf = p07e không feedforward (đúng nguyên văn (24), (28)).
  p07gx[0-9]*) echo "-p gamma_x:=${1#p07gx}.0";;
  # p06gx<N> (05/12/2026): P06 với gamma_x = N — tách nguyên nhân P11 lật ở tre25 khi γ_x ≥ 4.
  p06gx[0-9]*) echo "-p B_theta_R:=0.3 -p gamma_x:=${1#p06gx}.0";;
  p07enf) echo "-p p07_ff:=false";;  p07e) echo "";;
  # p07gR<N>: k_rC = N/1000 (vd p07gR86 → 0,086)
  p07gR[0-9]*) echo "-p k_rC:=$(LC_ALL=C awk "BEGIN{print ${1#p07gR}/1000}")";;
  # D01 (06/12/2026): bộ quan sát nhiễu NDO (4). d01l<N> → l_dob = N rad/s (cả xy và z); d01 = mặc định l 4.
  #   Tư thế P11, γ_R = 0 (mặc định của nhánh d01). Quét: BO="d01l4 d01l8 d01l16 d01l32".
  #   d01l<N>xem: CHẨN ĐOÁN — bộ quan sát chạy và ghi CSV nhưng không bù (dob_ap false) → bay như P11 không thích nghi lực.
  d01l[0-9]*xem) n=${1#d01l}; echo "-p l_dob:=${n%xem}.0 -p dob_ap:=false";;
  d01l[0-9]*) echo "-p l_dob:=${1#d01l}.0";;
  *) echo "";; esac; }

# Vật tải thật: chỉ các ca *_mang05*, *_tha05*.
# KHÔNG xóa rồi tạo lại vật "tai": plugin DetachableJoint không gắn được vật mới cùng tên (thử 01/12/2026).
# Cách làm: tạo vật MỘT LẦN mỗi phiên PX4; mỗi chuyến: tách → dời vật (đang nằm yên, có collision) xuống đất ngay dưới
# bụng UAV → gắn lại. Sau chuyến: tách → dời ra bãi đỗ xa quỹ đạo.
co_tai() { case "$1" in *_mang05*|*_tha05*|*_lech05*|*_lech13*|*_lech26*|zsin_lech*) return 0;; *) return 1;; esac; }
# Độ lệch vật theo trục x thân (m): chỉ ca *_lech05*.
lech_tai() { case "$1" in *_lech05*) echo 0.04;; *_lech13*|zsin_lech13*) echo 0.13;; *_lech26*) echo 0.26;; *) echo 0;; esac; }
SDF_TAI="${PX4_DIR:-$HOME/PX4-Autopilot}/Tools/simulation/gz/models/tai_05/model.sdf"
BAI_DO_TAI="x: -10, y: -10, z: 0.03"     # bãi đỗ vật khi không dùng (khung ENU của Gazebo)
gui_tai() { gz topic -t "/x650/tai/$1" -m gz.msgs.Empty -p ' ' > /dev/null 2>&1; }   # $1 = tach | gan
doi_tai() {   # $1 = "x: .., y: .., z: .."
  gz service -s /world/default/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"tai\", position: {$1}, orientation: {w: 1}" | grep -q "data: true"
}
# Vị trí và góc (x y z roll pitch yaw) của một model trong khung thế giới; rỗng nếu không có model.
pose_model() { gz model -m "$1" -p 2>/dev/null | awk '/Pose/{getline; gsub(/[][]/,""); p=$1" "$2" "$3; getline; gsub(/[][]/,""); print p, $1, $2, $3; exit}'; }
gan_tai() {   # $1 = độ lệch theo trục x thân (m), mặc định 0
  local d=${1:-0}
  local p; p=$(pose_model x650_0); [ -n "$p" ] || { echo "LỖI: không đọc được vị trí x650_0"; return 1; }
  # Tâm vật z = 0,03 m: nằm trên đất (đáy vật ngang đáy càng), giữa hai càng; lệch d theo hướng mũi (yaw ENU).
  local vt; vt=$(python3 -c "import sys,math; x,y,z,r,pt,yw=map(float,sys.argv[1].split()); d=float(sys.argv[2]); print(f'x: {x+d*math.cos(yw):.4f}, y: {y+d*math.sin(yw):.4f}, z: 0.03')" "$p" "$d")
  if [ -z "$(pose_model tai)" ]; then
    # Lần đầu của phiên PX4: tạo vật → plugin tự gắn.
    gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
      --req "sdf_filename: \"$SDF_TAI\", name: \"tai\", pose: {position: {$vt}}" \
      | grep -q "data: true" || { echo "LỖI: không tạo được vật tai ($SDF_TAI)"; return 1; }
    sleep 2
    echo "Đã tạo vật tai (lần đầu của phiên PX4)"
    return 0
  fi
  gui_tai tach; sleep 1
  doi_tai "$vt" || { echo "LỖI: không dời được vật tai"; return 1; }
  sleep 1
  # Nghe trạng thái trong lúc gửi lệnh gắn: plugin chỉ phát khi trạng thái đổi.
  local tt; tt=$(mktemp)
  timeout 4 gz topic -e -t /x650/tai/trang_thai -n 1 > "$tt" 2>/dev/null &
  sleep 0.5; gui_tai gan; wait
  grep -q attached "$tt" || { echo "LỖI: plugin không báo 'attached' sau lệnh gắn ($(cat "$tt"))"; rm -f "$tt"; return 1; }
  rm -f "$tt"; sleep 1
}
cat_tai() { gui_tai tach; sleep 3; doi_tai "$BAI_DO_TAI" > /dev/null; }

tong=$(( SO_LAN * $(echo $THU_TU_BDK | wc -w) * $(echo $THU_TU_KB | wc -w) )); dem=0
for lan in $(seq 1 "$SO_LAN"); do
  for kb in $THU_TU_KB; do
    for bdk in $THU_TU_BDK; do
      dem=$((dem+1))
      csv="x650_${bdk}_${kb}_g${lan}.csv"
      if [ -f "$csv" ] && [ "$(wc -l < "$csv")" -gt 2500 ]; then
        echo "[$dem/$tong] Đã có $csv, bỏ qua"; continue
      fi
      echo "[$dem/$tong] $(date +%H:%M:%S) Bay $csv"
      # GHI_TRE=1: ghi thêm dữ liệu đo trễ ra *_tre.csv (phân tích: python3 tools/do_tre.py <tệp>)
      GHI_TRE_ARG=""; [ "${GHI_TRE:-0}" = "1" ] && GHI_TRE_ARG="-p ghi_tre_csv:=${csv%.csv}_tre.csv"
      if co_tai "$kb"; then gan_tai "$(lech_tai "$kb")" || exit 1; fi
      # shellcheck disable=SC2046
      timeout --signal=INT 120 ros2 run p01 uav_simple --ros-args -p controller:=$(ten_ctrl "$bdk") -p vehicle:=x650 \
        -p state_source:=$(nguon "$kb") ${KB[$kb]} $(them_bdk "$bdk") -p log_csv:="$csv" $GHI_TRE_ARG > "${csv%.csv}.log" 2>&1
      ma=$?
      if co_tai "$kb"; then cat_tai; fi
      # Kiểm tra chuyến bay an toàn: sai số vị trí < 0,5 m trong MỌI giai đoạn đã cất cánh (7, 3, 5, 4).
      # NGUONG_AT (05/12/2026): đổi ngưỡng (m). Ca tải lệch lớn (lech13, lech26, zsin_lech13) trôi ~0,5 m lúc cất cánh vì
      #   r̂_C / θ̄_R bắt đầu từ 0 → chạy với NGUONG_AT=1.0. UAV lật vẫn bị chặn ở lần arm sau (node kiểm R33).
      # (25/11/2026: PX4 từ chối arm nhưng node vẫn chạy hết và ghi CSV sai, UAV nằm dưới đất, ex = 2 m.)
      # (01/12/2026: P02 trễ τ = 0,05 s dao động 80 cm rồi rơi khi hạ (1,7 m) nhưng lọt ngưỡng cũ 1 m chỉ xét stage 3
      #  → chuyến sau cất cánh từ UAV đã lật. Ngưỡng an toàn này KHÁC ngưỡng đạt/không đạt của bộ thử.)
      if ! python3 -c "import csv,sys; r=list(csv.DictReader(open(sys.argv[1]))); e=[float(x['position_error']) for x in r if float(x['stage']) in (7,3,5,4)]; sys.exit(0 if e and max(e)<float(sys.argv[2]) else 1)" "$csv" "${NGUONG_AT:-0.5}" 2>/dev/null; then
        echo "DỪNG: $csv — UAV không cất cánh / mất bám (sai số > ${NGUONG_AT:-0.5} m). Xem tab PX4; nếu UAV lật: khởi động lại Agent + PX4."
        mv "$csv" "${csv%.csv}_LOI.csv"; mv "${csv%.csv}.log" "${csv%.csv}_LOI.log"
        exit 1
      fi
      if [ $ma -ne 0 ] || ! grep -q "Đã hạ cánh và disarm" "${csv%.csv}.log"; then
        echo "DỪNG: chuyến $csv không kết thúc bình thường (mã $ma). Xem ${csv%.csv}.log"
        echo "Đưa PX4 về chờ: commander mode auto:loiter ; commander disarm  — rồi chạy lại script (ca đã xong được bỏ qua)."
        rm -f "$csv"
        exit 1
      fi
      sleep 5   # chờ PX4 ổn định sau disarm
    done
  done
done
echo "XONG $tong chuyến. Tổng hợp: python3 ~/ros2_px4_ws/src/p01/tools/tong_hop_ma_tran.py"
