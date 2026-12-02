# 2026-12-01 · `7e5ef61` 동결 후 외부 AI 논의 및 Antigravity 선행 검증

- **기준 커밋**: `7e5ef61` (`paper/jint-2026-12`, `JINT/V-lidar초안_1.pdf` 26쪽)
- **참여**: 사용자, 외부 AI 자문(GPT 요약·방향 제안), Antigravity(Hydrogen)

---

## 1. 외부 AI가 사용자에게 제시한 수정 방향 및 작업 지시 요지 (12/1 14:41, 15:19 KST)

- **원고 대수술 방향**: 26쪽 로그 나열식 구성을 연구 질문 중심의 압축 구조로 재편하고, 서론 기여 명확화·모델 재현성 정리·근거리 사각지대(`2.18 m`) 제동 여유 및 초음파 병행 보완·투영 민감도 추가를 우선 과제로 제안.
- **실차 보강 판단**: 추가 주행이 가능할 경우 정지 GT(바닥 밀착 박스 + 줄자·축-렌즈 오프셋) 측정으로 거리 정확도(`MAE/RMSE/Std`)와 메트릭 단안 깊이 모델 비교를 동시에 해결하는 구성을 추천.
- **Antigravity 선행 지시 2건** (`7e5ef61` 동결 유지 상태):
  1. `[3.1 + 3.2]` `generate_luts.py` 기반 카메라 높이($\Delta h$)·피치($\Delta\gamma$) 민감도, 중앙 vs 외곽/분리근사 vs 3D 광선 교차 오차, `omo_r1.yaml` 기준 공칭 기구학 제동거리 + 필터 지연 이동량 vs 유효 대역 여유 산출.
  2. `[2.3]` `Depth Anything V2 Metric Indoor Small` 및 `Metric3D v2` 오프라인 로드·추론 및 평가 스크립트 가능 여부 점검.

---

## 2. Antigravity 연구실 PC 사실 확인 결과

1. **모델 재현성 및 OpenVINO 메타데이터 불일치 (`best.pt` ↔ `metadata.yaml`)**
   - `/home/cgv` 전체(`ros2_ws`, `jint-review-dec01`, `bs_ws`, `backups`, `data`, `ICCAS-IJCAS-2026`)에서 `train3` 원본 학습 이미지·라벨·원본 `data.yaml`(split 장수)은 발견되지 않음.
   - `experiments/logs/pc_extracted/yolo11n_seg_checkpoint_meta.json` 확인 결과 `best.pt`(`2024-10-24`, Ultralytics `8.3.4`, `name="train3"`, `imgsz=320`, `epochs=100`, mask `P=0.80468, R=0.76136, mAP50=0.80222, mAP50-95=0.56231`) 자체에 이미 `names: {0: "person", 1: "floor"}`가 저장돼 있었으며, `src/freespace_detection/scripts/export_openvino.py`가 `imgsz=(256, 320)`, `half=True`로 변환하며 `best_openvino_model/metadata.yaml`에 이를 그대로 복사함.
   - 실제 추론 시 바닥 마스크가 `cls=0`에서 예측(`cls=1` 미검출)되므로 배포 코드(`floor_detector.py`)는 `floor_class_id=0`을 사용.
2. **하드웨어/파라미터 확인**
   - `/home/cgv/ros2_ws/src/omo_r1_navigation2/param/omo_r1.yaml`: `max_vel_x = 0.30 m/s`, `decel_lim_x = -0.20 m/s^2`, `obstacle_max_range = 5.0 m`, `raytrace_max_range = 6.0 m`, `raytrace_min_range = 2.18 m`.
   - `omo_r1_description/urdf/omo_r1.urdf` 및 `omo_r1_bringup` 노드에는 현재 물리 초음파/음파 센서 드라이버·토픽이 탑재돼 있지 않음.
   - Python 환경: `ultralytics`, `openvino`, `timm`, `transformers (5.18.0)`, `torch (2.11.0+cpu)`, `torchvision`, `cv2`, `scipy` 설치 확인; `onnxruntime`, `mmcv`, `mmengine`, `xformers` 미설치.

---

## 3. Antigravity 선행 분석 산출 수치 (코드 검증, 실차 미포함)

- **실행 스크래치 스크립트**: `/home/cgv/.gemini/antigravity-cli/brain/a58669b4-ab6e-4fb3-805b-1c6396da0967/scratch/compute_lut_and_braking.py`
- **기준 LUT (`src/freespace_detection/scripts/generate_luts.py`)**: `320×256`, `h_0 = 1.05 m`, `gamma_0 = 2.0 deg`, `(fx, fy, cx, cy) = (258.5994, 273.6966, 159.4597, 134.6184)`.
- **자세 오차 민감도 요약** (실제 장착 `h_0+dh, gamma_0+dg` 관측 시 명목 LUT 추정 오차 `e_X = X_hat - X_true`):
  - `dh = ±5 cm`: 전 거리(`2.5–5.0 m`)에서 일정 비율 오차 (`dh=-5 cm` → `+5.00%`, `5 m`에서 `+0.250 m`; `dh=+5 cm` → `-4.55%`, `5 m`에서 `-0.227 m`; 최하단 `X_min` 이동 `±0.104 m`).
  - `dgamma = ±1.0°`: 원거리에서 비선형 확대 (`dgamma=+1.0°` → `2.5 m`에서 `+0.128 m (+5.10%)`, `4.0 m`에서 `+0.305 m (+7.61%)`, `5.0 m`에서 `+0.473 m (+9.47%)`; `dgamma=-1.0°` → `5.0 m`에서 `-0.401 m (-8.01%)`). `dgamma=+2.0°` 시 `5.0 m`에서 `+1.041 m (+20.83%)`.
- **중앙 vs 외곽 / 분리 근사(Eq. 2) vs 결합 3D 광선 (`22,330` 픽셀, `r in [2.18, 5.00] m`, `v>=120`)**:
  - `|r_sep - r_joint|`: 중앙값 `0.00298 m`, p95 `0.01033 m`, 최대 `0.01151 m`.
  - `|bearing_joint - bearing_sep|`: 중앙값 `0.1723 deg`, p95 `0.3445 deg`, 최대 `0.4134 deg`.
  - 최하단(`v=255`) 방사 한계: 중앙(`0.0°`) `2.178 m` (`2.1777 m`), `±15.0°` `2.255 m`, `±31.5°` `2.554 m` (최외곽 열 `u=0/319`는 `2.558–2.559 m`).
- **공칭 기구학 제동 + 지연 이동량** (`v_max = 0.30 m/s`, `|a_decel| = 0.20 m/s^2` 가정 시 등감속 정지거리 `d_brake = 0.225 m`, `t_brake = 1.50 s`, 차체 전단 오프셋/실차 제동 미포함):
  - `100 ms` 중앙 지연: 총 `0.255 m` / `136 ms`: `0.266 m` / `368 ms` (p95): `0.335 m` / `468 ms` (`Fig. 9(a)` 5m 진입): `0.365 m`.
  - `5.00 m` 상한 대비 중심선 대역(`2.82 m` 폭) 잔여 폭은 `2.455–2.565 m` (`87.0–91.0%`), 외곽(`±31.5°`, `2.44 m` 폭) 잔여 폭은 `2.075–2.185 m` (`85.0–89.5%`).
- **메트릭 단안 깊이 베이스라인 실행 점검 (`Intel(R) Core(TM) Ultra 7 155H`, `torch` 4스레드 / interop 1)**:
  - `depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf` (`24.79M` params, `99.2 MB`): 로컬 캐싱 후 `local_files_only=True` 오프라인 재로드 및 `480×640 → (1, 3, 518, 686)` 더미 추론 통과 (`[488.8, 473.7, 473.5] ms`).
  - `Metric3D v2` (`YvanYin/Metric3D`): `hubconf.py`가 `mmcv` 또는 `mmengine`을 요구하며 둘 다 미설치(`False`), 캐시 부재로 현재 환경에서 즉시 실행 불가.
