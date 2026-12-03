# JINT Baseline 모델 선정 및 비교 방법론 점검·개선 계획 · 2026-12-02

- **작성일**: 2026-12-02
- **기준 브랜치 / 원고**: `paper/jint-2026-12` (`cb4d9a4`), [`V-lidar초안_4.pdf`](../V-lidar초안_4.pdf)
- **관련 문서**:
  - [교수님 피드백 원문 대조](submission/2026-12-02_professor_feedback.md) (특히 2.2 거리 추정 정확도, 2.3 기존 방법과의 비교 실험 강화)
  - [12월 수정 계획](2026-12-02_revision_plan.md) (Phase B 정지 15배치 계획)
  - [정지 15배치 기록표](field/screening_ab/static_log.csv)
- **관련 코드**:
  - [`JINT/analysis/bench_jint_cpu.py`](../analysis/bench_jint_cpu.py)
  - [`JINT/analysis/replay_box_approach.py`](../analysis/replay_box_approach.py)
  - [`JINT/analysis/eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py)
  - [`scripts/baseline_depth_scan_node.py`](../../scripts/baseline_depth_scan_node.py)

---

## 1. 현재 Baseline 비교 현황 진단

현재 `V-lidar초안_4.pdf`에 반영된 Baseline 비교는 다음 두 가지에 한정되어 있습니다:

1. **오프라인 CPU 연산 시간 (`Table 4`, 198프레임)**:
   - `V-LiDAR (OpenVINO FP16, 256×320)`: `13.49 ms` (p95 `16.80 ms`)
   - `V-LiDAR (PyTorch, 256×320)`: `20.18 ms` (p95 `22.74 ms`)
   - `MiDaS v2.1 Small (PyTorch, 192×256)`: `37.32 ms` (p95 `43.92 ms`)
   - `Depth Anything V2 Small (PyTorch, 518×686)`: `561.39 ms` (p95 `593.84 ms`)
2. **박스 접근 순서 일치도 (`Fig. 4`, 27장)**:
   - 상대 깊이(disparity)와 박스 겉보기 폭(px)의 단조 증가 순위 일치율(`V-LiDAR 35/35, 118/118`, `DA-V2 35/35, 118/118`, `MiDaS 33/35, 114/118`).

즉, **미터(m) 단위 절대 거리 정확도(MAE/RMSE) 비교 표**와 **동일 환경 폐루프 실차 주행 비교 결과**는 아직 본문에 0건이며, 기존 모델 선정 및 코드 구현에서도 아래와 같은 구조적 문제점이 확인됩니다.

---

## 2. 제기된 핵심 문제점

### 2.1. Baseline 모델 선정의 문제 3가지

| 문제 | 현재 상태 | 심사 시 공격 포인트 |
| :--- | :--- | :--- |
| **① 상대 깊이(Relative Depth) 모델 편중** | 본문 비교군인 `MiDaS v2.1 Small`과 `Depth Anything V2 Small`은 모두 스케일이 없는 상대 깊이(disparity) 모델임. | 스케일 보정 없이 미터(m) 거리를 낼 수 없는 모델만 골라놓고 순위 비교로 우회했다는 지적. |
| **② 추론 백엔드 및 입력 해상도 불공정성** | V-LiDAR만 `OpenVINO FP16`으로 최적화해 `13.49 ms`를 강조했고, 비교 모델은 순정 `PyTorch CPU`만 측정함. `DA-V2`는 기본 해상도(`518×686`, 픽셀 수 4.3배)를 그대로 사용. | "MiDaS나 DA-V2도 OpenVINO/ONNX로 변환하거나 저해상도로 돌리면 빠르지 않은가?"라는 공정성 비판 (`main.tex` L444에서도 자체 언급). |
| **③ Phase B의 단일 느린 모델 편향** | Phase B 계획에 `Depth Anything V2 Metric Indoor Small`을 추가했으나, 해당 모델 역시 `518×686` ViT로 CPU에서 ~`480–560 ms`(~2 Hz) 소요. | 경량/실시간 MDE 계열을 함께 두지 않으면 "일부러 느린 모델 1개만 비교했다"는 인상 유발. |

*(※ 물리 2D LiDAR / RGB-D Baseline은 현재 OMO-R1 장착 장비 부재로 제외된 상태이며, 이 경우 "물리 LiDAR 대체"가 아니라 "단안 RGB 기반 2D 가상 스캔 생성 방법 간 비교 및 특성 분석"으로 주장 범위를 유지해야 함.)*

### 2.2. 비교 방법론 및 분석 코드의 문제 4가지

1. **접근 순위(`Ordinal Rank`) 비교의 변별력 부족 (`replay_box_approach.py`)**:
   - 27장 중 `V-LiDAR`와 `DA-V2`가 둘 다 100%(`35/35, 118/118`) 일치하여 정확도 우열이나 오차 특성을 구분할 수 없음.
2. **`eval_static_gt_baselines.py`의 V-LiDAR 의존 ROI(순환성) 결함 및 미완성**:
   - [`eval_static_gt_baselines.py` L184–196](../analysis/eval_static_gt_baselines.py#L184-L196)에서 `DA-V2 Metric`의 깊이 판독 픽셀 행(`v_probe`)을 **V-LiDAR가 검출한 바닥 경계 행(`detected_boundary_rows`)에서 차용**하고 있음.
   - V-LiDAR 오검출이 DA-V2 판독 위치를 오염시키며, 실제 배포 시 MDE는 V-LiDAR 마스크를 참조할 수 없으므로 독립 비교 원칙에 위배됨.
   - 또한 15배치 전체를 집계하는 `evaluate_static_sheet()`([L235–246](../analysis/eval_static_gt_baselines.py#L235-L246))는 현재 `placeholder`(미구현) 상태임.
3. **End-to-End `LaserScan` 변환 비용 누락 (`bench_jint_cpu.py`, `Table 4`)**:
   - 현재 CPU 지연 측정은 순수 추론 래퍼 기준이며, MDE가 실제 Nav2에 입력되기 위해 필요한 **Dense Depth → 2D `LaserScan`(141ch) 투영·슬라이싱 후처리 시간** 및 동일 백엔드(OpenVINO vs OpenVINO) 비교가 분리되어 있지 않음.
4. **폐루프 실차 주행 비교 부재 및 기존 MDE 노드의 정규화 결함 (`baseline_depth_scan_node.py`)**:
   - 현재 [`scripts/baseline_depth_scan_node.py`](../../scripts/baseline_depth_scan_node.py)는 매 프레임 min-max 정규화로 `0.5–5.5 m`에 강제 매핑하므로, 그대로 실차 주행에 투입하면 배경 변화에 따라 거리가 요동쳐 공정한 Baseline이 될 수 없음.

---

## 3. 현실적·학술적 개선 및 해결 방안 (12/11 투고 목표 기준)

### 3.1. 모델 선정 개선 — 역할이 구분된 3종 단안 비교군 구성

추가 센서 장비 없이 소프트웨어만으로 가장 공정한 3축 비교군을 구성합니다:

| 역할 | 비교 모델 | 측정 백엔드 (동일 CPU, 4 threads) | 거리 산출 방식 |
| :--- | :--- | :--- | :--- |
| **① 제안 기법** | **V-LiDAR (`YOLO11n-seg + 2D LUT`)** | PyTorch CPU + **OpenVINO FP16** | 배포 2D LUT 수평 반경 $r$ (m) |
| **② Zero-shot Metric MDE (정확도 기준선)** | **Depth Anything V2 Metric Indoor Small** | PyTorch CPU *(+ 가능 시 OpenVINO/ONNX)* | 출력 광축 깊이 $Z_c$ → 카메라 내참수·피치 $\gamma$ 회전 → 수평 반경 $r$ (m) |
| **③ 경량 실시간 MDE (속도 기준선)** | **MiDaS v2.1 Small** | PyTorch CPU + **OpenVINO FP16** | 평가 15배치와 분리된 **별도 보정 장면(2장)으로 1회 고정 affine 보정** 후 동일 변환으로 수평 반경 $r$ (m) 산출 |

- **공정성 핵심**: `V-LiDAR`와 `MiDaS v2.1 Small`을 **같은 OpenVINO FP16 백엔드**와 **같은 PyTorch CPU 백엔드** 양쪽에서 나란히 측정함으로써 "V-LiDAR만 OpenVINO 최적화를 적용했다"는 비판을 원천 차단합니다.
- *(선택)* 연구실에 물리 2D LiDAR 또는 RGB-D(RealSense 등)를 일시 대여할 수 있다면 4번째 축으로 정지 15배치에 동시 탑재합니다.

### 3.2. 비교 방법론 개선 — 완전 독립 판독 & 2계층 평가

1. **사전 고정 독립 ROI (Circularity 제거)**:
   - `eval_static_gt_baselines.py`에서 V-LiDAR의 `detected_boundary_rows`를 MDE에 넘기는 로직을 완전히 삭제합니다.
   - 예측 출력을 보기 전에 15개 정지 배치 각각의 RGB에서 **바닥에 밀착된 표적 앞면 하단 중앙 영역을 독립 ROI(`u_min, u_max, v_min, v_max`)로 사전 지정**하여 `static_log.csv`(또는 보조 JSON)에 고정 기록합니다.
2. **동일 물리량 좌표 통일 ($Z_c \to r$)**:
   - 모든 모델의 출력과 줄자 실측(`tape_radial_m`)을 **카메라 렌즈 직하 바닥점 기준 수평 방사 반경 $r = \sqrt{X_g^2 + Y_g^2}$ (m)**으로 통일합니다 (`camera_z_to_horizontal_radial()` 검증 완료).
3. **2계층 정량 지표 동시 보고 (15배치 = 5조건 × 3회 독립 재배치)**:
   - **정확도(Accuracy — 독립 재배치 3회 단위)**: 조건별 Bias(부호 있는 평균 오차), MAE, RMSE, 재배치 간 표준편차(SD), 유효 출력률(`0.1–10 m` 공통 범위).
   - **정밀도(Precision — 단일 배치 `[2, 7) s` 창 내부)**: 배치 내 시간적 IQR.
   - **End-to-End CPU 지연(Latency)**: 동일 NUC(Core Ultra 7 155H, PyTorch 4 threads, interop 1, OpenCV 실효 스레드 로깅)에서 ① 순수 추론 시간과 ② **RGB → 141ch `LaserScan` 생성까지 포함한 End-to-End 처리 시간**을 각각 분리 보고.
4. **빈 반사 바닥 1클립(10초) 오탐률(False Positive Rate) 동시 평가 (`IEEE R1 #2` + `교수님 피드백 2.4` 대응)**:
   - 정지 15배치 현장에서 박스를 놓기 전(장애물 0개, 햇빛/조명이 비치는 빈 복도 바닥 상태)에 **10초 정지 bag 1건(`empty_floor_glare`)**을 추가 녹화합니다.
   - 이 클립의 `[2, 7) s` 구간에서 **V-LiDAR(필터 OFF vs 필터 ON) vs DA-V2 Metric vs 고정 보정 MiDaS**의 **`≤ 5.0 m` 구간 오탐률(False Positive Rate, %)**을 비교하여, 필터링의 오탐 억제 효과와 반사광 환경에서의 Baseline 비교 근거를 동시에 확보합니다.

### 3.3. 폐루프 실차 주행 비교에 대한 분기 옵션

| 옵션 | 실행 내용 | 현장 소요 | 기대 효과 및 서술 전략 |
| :--- | :--- | :---: | :--- |
| **Option A (권장 풀코스)** | **정지 15배치 (+ 빈 반사 바닥 1클립)** + **동일 복도 폐루프 짝 비교 5쌍(총 10회)**<br>• `baseline_depth_scan_node.py`를 **고정 보정 MiDaS** 또는 **DA-V2 Metric**으로 개조해 동일 경로·장애물·종점 줄자 실측으로 V-LiDAR와 5쌍 교대 주행 | 정지 40분 +<br>주행 1.5시간 | 피드백 **2.2(정확도) + 2.3(동일 환경 실차 비교) + 2.5(실측 종점)** 3개 항목을 동시에 완벽 해결. |
| **Option B (최소 현실안)** | **정지 15배치 (+ 빈 반사 바닥 1클립, 3종 모델 정확도·오탐률 + 동일 백엔드 End-to-End CPU 지연)**만 완결 | 정지 40분 | 피드백 2.3의 최소 조건(*"실차 비교가 어렵다면 최소한 동일 장애물 환경에서 거리 추정 정확도와 연산량 비교"*) 충족 + `DA-V2 Metric (~500 ms, 2 Hz)` 지연이 `0.3 m/s` 이동 로봇 Nav2 제어에 미치는 영향을 제동·반응 거리 수식으로 Discussion에 정량 논의. |

### 3.4. 원고 Discussion 보강 (실험 0분, `IEEE R2 #2` 대응)

- **소프트웨어·학습·보정 총비용(TCO) 균형 서술**: Discussion에 *"물리 2D LiDAR는 초기 하드웨어 비용은 높지만 플러그앤플레이인 반면, V-LiDAR는 하드웨어 BOM을 줄이는 대신 바닥 분할 데이터 수집·학습 및 카메라 장착/내참수 캘리브레이션 유지 비용이 수반된다"*는 2문장 분량의 공정한 트레이드오프 논의를 추가합니다.

---

## 4. 구현 및 검증 체크리스트 (코드·원고 작업 항목)

- [x] **`JINT/analysis/eval_static_gt_baselines.py` 개편 (2026-12-03 구현·단위검증 완료)**:
  - [x] `dry_run_bag()` 및 평가 루프에서 V-LiDAR `detected_boundary_rows` 차용 제거 → 사전 고정 독립 ROI(`--roi-json` / CSV `roi_u_min..v_max` / `--roi` / `--row-lut` / 공칭 기하 fallback) 입력 구조로 변경 (`--generate-roi-template` 지원)
  - [x] `MiDaS v2.1 Small` (PyTorch + OpenVINO FP16) 및 별도 보정 장면 기반 고정 affine 스케일 평가·추정 경로(`--fit-midas-calib`, `--midas-calib-json`, `--export-midas-openvino`) 추가
  - [x] End-to-End `141ch LaserScan` 변환 후처리(`DepthToLaserScanProjector`) 및 순수 추론(`infer_only_ms`) vs End-to-End(`end_to_end_141ch_ms`) 분리 계측 로직 추가
  - [x] `evaluate_static_sheet()` 본체 구현: `static_log.csv` 15행 전체에 대해 프레임별 CSV, 배치별 중앙값·오차·IQR·유효율 CSV, 조건별(3회 독립 재배치) 및 전체 Bias/MAE/RMSE/SD 요약 CSV, CPU 지연 CSV/JSON, Booktabs LaTeX 표(`static_gt_tables.tex`) 자동 생성
  - [x] `empty_floor_glare` 10초 클립 입력(`--empty-floor-bag`) 시 **V-LiDAR(raw / deployed filtered / pre-filter screened) vs DA-V2 Metric vs MiDaS**의 `≤ 5.0 m`·`≤ 4.0 m` 프레임/채널 오탐률(%) 산출 옵션 추가
- [ ] **OpenVINO 변환 공정 비교 실행 (`MiDaS v2.1 Small`, NUC 현장/PC 실행 대기)**:
  - [ ] 로봇 PC(NUC)에서 `eval_static_gt_baselines.py --export-midas-openvino`로 `MiDaS v2.1 Small`을 OpenVINO IR(FP16)로 변환해 동일 CPU(`4 threads`)에서 `V-LiDAR OpenVINO`와 1:1 속도 비교 실행
- [ ] **Discussion 보강 (`JINT/manuscript/main.tex`)**:
  - [ ] 물리 2D LiDAR 대비 데이터·학습·보정 소프트웨어 복잡도(TCO) 트레이드오프 2문장 추가 (`IEEE R2 #2`)
- [ ] *(Option A 선택 시)* **`scripts/baseline_depth_scan_node.py` 정비**:
  - [ ] 프레임별 min-max 정규화(`0.5–5.5 m`) 제거 → 고정 보정 MiDaS 또는 `DA-V2 Metric Indoor Small` + 정확한 핀홀/피치 역투영 141ch `/scan` 발행으로 교체
  - [ ] 정지 장면에서 좌우 부호·거리·타임스탬프 보존 검증 후 5쌍 교대 주행 실시

---

## 5. `eval_static_gt_baselines.py` 구현 상세 및 실행 가이드 (2026-12-03 반영)

### 5.1. 핵심 구현 구조 ([`JINT/analysis/eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py))

| 구성 요소 | 구현 내용 | 비고 |
| :--- | :--- | :--- |
| **독립 ROI 해소 (`resolve_target_roi`)** | 우선순위: ① `--roi-json` (`scene_id`별 박스/점) → ② CSV `roi_u_min..v_max` → ③ `--roi` / `--row-lut` → ④ `(nominal_radial_m, bearing_deg)` 공칭 핀홀 투영 fallback. `roi_source`를 모든 결과 CSV에 기록. | V-LiDAR 마스크 및 `tape_radial_m` 참조 완전 제거 (`--generate-roi-template`로 15배치 ROI 초안 생성 가능). |
| **3축 모델 래퍼 + 백엔드 매칭** | `VLiDARBenchWrapper` (OpenVINO FP16 / PyTorch), `MetricDepthAnythingV2Wrapper` (PyTorch / 선택적 `--da-openvino-dir`), `MiDaSBaselineWrapper` (PyTorch / `--midas-openvino-dir` OpenVINO FP16). | 모델별 독립 루프 실행, warmup frame 0 제외, `torch`/`cv2` 실효 스레드·패키지 버전을 `static_gt_environment.json`에 기록. |
| **End-to-End 141ch 투영 (`DepthToLaserScanProjector`)** | 광축 깊이 $Z_c$ (m)를 카메라 하향 피치($\gamma=2.0^\circ$)로 회전해 지면 상단 장애물 높이 대역(`0.08–1.20 m`)을 ROS 순서 141채널 `LaserScan`($-35^\circ \sim +35^\circ$, $0.5^\circ$ 간격)으로 벡터 투영. | 모든 모델에서 `infer_only_ms`(순수 추론)와 `end_to_end_141ch_ms`(141ch 스캔 생성 포함)를 분리 측정. |
| **배포 필터 오프라인 복제 (`TemporalScanFilter`)** | `floor_detector.py`의 EMA($\alpha=0.6$) + 2프레임 확인/해제 필터 및 선택적 `0.1–10.0 m` 사전 게이팅(`pre_screen_range`) 구현. | Phase B 정지 평가 및 `empty_floor_glare`에서 `raw` / `filtered` / `screened` 3종 동시 비교. |
| **고정 MiDaS 보정 (`fit_midas_calibration_from_spec`)** | 평가 15배치와 분리된 별도 보정 장면(2장 이상)에서 $1/Z_c = s \cdot \text{disp} + t$ OLS 적합 후 `midas_fixed_calibration.json` 저장. | 15배치 평가 시 스케일 재적합 금지(고정 JSON만 로드). |
| **15배치 통계·LaTeX 자동 생성** | `summarize_placements()` → `summarize_conditions()`(독립 단위 = 배치, 조건별 3회·전체 15회 Bias/MAE/RMSE/SD/IQR/유효율) → `render_latex_tables()`. | 산출물 6종: `static_gt_frame_records.csv`, `static_gt_placement_summary.csv`, `static_gt_condition_summary.csv`, `static_gt_latency_summary.csv`, `static_gt_environment.json`, `static_gt_tables.tex` (+ 빈 바닥 실행 시 `empty_floor_fpr_summary.csv`). |

### 5.2. 로봇 PC(NUC) 실행 명령 순서

1. **(사전 1회) MiDaS v2.1 Small OpenVINO FP16 변환**:
   ```bash
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --export-midas-openvino JINT/analysis/evidence/midas_small_openvino_fp16
   ```
2. **(현장 촬영 직후 · 추론 전) 15배치 독립 ROI 템플릿 생성 및 RGB 육안 확인**:
   ```bash
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --sheet JINT/planning/field/screening_ab/static_log.csv \
     --generate-roi-template JINT/planning/field/screening_ab/static_rois.json
   ```
   *(생성된 `static_rois.json`에서 각 배치 RGB의 표적 앞면 하단 박스를 확인·고정 후 `"verified_by_author": true`로 기록)*
3. **(별도 보정 장면 2건으로 1회) MiDaS 고정 affine 스케일 보정**:
   ```bash
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --fit-midas-calib JINT/planning/field/screening_ab/midas_calib_scenes.json \
     --midas-calib-out JINT/analysis/evidence/midas_fixed_calibration.json
   ```
4. **(15배치 + 빈 반사 바닥 10초 클립 일괄 평가 및 표 생성)**:
   ```bash
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --sheet JINT/planning/field/screening_ab/static_log.csv \
     --bags-root ~/data/bags \
     --roi-json JINT/planning/field/screening_ab/static_rois.json \
     --midas-openvino-dir JINT/analysis/evidence/midas_small_openvino_fp16 \
     --midas-calib-json JINT/analysis/evidence/midas_fixed_calibration.json \
     --empty-floor-bag ~/data/bags/empty_floor_glare \
     --output-dir JINT/analysis/evidence
   ```
5. **(선택 · 단일 bag 사전 점검 / 빈 바닥 단독 실행)**:
   ```bash
   # 단일 bag 드라이런 (독립 ROI 지정)
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --dry-run-bag ~/data/bags/<bag_dir> --bearing-deg 0.0 --roi 308,400,332,424 \
     --midas-openvino-dir JINT/analysis/evidence/midas_small_openvino_fp16

   # 빈 반사 바닥 FPR 단독 실행
   python3 JINT/analysis/eval_static_gt_baselines.py \
     --empty-floor-bag ~/data/bags/empty_floor_glare \
     --midas-calib-json JINT/analysis/evidence/midas_fixed_calibration.json \
     --output-dir JINT/analysis/evidence
   ```

### 5.3. 검증 상태
- **로컬 단위 검증 완료 (2026-12-03, macOS Python 3.9)**:
  - `py_compile` 구문 검사, `--help`, 빈 `static_log.csv` 15행 템플릿 검사 통과
  - 순수 Python 단위 테스트 6종 통과: ① 5조건(`2.5/3.0/4.0 m`, `0°/±20°`) 핀홀·피치 기하 왕복 오차(`≤ 0.0044 m`, `≤ 0.228°`, `main.tex` L139 수치 일치), ② 독립 ROI 우선순위 및 파싱, ③ 고정 affine OLS 정확 복원, ④ 가상 15배치 조건별/전체 Bias·MAE·RMSE·SD·유효율 집계, ⑤ 빈 바닥 프레임/채널 FPR 산출, ⑥ Booktabs LaTeX 3종 표 및 15행 ROI 템플릿 JSON 생성
- **NUC 현장 실행 대기**: ROS 2(`rclpy`), PyTorch, OpenVINO, HuggingFace 로컬 캐시 환경에서의 실데이터 실행 및 `MiDaS` OpenVINO FP16 변환 계측은 로봇 PC에서 수행 예정.
