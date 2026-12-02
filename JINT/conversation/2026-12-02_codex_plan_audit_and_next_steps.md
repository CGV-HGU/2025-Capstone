# 2026-12-02 · Codex 수정·실험 계획 점검 및 착수 전 정리

- **참조 커밋**: `408fcf1` (`paper/jint-2026-12`, 직전 원고 커밋은 `7e5ef61`)
- **검토 대상 문서**:
  - [2026-12-02_revision_plan.md](../planning/2026-12-02_revision_plan.md)
  - [2026-12-02_professor_feedback.md](../planning/submission/2026-12-02_professor_feedback.md)
  - [2026-12-01_handoff.md](../planning/submission/2026-12-01_handoff.md)
  - [static_log.csv](../planning/field/screening_ab/static_log.csv)
- **역할 합의**: 이후 수정·실험 실행은 Antigravity가 수행하고, 완료 후 **최종 독립 검토는 Codex**가 담당하며, 논의·검증 내역은 본 `JINT/conversation/` 폴더에 기록한다.

---

## 1. Codex 플래닝에서 확정된 작업 범위 (할 일 목록)

### Phase A · 현장 데이터 없이 즉시 진행 (`12/2–3` 목표)

1. **교수님 직접 요청 4건 본문 개편 (`main.tex` 등)**
   - **차별성 명확화**: 서론 끝에 ICCAS가 이미 보인 범위를 1문장으로 분리하고, 이번 논문에서 새로 답한 질문 2–3개(동일 입력 필터 응답 시점 차이, 코스트맵 연계, 통과 vs Nav2 완료 괴리)를 본문 표·그림에 직접 연결. 선행 가상 스캔 연구 대비 실제 평가 항목 명시.
   - **모델 재현성**: `best.pt` 체크포인트 → `yolo11n_seg_train_results.csv` (epoch 100 검증 지표 `P=0.805, R=0.761, mAP50=0.802, mAP50-95=0.562`를 학습 검증 지표로 명시) → `export_openvino.py` → `metadata.yaml`(`0: person, 1: floor` 원인과 `floor_class_id=0` 재생 근거) 추적 체인을 3.1절 및 `ESM_2`에서 연결하고, 미복원 항목(원 데이터 export 분할·라벨 정의)은 한계로 명시.
   - **구조·가독성 개선 + `4.1절` 통합**: 초록과 5장을 거리·비교·필터·실차 주행/포렌식 중심으로 재구성. `4.1절`에 세션 총괄표 1개를 신설해 `57회` vs `60개 bag` 중복(11/27 5열람실 17회 겹침)과 3분모(`통과 / Nav2 완료 / 물리 도착`), 60개 bag·구름다리 접촉 2건 분석 창을 먼저 정의. 반복 타임라인/상세 시계열은 `ESM_1`, 세부 수치·코드는 `ESM_2`로 이관.
   - **근거리 사각지대 방어 + `3.2절` 투영 민감도**:
     - `2.18 m` 렌즈 기준 지면 가시 하한과 `5.00 m` Nav2 마킹 상한의 차이(`2.82 m`)를 차체 전단 제동 여유로 단순 환산하지 않도록 구분(최초 유효 관측 시 차체 전단 거리, 반응·제어 지연, 실차 감속 미측정 한계 및 DWB 설정값 `max_vel_x=0.30, decel_lim_x=-0.20 -> 0.225 m` 가정 명시).
     - 이미 코스트맵에 마킹된 장애물과 사각지대(`2.18 m` 이내)에서 새로 나타나는 장애물을 구분하고, 후자 보완용 안전망으로 미검증 저가 초음파 병용을 논의로 제시(단안 정체성을 해치지 않도록 "보조 safety fallback" 프레이밍 유지).
     - **3.2절 투영 민감도**: 공칭 LUT(`h=1.05 m`, `tilt=2.0°`) 고정 상태에서 장착 높이($\Delta h$, 예: `±5 cm`)·피치($\Delta\gamma$, 예: `±1°`) 변동 시 동일 바닥 표적(`2.5, 3, 4 m` 정면 및 `3 m ±20°`)의 추정 오차(`추정−기준`) 표/코드 추가, 피치 변경 시 근거리 하한과 `5 m` 투영 행의 스캔 밴드 잔존 여부 점검(`하향 피치 증가 시 반드시 5 m 손실`이라는 단정 회피).
2. **정지 거리 비교 분석 코드 사전 점검 (`12/2–3`, 새 실험 결과에 미포함)**
   - 기존 보관 bag 1건으로 ① RGB–`/scan` 취득 시각 매칭, ② 좌우 방위 부호(ROS 좌 `+` / 우 `-` vs 이미지 열 순서), ③ `Depth Anything V2 Metric Indoor Small`의 출력 깊이 정의(광축 깊이 `Z` vs 수평 반경 `r`) 및 카메라 내부파라미터·피치 회전 변환, ④ `bench_jint_cpu.py` 동일 CPU/스레드 유효값 로깅 점검.

### Phase B · 정지 거리 비교 1세션 (`12/4–7` 중 가용 시 1회, `1–2시간`)

- **기록 시트**: [static_log.csv](../planning/field/screening_ab/static_log.csv) — **5조건 × 3회 독립 재배치 = 15행**
  - 조건: 정면 `0°` (`2.50, 3.00, 4.00 m`) + 좌우 `±20°` (`-20°` 우측 `3.00 m`, `+20°` 좌측 `3.00 m`).
  - 표적: 바퀴로 뜨지 않는 **바닥 밀착 무광 불투명 박스/평판**.
  - 현장 측정: 매 배치마다 표적을 치웠다가 다시 놓고 **렌즈 직하 바닥점 기준 수평 반경(`tape_radial_m`)** 실측(방위선과 표적 앞면 하단 직교), 동일 장착 상태에서 **차축 중앙–렌즈 직하점 전후·좌우 오프셋 및 렌즈 높이** 1회 별도 기록.
  - 녹화/분석 창: 각 배치 `10 s` 이상 녹화(첫 bag 종료 후 토픽·시각·목표 빈 즉시 점검), 분석 창은 사람 이탈 후 **`2–7 s` (`[2, 7)`)** 고정.
  - 목표 전송/Nav2 주행/스크리닝 A·B는 본 정지 세션에 불필요.

### Phase C · 마감·빌드·최종 검토 (`12/8–11`)

- **실측 확보 시 / 미확보 시 분기**: 확보 시 15행 기준 부호 있는 평균/MAE/RMSE/표준편차/배치 IQR·유효율 및 NUC 동일 조건 CPU 지연표 반영 + `ESM_2` 재현 검증; 미확보 시 기존 근거(`340/340` 강대상 정밀도 + 접근 순서/CPU 시간) 범위로 문장 엄격 고정 및 미측정 항목 회신 요약 명시.
- **빌드**: 저장소 루트에서 `bash JINT/manuscript/build_manuscript.sh` 실행 → `V-lidar초안_1.pdf` 자동 아카이브 후 `V-lidar초안_2.pdf`(다음 번호) 생성. Git 푸시는 주저자가 직접 수행.
- **최종 검토**: Codex가 `JINT/planning/2026-12-02_revision_plan.md` Section 4 체크리스트 및 본 `conversation/` 기록을 대조해 최종 승인.

---

## 2. Antigravity 교차 점검 메모 (착수 전 기술 확인 5가지)

1. **`static_range_results.py` 재사용 불가 주의**: [static_range_results.py](../analysis/static_range_results.py#L19-L87)는 11/30 `hall_range_01..04` ID·헤더·`[2, 12] s` 창에 고정돼 있으므로 수정하지 말고, 15행(`static_1_1..static_5_3`, `[2, 7) s`) 전용 평가 스크립트를 별도로 작성해야 기존 `ESM_2` 재현이 깨지지 않습니다.
2. **좌표 변환 일치 (`Z` vs 수평 반경 `r`)**: `Depth Anything V2 Metric Indoor Small`의 출력 깊이 $Z_c$(광축 기준 깊이 여부 dry-run 확인 필요)에서 카메라 내부 파라미터 $(f_x, f_y, c_x, c_y)$와 하향 피치 $\gamma$ 회전을 거쳐 수평면 투영 좌표 $(X_g, Y_g)$ 및 **수평 방사 반경 $r = \sqrt{X_g^2 + Y_g^2}$** 로 변환해야 V-LiDAR(`distance_lut_2d`) 및 `tape_radial_m`과 동일 물리량이 됩니다. (대각 $\pm 20^\circ$에서 raw $Z_c$를 그대로 쓰면 약 $1/\cos 20^\circ \approx 6.4\%$ 계통 편향 발생)
3. **NUC CPU 스레드 실효값 주의**: [pytorch_comparison_environment.json](../analysis/evidence/pytorch_comparison_environment.json#L6-L8)에 기록된 실효값은 `pytorch_cpu_threads=4`, `pytorch_interop_threads=1`, `opencv_cpu_threads=1`입니다. 새 비교 스크립트 역시 모델 로딩 후 실효 스레드 수를 JSON으로 저장해야 공정 비교가 유지됩니다.
4. **3.2절 민감도 부호·기준**: 12월 1일 스크래치 계산(`compute_lut_and_braking.py`)의 오차 정의(`e_X = X_hat - X_true`, 실제 장착이 `h0+dh, gamma0+dg`일 때 명목 LUT의 추정 오차)가 Codex 계획의 `추정−기준` 정의와 일치합니다. 다만 피치 변화 시 `2.18 m` 하한 이동 및 `5 m` 표적이 `y >= 120` 스캔 밴드 안에 남는지의 픽셀 행 검증까지 추가해 코드·CSV를 `ESM_2`에 넣어야 합니다.
5. **`Depth Anything V2 Metric Indoor Small` 캐시 상태**: 어제(`12/1`) 로컬 캐시 저장 및 `local_files_only=True` 오프라인 추론(더미 `480×640` 3회 `[488.8, 473.7, 473.5] ms`)을 확인했습니다. 정지 비교 전 기존 bag 실영상 1건으로 단위·깊이 정의·ROI 규칙을 사전 검증하면 됩니다.
