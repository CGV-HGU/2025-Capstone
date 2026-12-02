# 2026-12-02 · Phase A 완료 보고 (Codex 최종 검토 인계용)

- **작업 브랜치 / 기반 커밋**: `paper/jint-2026-12` (기반 `408fcf1`, 직전 원고 커밋 `7e5ef61`, 로컬 변경 미커밋 / 미푸시 상태)
- **계획 출처**: [2026-12-02_revision_plan.md](../planning/2026-12-02_revision_plan.md), [2026-12-02_professor_feedback.md](../planning/submission/2026-12-02_professor_feedback.md), [2026-12-02_external_ai_strategy_and_antigravity_check.md](2026-12-02_external_ai_strategy_and_antigravity_check.md)

---

## 1. 교수님 직접 요청 및 계획 항목별 반영 위치 (`V-lidar초안_2.pdf`)

| 항목 | 수정 위치 (`V-lidar초안_2.pdf`) | 반영 요약 |
| --- | --- | --- |
| 초록·서론 차별점 (`2.1`) | p. 1 `Abstract`, pp. 2–3 `1 Introduction` | 초록 재작성(1쪽 안에 `Keywords`, `MSC Classification: 68T40, 68T45` 수용). 서론에서 선행 가상 스캔·단안 깊이 연구 및 `ICCAS 2026` 대비 확장 범위를 분리하고, 핵심 기여 3개 번호 목록 명시. |
| 모델 재현성 (`2.6` / `R3`) | pp. 3–5 `3.1 Floor segmentation, provenance, and deployment`, `ESM_2.zip` | `best.pt`(`2024-10-24`, Ultralytics `8.3.4`, `train3`, `names={0:person, 1:floor}`, epoch-100 val 지표 `0.805/0.761/0.802/0.562`) → `export_openvino.py` → `metadata.yaml` 복사 경위 및 `floor_class_id=0` 재생 검증(`1,055/1,057`, `390/423`, `0.0 mm` 중앙 오차) 연결, 원본 2클래스 export/분할 미복원 한계 명시. |
| 지면 투영 민감도 (`3.1`) | pp. 5–6 `3.2`, `Table 1`, `ESM_2.zip` | `audit_projection_sensitivity.py`로 $\Delta h\in\{\pm1,\pm2,\pm5\text{ cm}\}$, $\Delta\gamma\in\{\pm0.5^\circ,\pm1.0^\circ,\pm2.0^\circ\}$ 민감도 산출, `Table 1` 추가(정면 `2.5–5.0 m`, `3.0 m ±20°`, `r_min`, `v_{5m}`), 재조정 피치(`2–12°`)에서 `5.0 m`가 `v>=120` 스캔 밴드에 남음을 계산. |
| 근거리 사각지대·제동 여유·초음파 (`3.2`) | pp. 6–7 `3.3`, p. 15 `6 Discussion`, `ESM_2.zip` | 렌즈 가시 폭(`2.82 m`/`2.44 m`)과 미측정 차체 전단/실차 제동 구분, `omo_r1.yaml` 공칭 DWB 감속(`0.30 m/s`, `-0.20 m/s^2` → `0.225 m`/`1.50 s`) + 필터 지연 이동량(`0.255–0.365 m` 총합) 정량화, `<2.18 m` 돌발 장애물 대비 미검증 저가 초음파 비상 정지 보조(fallback) 서술. |
| 구조 압축·4–5장 정합 (`4`) | pp. 7–9 `4`, `Table 2`, pp. 9–18 `5.1–5.4`, `ESM_1.pdf` (`S10–S11`) | `4.1`에 전체 세션/중복 분모 총괄표(`Table 2`, `57`과 `60`의 11/27 복도 17회 중복 포함) 및 3지표 정의 배치, `4.2`에 60-bag 감사·접촉 2건 포렌식 프로토콜 편입, `5장`을 4개 질문 중심 절(`5.1–5.4`)로 통합, `hall_goal_paths.pdf`·`lectern_field.pdf`를 `ESM_1` `S10–S11`로 이관(26쪽 → **21쪽**). |

---

## 2. 이번 작업에서 산출한 신규 정량 결과

1. **지표 1 · 투영 자세 민감도 (`JINT/analysis/audit_projection_sensitivity.py`, `projection_pose_sensitivity.csv`, `projection_pitch_tradeoff.csv`)**
   - 높이 오차 `dh = ±5 cm`: 전 거리(`2.5–5.0 m`)에서 균일 오차율 (`dh=-5 cm` `+5.00%` / `5.0 m` `+0.250 m`, `dh=+5 cm` `-4.55%` / `5.0 m` `-0.227 m`, `r_min` `2.074`–`2.281 m`).
   - 피치 오차 `dgamma = +1.0° / -1.0°`: `2.5 m` `+0.128 / -0.117 m`에서 `5.0 m` `+0.473 / -0.401 m`까지 비선형 확대(`+2.0°` 시 `5.0 m` `+1.041 m, +20.8%`).
   - 재설계 피치 트레이드오프(`projection_pitch_tradeoff.csv`): 장착·LUT 동시 하향 조정(`2° → 12°`) 시 `r_min`은 `2.1777 → 1.4590 m`로 감소하고 `5.0 m` 투영 행(`v=182.19 → 133.95 px`)은 모두 스캔 밴드(`v>=120`) 안에 유지됨(원거리 픽셀 간격 조대화 및 상단 시야 축소와 교환).
2. **지표 2 · 공칭 DWB 제동·지연 이동량 (`kinematic_braking_margins.csv`)**
   - 가정값(`max_vel_x = 0.30 m/s`, `decel_lim_x = -0.20 m/s^2`): 순수 감속 `0.225 m` (`1.50 s`) + `0 / 100 / 136 / 368 / 468 ms` 지연 이동량 `0.000 / 0.030 / 0.041 / 0.110 / 0.140 m` → 총 공칭 이동거리 `0.225–0.365 m` (중심선 `2.82 m` 대역 중 `2.455–2.595 m`, 외곽 `2.44 m` 대역 중 `2.075–2.215 m` 잔존; 단, 차체 전단 오프셋 및 실차 제동은 미측정).
3. **지표 3 · Phase B 정지 GT 사전 드라이런 점검 (`eval_static_gt_baselines.py`, 논문 표에는 미포함)**
   - 초기 1프레임 단위 모델 교차 실행(interleaved loop)에서는 OpenVINO V-LiDAR가 `18.43 / 18.59 ms`로 상승했으나(`Depth Anything V2`와 CPU 캐시·스레드 경합), `bench_jint_cpu.py`와 동일하게 **모델별 독립 루프(isolated loop)** 로 통일해 재실행한 결과(`vlidar_hall_range_01`, `[2.0, 7.0) s`, `n=42` 전 프레임 + `Depth Anything` `n=9`):
     - **V-LiDAR OpenVINO FP16**: `n=42`, `mean=14.01 ms`, `std=2.07`, `p50=14.30`, `p95=17.14 ms` (`13.15 ms` 직전 단독 루프; `n=99` 벤치 `12.94 ms`, Table 4 `13.49 ms`와 정합)
     - **V-LiDAR PyTorch**: `n=42`, `mean=23.33 ms`, `std=0.92`, `p50=23.16`, `p95=24.88 ms`
     - **`Depth Anything V2 Metric Indoor Small`** (`24.79M`, `480×640`): **동일 `n=42` 전체 프레임 통일 측정** `mean=563.43 ms`, `std=8.57`, `p50=561.05`, `p95=579.36 ms`
   - **GPT §2.4 전수 추출 (`audit_withheld_channel_rgb.py`, 전체 활성 목표 구간·초기 1 s 제외)**:
     - `c_bridge_14` (`171`프레임): 미확정 탈락 `53`건(1프레임 `49`, 2+프레임 `4`; `<=5.0 m` 마킹 대역 `0/53`)
     - `class5_20` (`1,240`프레임): 미확정 탈락 `13`건(1프레임 `12`, 2+프레임 `1`; `<=5.0 m` 마킹 대역 `0/13`)
     - 크롭 모음(`withheld_lost_contact_sheet_c_bridge_14.png`, `withheld_lost_contact_sheet_class5_20.png`) 및 `withheld_lost_episodes_draft.csv` (`human_visual_class` 공란) 생성 완료 — 저자 육안 확정 대기.
   - 부호·트레이드오프 교정: `Sect. 3.2` 및 `Table 1` 캡션에 $\Delta h = h_{\text{actual}} - h_0$, $\Delta\gamma = \gamma_{\text{actual}} - \gamma_0$ 부호 정의를 명시했고, `2° → 12°` 피치 하향 시 `5.0 m` 지점 $|\partial x/\partial v|$ 변화는 `8.82 → 9.08 cm/px`(`~3%`)임을 적시해 주된 트레이드오프가 상단 시야 축소 및 $v=120$ 경계 접근임을 정확히 반영함.
   - 참고: `+20°` bag(`vlidar_hall_range_04`)은 기존 교차 루프에서 `42/42` 매칭, `bin 110 (+20.0°)` ↔ `u=130.67/640` ↔ 수평 반경 투영 `+20.233°`, `2.9331 m == 2.9331 m` 일치 확인 완료.

---

## 3. 미실측 잔여 한계 및 산출물 검증 결과

- **잔여 한계 (`Phase B` 대기 및 `R3–R7`)**:
  - 바닥 밀착 표적 15행(`static_log.csv`) 실측 거리 정확도(`MAE/RMSE/Std`) 및 동일 장면 메트릭 단안 깊이 정확도–연산량 트레이드오프 표(실차 확보 시 `Sect. 5.1/5.2` 편입 예정).
  - 차축–렌즈 물리 오프셋 실측, 실차 비상 제동거리, 초음파 센서 실차 장착·폐루프 검증, 폐루프 A/B 스크리닝 주행 및 실측 종점 도착률.
  - `\pending{R3}`–`\pending{R7}` 공저자/교신저자 확인 사항(원 `train3` split/라벨, `ICCAS` 서지, 이해충돌/데이터 접근 문구).
- **산출물 및 검증 통과 내역**:
  - [V-lidar초안_2.pdf](../V-lidar초안_2.pdf) (21쪽 클린본; Page 1에 Abstract/Keywords/MSC 포함, Hangul 0, `/home/` 0, `Pending:` 0, `??` 0, `Overfull \hbox` 0).
  - [JINT_author_review.pdf](../planning/submission/JINT_author_review.pdf) (22쪽, `R3–R7` 검토 태그 포함).
  - [JINT_draft_source.zip](../manuscript/JINT_draft_source.zip) (18개 파일; `conversation/`·`planning/` 미혼입, 임시 폴더 독립 컴파일 경고/오류 0).
  - [ESM_1.pdf](../analysis/evidence/ESM_1.pdf) (11쪽 `S1–S11`; Hangul 0, `/home/` 0).
  - [ESM_2.zip](../analysis/evidence/ESM_2.zip) (57개 파일; 임시 폴더 `recompute_numeric_supplement.py` 실행 시 10종 `recomputed_*.csv` 생성 및 신규 3종 바이트 일치, 클린 스캔 통과).
  - [V-lidar초안_1.pdf](../이전버전/논문수정내역/V-lidar초안_1.pdf) 아카이브 보존 확인.
