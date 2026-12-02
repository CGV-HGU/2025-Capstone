# 2026-12-02 · 중간 점검 인계 요약 (Codex 독립 검토용)

- **작성 목적**: [`2026-12-02_revision_plan.md`](../planning/2026-12-02_revision_plan.md)의 Section 1–4 계획 대비 현재까지의 구현·검증·산출물 상태를 한 문서로 정리해 **Codex 중간 점검(Section 4 기준)** 에 바로 활용할 수 있게 인계합니다.
- **저장소 / 브랜치 상태**:
  - 경로: `/home/cgv/jint-review-dec01`
  - 브랜치: `paper/jint-2026-12`
  - 원격(`origin/paper/jint-2026-12`): `e482347` (`V-lidar초안_3.pdf` + `ESM_2.zip` + §2.4 감사 반영 완료)
  - 로컬 최신 커밋: `1231b05` (`chore(jint): add rclone Google Drive sync script and post-build hook`, `origin` 대비 1커밋 앞섬, 푸시 전)
- **현재 전략 결정 (A안)**: [`V-lidar초안_3.pdf`](../V-lidar%EC%B4%88%EC%95%88_3.pdf) (`21`쪽) Phase A 완료본을 교수님께 먼저 공유해 ① **Phase B (15행 정지 GT 촬영)** 추가 진행 여부와 ② **`\pending{R3}`–`\pending{R7}`** 저자 확인 항목에 대한 회신을 받은 뒤, `12/11` 투고 일정에 맞춰 최종 마감합니다.

---

## 1. 커밋 이력 (`408fcf1` 계획 확정 이후)

| 커밋 | 상태 | 핵심 내용 |
| --- | --- | --- |
| `408fcf1` | origin 반영 | Codex 수정·실험 계획(`2026-12-02_revision_plan.md`) 확정 및 인계 |
| `a2b83a1` | origin 반영 | **Phase A 완료 (`V-lidar초안_2.pdf`, `21`쪽)**: 교수님 요청 4건 반영, `Table 1` 민감도·공칭 제동여유 계산, `ESM_1.pdf` `S10–S11`·`ESM_2.zip` 갱신, `eval_static_gt_baselines.py` 드라이런, §2.4 1차 추출 |
| `e482347` | origin 반영 | **`V-lidar초안_3.pdf` (`21`쪽) 교정 완료**: `V-lidar초안_2.pdf` 검수 지적 수정 + `c_bridge_14` 표적 교정(`wheeled blue bin`) + §2.4 및 `0.1–5.0 m` 마킹 대역 감사(`main.tex`·`ESM_2.zip`) 통합 |
| `1231b05` | **로컬만 (미푸시)** | Google Drive(`rclone`, remote `msg:`) 연동용 [`sync_drive.sh`](../manuscript/sync_drive.sh) 추가 및 [`build_manuscript.sh`](../manuscript/build_manuscript.sh) 빌드 후 자동 업로드 훅 추가(`JINT_draft_source.zip` 미혼입 검증) |

---

## 2. 플래닝 대비 진행 현황 매트릭스

### A. Phase A · 현장 신규 녹화 없이 즉시 수행 (`완료`)

| 계획 항목 (`2026-12-02_revision_plan.md`) | 완료 여부 | 실제 반영 위치 및 검증 근거 |
| --- | --- | --- |
| **1. 차별성·구조 압축** (ICCAS 분리, 핵심 질문, 26→21쪽) | **완료** | `main.tex` `Abstract`/`Keywords`/`MSC` 1쪽 수용, `Sect. 1` ICCAS 선행 범위 분리 및 기여 3개, `Sect. 4.1` `Table 2` 코호트·중복 분모 총괄표(`57` vs `60`의 `11/27` 17회 중복), `Sect. 5.1–5.4` 질문 중심 재편, `hall_goal_paths`/`lectern_field` → [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf) (`11`쪽, `S10–S11`) 이관. |
| **2. 모델 재현성** (`best.pt`→OpenVINO→`floor_class_id=0`) | **완료** | `Sect. 3.1`에 `best.pt` (`2024-10-24`, Ultralytics `8.3.4`, `train3`, epoch-100 `P=0.805 / R=0.761 / mAP50=0.802 / mAP50-95=0.562`) → `export_openvino.py` → `metadata.yaml` 경로와 `floor_class_id=0` 재생 검증(`1,055/1,057`, `390/423`, `0.0 mm` 중앙 오차) 및 원본 2클래스 분할/export 미복원 한계(`R3`) 명시. |
| **3. `3.2절` 투영 높이/피치 민감도 + `Table 1`** | **완료** | [`audit_projection_sensitivity.py`](../analysis/audit_projection_sensitivity.py) 추가, `Table 1` 신설($\Delta h\in\{\pm1,\pm2,\pm5\text{ cm}\}$, $\Delta\gamma\in\{\pm0.5^\circ,\pm1.0^\circ,\pm2.0^\circ\}$, `r_min`, `v_{5m}`), `2°→12°` 피치 하향 시 `5.0 m` 행이 `v=182.19→133.95 >= 120` 스캔 밴드에 유지되며 `|\partial x/\partial v|` 변화는 `8.82→9.08 cm/px`(~3%)이고 주 트레이드오프는 상단 시야 축소임을 `Sect. 3.2`, `3.3`, `6`에 일관 반영. |
| **4. `3.3절` 근거리 사각지대·DWB 제동·초음파 fallback** | **완료** | `2.18 m` 가시 하한과 `5.00 m` Nav2 마킹 상한(`2.82 m` 차체 외곽 `2.44 m`)을 차체 전단·실차 제동 미측정과 분리. `omo_r1.yaml` 공칭 DWB(`0.30 m/s`, `-0.20 m/s^2` → `0.225 m` / `1.50 s`) + `0–468 ms` 필터 지연(`0.225–0.365 m` 총 이동량) 정량화 및 `<2.18 m` 돌발 장애물용 미검증 초음파 fallback 서술(`Sect. 3.3`, `Sect. 6`). |
| **5. `V-lidar초안_2` 검수 지적 + §2.4 활성 목표 감사** | **완료** | `MDE` 최초 정의(`Sect. 2`), `Table 2` `/scan`/`/odom` 슬래시 통일, `Sect. 5.2` `"pending"` 문구 제거, `Sect. 6` `<2.18 m` 통일, `\usepackage{placeins}` + `\FloatBarrier`로 `Fig. 7–9` 6장 침범 및 21쪽 1줄 낙오 해소. [`audit_withheld_channel_rgb.py`](../analysis/audit_withheld_channel_rgb.py)로 `c_bridge_14`(`171`f)·`class5_20`(`1,240`f) `0.1–10 m`(`53`/`13`건 전원 `>=6.53 m`) 및 `0.1–5.0 m` 마킹 대역(`track_withheld=0`, `>=3f` `0`건, `2f` `13`건: glare `6` / corner `5` / `c_bridge_14` `wheeled blue bin` `2`)을 `Sect. 4.2`, `5.3`, `6`, `ESM_2.zip`에 통합. |

### B. Phase B · 15행 정지 거리 비교 (`사전 준비 완료 / 현장 실측 여부 교수님 결정 대기`)

| 항목 | 상태 | 상세 내용 |
| --- | --- | --- |
| **사전 dry-run 점검** (기존 `vlidar_hall_range_01` `[2,7) s`, `n=42`, 본문 표 미포함) | **완료** | [`eval_static_gt_baselines.py`](../analysis/eval_static_gt_baselines.py)로 RGB–`/scan` 짝짓기·좌표 변환(`r_horiz`)·독립 루프 CPU 계측 검증: V-LiDAR OpenVINO `14.01 ms`, V-LiDAR PyTorch `23.33 ms`, `Depth Anything V2 Metric Indoor Small`(로컬 스냅샷 `8078d68a9c75a972131914f6afd0c1723be0da7f`) `563.43 ms` (`pytorch_comparison_environment.json` 동일 조건). 세부 수치는 [2026-12-02_phase_a_completion_report.md](2026-12-02_phase_a_completion_report.md) 참고. |
| **현장 15행 촬영 (`5조건 × 3회 재배치`)** | **대기 (A안)** | 시트 템플릿 [`static_log.csv`](../planning/field/screening_ab/static_log.csv) (`0°` `2.50/3.00/4.00 m`, `±20°` `3.00 m`, 각 3회) 및 `eval_static_gt_baselines.py --sheet` 검증 훅 준비 완료(`evaluate_static_sheet()`는 실측 유입 전 placeholder). 교수님 회신에 따라 촬영 시 15행 오차(Bias/MAE/RMSE/Std)·CPU 표를 추가하고, 미촬영 시 현 Phase A 범위(`340/340` 강대상 정밀도 + 접근 순서/CPU 속도)로 마감. |

### C. 인프라 · 투고 패키지 자동화 (`완료`)

- **Google Drive 자동 동기화**: `/home/cgv/.local/bin/rclone` (`v1.76.0`) 설치 및 `msg:` remote 인증(`/home/cgv/.config/rclone/rclone.conf`, 저장소 외부 `-rw-------`). [`sync_drive.sh`](../manuscript/sync_drive.sh)에 토큰·비밀정보 미포함(`DRIVE_REMOTE:-msg`, `DRIVE_FOLDER:-JINT_V-LiDAR`) 및 [`build_manuscript.sh`](../manuscript/build_manuscript.sh) 자동 호출(`SYNC_DRIVE=0`으로 비활성화 가능) 구현.
- **현재 Drive(`msg:JINT_V-LiDAR`) 업로드 파일 (5종)**: `V-lidar초안_3.pdf`, `JINT_author_review.pdf`, `marking_band_2plus_contact_sheet.png`, `main.tex`, `diff.txt`.

---

## 3. 현시점 검증된 산출물 수치 요약

- [`V-lidar초안_3.pdf`](../V-lidar%EC%B4%88%EC%95%88_3.pdf): **21쪽** (`V-lidar초안_1.pdf`, `V-lidar초안_2.pdf`는 [`이전버전/논문수정내역/`](../이전버전/논문수정내역/)에 아카이브)
- [`JINT_author_review.pdf`](../planning/submission/JINT_author_review.pdf): **22쪽** (`\pending{R3..R7}` 5건 포함)
- [`JINT_draft_source.zip`](../manuscript/JINT_draft_source.zip): **18개 파일** (`build_manuscript.sh` / `sync_drive.sh` 미혼입 확인)
- [`ESM_1.pdf`](../analysis/evidence/ESM_1.pdf): **11쪽** (`S1–S11`)
- [`ESM_2.zip`](../analysis/evidence/ESM_2.zip): **59개 파일** (임시 폴더에 압축 해제 후 `recompute_numeric_supplement.py --root` 실행 시 `11`종 `recomputed_*.csv` 생성 확인)

---

## 4. 미해결 / 저자 확인 필요 항목 (`12/11` 투고 전 마감 대상)

1. **`marking_band_2plus_contact_sheet.png` 13타일 육안 최종 확정**: 2프레임 미확정 탈락 `13`건(`sunlit_floor_glare` `6` / `wall_doorframe_corner` `5` / `c_bridge_14` `wheeled_blue_bin_base` `2`)에 대한 주저자 육안 확인.
2. **Phase B 진행 여부 결정**: 교수님께 `V-lidar초안_3.pdf` 공유 후 15행 정지 GT 촬영 진행 여부 확정.
3. **`main.tex` 내 `\pending{R3..R7}` 5건 해소**:
   - `L97` `R7`: `ICCAS` 학술대회 서지 확정(`cover_letter_draft.md` 포함)
   - `L126` `R3`: 원 학습 데이터셋 버전·라벨링 절차·split 수치 복원/최종 기술 확정
   - `L444` `R4`: 물리 종점·검토 분모 문구 최종 확인
   - `L461` `R5`: 이해충돌(`Competing interests`) 문구 공저자 확인
   - `L464` `R6`: 교신저자 보관 rosbag 공개 조건 최종 확인
4. **최종 패키징 및 원격 푸시**:
   - 로컬 커밋 `1231b05`(및 Codex 점검 후 추가 수정분) 원격 푸시 여부 확인
   - 최종 승인 후 `python3 JINT/planning/submission/prepare_upload.py <outdir> --approved-for-submission YYYY-MM-DD` 실행

---

## 5. Codex 독립 검토 시 바로 돌릴 확인 명령 (참조용)

```bash
cd /home/cgv/jint-review-dec01
git status --short && git log -n 5 --oneline
unzip -l JINT/manuscript/JINT_draft_source.zip
unzip -l JINT/analysis/evidence/ESM_2.zip | wc -l
rg -n '\\pending\{R' JINT/manuscript/main.tex

# ESM_2.zip 독립 폴더 재계산 확인
tmp_esm=$(mktemp -d) && unzip -q JINT/analysis/evidence/ESM_2.zip -d "$tmp_esm" \
  && python3 "$tmp_esm/recompute_numeric_supplement.py" --root "$tmp_esm" \
  && ls -1 "$tmp_esm"/recomputed_*.csv && rm -rf "$tmp_esm"

# 현재 PDF/ZIP 수정 없이 소스 ZIP 독립 컴파일만 확인하려면(옵션)
# SYNC_DRIVE=0 bash JINT/manuscript/build_manuscript.sh  # 주의: V-lidar초안_4.pdf로 번호가 올라감
```

자세한 단계별 수치와 이전 논의 이력은 아래 누적 문서를 참조하세요:
- [2026-12-02_codex_plan_audit_and_next_steps.md](2026-12-02_codex_plan_audit_and_next_steps.md)
- [2026-12-02_phase_a_completion_report.md](2026-12-02_phase_a_completion_report.md)
- [2026-12-02_unused_data_and_filter_check.md](2026-12-02_unused_data_and_filter_check.md)
- [2026-12-02_v3_review_and_fixes.md](2026-12-02_v3_review_and_fixes.md)
