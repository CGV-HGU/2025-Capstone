# 2026-12-02 · Codex 독립 점검(`7ff1c51`) 후속 정정 완료 (`V-lidar초안_4.pdf`)

- **기반 커밋**: `7ff1c51` (`paper/jint-2026-12`, [`2026-12-02_codex_independent_review.md`](2026-12-02_codex_independent_review.md) 및 [`2026-12-02_revision_plan.md`](../planning/2026-12-02_revision_plan.md) 5절 기준)
- **확정 사항**: 팀원·공동저자가 함께 확인할 수 있도록 Phase B(정지 15배치 실측 비교) 실행 계획([`2026-12-02_revision_plan.md`](../planning/2026-12-02_revision_plan.md) + [`static_log.csv`](../planning/field/screening_ab/static_log.csv))을 확정해 Google Drive(`msg:JINT_V-LiDAR`)와 Git 원격(`origin/paper/jint-2026-12`) 모두에 반영함.

---

## 1. [`2026-12-02_revision_plan.md`](../planning/2026-12-02_revision_plan.md) 5절 1–4번 반영 내역

| 5절 항목 | 수정 대상 | 반영·검증 결과 |
| --- | --- | --- |
| **1. 발행 스캔 대조 및 범위 한정** | `audit_withheld_channel_rgb.py`, `active_goal_*.csv`, `recompute_numeric_supplement.py`, `build_numeric_supplement.py`, `main.tex` (`§4.2`, `§5.3`, `§6`, `Supplementary`) | `c_bridge_14` post-1s 고유 발행 스캔 **`235`개** 중 RGB 일치 **`171`개**(`104`프레임 `141`채널 `0.1–5.0 m` 일치), `class5_20` **`1,240/1,240`** 재검증. `active_goal_marking_band_missed.csv`에 `ros_scan_index`, `pub_onset_m`, `pub_second_m`, `pub_min_m`, `pub_in_5m_band` 추가해 재생 `2`프레임 `10`/`3`건 중 **발행 `/scan` `5 m` 진입 `4/10`(`m05, m28, m37, m91`) 및 `0/3`** 추적·병기. `track_withheld=0` 및 `13`타일(`10`개 고유 시각)을 거리-채널 타이밍 범위로 한정. |
| **2. 팔각정 02 & 처리시간·회피 표현** | `main.tex` `§1` (`L93–94`), `§5.4` (`L391`), `§7` (`L448`) | `§5.4` 팔각정 `02`번을 `lectern_field.csv`에 맞춰 **통과·접촉 여부 미상(`unknown`)·우측 이탈 후 개입 취소**(양측 종점 미실측)로 수정. `§1`·`§7`에서 `"real-time ... reliably trigger avoidance"`를 **`13.49 ms` 오프라인 OpenVINO CPU 처리시간 및 기록상 코스트맵·복구 사건 동반 발생**으로 교정. |
| **3. `§3.1` ID 1, `Table 1`, `Table 2`** | `main.tex` `§3.1` (`L123`), `Table 1` (`L164`), `Table 2` (`L202`) | `§3.1` ID 1의 `"produces no detections"` 삭제 후 `floor_class_scan_replay.csv` 기준 **전체 채널 일치 0건·유효채널 오차 중앙값 `2.174 m`/`1.661 m`** 및 ID 0의 동일 유효채널 지원 집합 기술로 교정. `Table 1` `+2.0°`, `3.0 m ±20°` **`+0.353 m`**(`+0.3534 m` 반올림) 수정. `Table 2` `Box approach`(**`Oct. 2`**)와 `Bridge precheck`(**`Nov. 26`**) 분리 표기. |
| **4. 빌드·ZIP·`ESM_2`·`sync_drive.sh`·`README`** | `V-lidar초안_4.pdf`, `JINT_draft_source.zip`, `ESM_2.zip`, `sync_drive.sh`, `JINT/README.md` | `sync_drive.sh --dry-run` 시 원격 `mkdir`도 건너뛰도록 보호하고 `--with-team` 옵션 추가. `JINT/README.md` 링크를 [`V-lidar초안_4.pdf`](../V-lidar%EC%B4%88%EC%95%88_4.pdf) 기준으로 갱신. |

---

## 2. 빌드·패키지·재계산 검증 결과

- [`V-lidar초안_4.pdf`](../V-lidar%EC%B4%88%EC%95%88_4.pdf): **21쪽**, `Hangul=0`, `Pending:=False`, `/home/=False`, `??=False`, `Overfull \hbox=0` (`V-lidar초안_3.pdf`는 [`이전버전/논문수정내역/`](../이전버전/논문수정내역/)에 아카이브).
- [`JINT_author_review.pdf`](../planning/submission/JINT_author_review.pdf): **22쪽** (`\pending{R3..R7}` 5건 포함).
- [`JINT_draft_source.zip`](../manuscript/JINT_draft_source.zip): **18개 파일**(`sync_drive.sh`/`build_manuscript.sh` 미혼입), 빈 임시 폴더 `latexmk -pdf main.tex` 독립 컴파일 **21쪽·추출 텍스트 완전 일치(`text_parity=True`)**.
- [`ESM_2.zip`](../analysis/evidence/ESM_2.zip): **59개 파일**, CRC 오류 0, 빈 임시 폴더에서 `recompute_numeric_supplement.py --root` 실행 시 **`11`종 `recomputed_*.csv` 생성** (`recomputed_active_goal_filter_audit.csv`: `c_bridge_14` `2f` `10`건 / `unique_stamps=7` / `pub_in_5m=16` / `2f_pub_in_5m=4`, `class5_20` `2f` `3`건 / `unique_stamps=3` / `pub_in_5m=0` / `2f_pub_in_5m=0`).
- `bash JINT/manuscript/sync_drive.sh --dry-run`: `[dry-run] Skipping remote mkdir msg:JINT_V-LiDAR` 확인(원격 쓰기 `0`).

---

## 3. 남은 저자 확인·현장 대기 항목 (`12/11` 투고 전)

1. `marking_band_2plus_contact_sheet.png` 13타일(고유 촬영 시각 10개) 육안 최종 확인.
2. 교수님 회신에 따른 **Phase B(15행 정지 GT)** 실행 여부 확정(`static_log.csv` + `eval_static_gt_baselines.py --sheet`).
3. `main.tex` `\pending{R3..R7}` 5건(`L97, L126, L444, L461, L464`) 해소 및 `cover_letter_draft.md` · `prepare_upload.py` 최종 패키징.
