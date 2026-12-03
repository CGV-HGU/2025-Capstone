# 초안 5 (`V-lidar초안_5.pdf`) 동기화 및 조판 교정 보고 (2026-12-03)

- **기준 커밋 이후**: `031b4a2` (`origin/paper/jint-2026-12` fast-forward pull 완료)
- **Git 원격 푸시 여부**: 보류 (`git commit`만 로컬에 반영, `git push`는 사용자 검토 후 별도 지시 시 수행)

## 1. 팀원 코드 (`031b4a2`, `eval_static_gt_baselines.py`) NUC 검증

- `export_midas_to_openvino()`(`L1188–1193`)에서 `Conv2dSame` lazy-init 트레이싱 오류를 방지하기 위해 `ov.convert_model(...)` 직전 `with torch.no_grad(): _ = model(dummy)` 워밍업 3줄을 추가함.
- MiDaS 보정 수식 검수 결과 `1 / Z_c = s * disp + t` 피팅 후 `camera_z_to_horizontal_radial()`을 거쳐 `(r_horiz, b_est)`로 변환하는 정식 광축 역수 모델임을 확인함.
- 검증 결과: 단위테스트 `UT1..UT6` 6건 전부 PASS, `--export-midas-openvino` (371K `.xml` + 32M `.bin`), `--dry-run-bag` 종료 코드 `0`.

## 2. 198프레임 통합 벤치마크 (`PyTorch vs. OpenVINO FP16 + 141-ch LaserScan E2E`)

- 입력: `vlidar_run01_0.db3` (100프레임) + `vlidar_run02_0.db3` (100프레임), 클립당 프레임 0 제외 총 **198 steady frames**.
- 스레드 환경: `torch=4, interop=1, cv2=4` (NUC Intel Core Ultra 7 155H).
- 산출 CSV: `JINT/analysis/evidence/bench_jint_cpu_openvino_e2e.csv` (8행 요약), `bench_jint_cpu_openvino_e2e_frames.csv` (1,584행).

| Method | Backend | Input | Infer Mean / p95 (ms) | E2E 141-ch Mean / p95 (ms) | `>100 ms` | OV vs. PT Diff |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| V-LiDAR (YOLO11n-seg + 2D LUT) | PyTorch (cpu) | `256x320` | 16.14 / 17.04 | 16.50 / 17.43 | 0/198 | ref |
| V-LiDAR (YOLO11n-seg + 2D LUT) | OpenVINO FP16 | `256x320` | 13.73 / 16.16 | 14.22 / 16.59 | 0/198 | 0.00055 m (0.0075%) |
| MiDaS v2.1 Small | PyTorch (cpu) | `192x256` | 40.45 / 42.74 | 45.48 / 48.40 | 0/198 | ref |
| MiDaS v2.1 Small | OpenVINO FP16 | `192x256` | 21.34 / 24.03 | 25.51 / 28.07 | 0/198 | 0.30843 raw disp (0.2589%) |
| Depth Anything V2 Small (rel.) | PyTorch (cpu) | `518x686` | 579.09 / 596.26 | 583.48 / 600.78 | 198/198 | ref |
| Depth Anything V2 Small (rel.) | OpenVINO FP16 | `518x686` | 469.87 / 476.30 | 474.24 / 480.87 | 198/198 | 0.00082 raw rel disp (0.1036%) |
| Depth Anything V2 Metric Indoor | PyTorch (cpu) | `518x686` | 565.32 / 579.91 | 568.01 / 582.56 | 198/198 | ref |
| Depth Anything V2 Metric Indoor | OpenVINO FP16 | `518x686` | 475.11 / 489.30 | 478.08 / 492.46 | 198/198 | 0.00154 m (0.0195%) |

## 3. 원고 · 보충자료 동기화 및 조판 결과 (`V-lidar초안_5.pdf`)

- `ESM_1.pdf`: `render_evidence_figures.py --refresh-cpu-page`로 Page 2 (`Fig. S2`)를 8곡선 E2E 141ch 실측 CDF로 교체 (11쪽 유지).
- `ESM_2.zip`: `bench_jint_cpu_openvino_e2e.csv`, `bench_jint_cpu_openvino_e2e_frames.csv`, `recomputed_cpu_openvino_e2e.csv` (`recompute_numeric_supplement.py`) 추가 후 `--from-archive` 기반 무결성 재빌드 및 `12`종 `recomputed_*.csv` 전수 일치 검증 완료.
- `main.tex` / `references.bib`: Abstract, Sect. 2, Sect. 4.2, Sect. 5.2 및 Table 4 (8행), Discussion, Conclusion (`targets the observed carryover-lag and near-field blind-zone failure modes`), Supplementary information 전수 동기화 + `c7420ce` 조판 7건(`\pacsbullet`, `[13] J. Braz.`, 수식 콤마 제거, `140 - lut_channel`, Table 8 그룹 헤더 등) 적용 완료.
- 빌드 검증: `V-lidar초안_5.pdf` **22쪽** (`[22]` Lucas & Kanade + `Statements and Declarations` 균형 배치), `Overfull \hbox = 0`, 미해결 참조/인용 `0`, 구버전 수치(`13.49`, `20.18`, `37.32`, `561.39`, `effective 1 thread`) `0`건, 한글 `0`자, `JINT_draft_source.zip` (18개 파일) 및 `JINT_author_review.pdf` (23쪽) 생성 완료.
- 발송 전 최종 보완(7건 일괄 반영, 버전 `_5.pdf` 유지):
  - `references.bib` + 본문 인용 3건 추가 (`fox1997dynamic` DWA/DWB §3.3 `[20]`, `lucas1981iterative` Lucas–Kanade §4.2 `[22]`, `zhang2023litemono` Lite-Mono §2 `[12]`; 기존 IPM `[17]` Mallot 1991 유지).
  - §6 Discussion TCO 2문장 추가(물리 2D LiDAR 대비 데이터 구축·재학습·캘리브레이션 유지 비용 트레이드오프).
  - Table 5 Setup 1 `1066 / 1066` → `1,066 / 1,066` 교정, Table 4 캡션 `mean relative error (%)` 정정, Supplementary `bench_jint_cpu_openvino_e2e_frames.csv` 정식 표기.
  - `cover_letter_draft.md`: lectern run 02 `unverified contact status` 부기 및 `onsets---directly` 엠대시 수정.
- 금지 항목(`Author contributions`, `Fig. 1, 8, 9, S11`) 미수정.
