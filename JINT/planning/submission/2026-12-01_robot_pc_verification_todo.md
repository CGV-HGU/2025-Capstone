# JINT 투고 전 로봇 PC·외부 확인 필요 항목 (Windows 감사 기준)

- **작성 기준 커밋**: `paper/jint-2026-12` @ `6186c4c`
- **목적**: Windows 작업 PC에서 저장소·제출 패키지(`JINT_first_draft.pdf`, `JINT_draft_source.zip`, `ESM_1.pdf`, `ESM_2.zip`, `cover_letter_draft.md`)의 정합성과 재현 스크립트 전수 검증을 완료한 뒤, **Windows PC에 원자료·로컬 기록이 없어 직접 확인할 수 없는 항목**만 로봇 PC 및 공저자 확인용으로 남긴다.

---

## 1. 로봇 PC / 백업 디스크에서 확인할 원시 rosbag 항목

Windows PC에는 원시 `.db3` rosbag이 없으므로 아래 3가지는 로봇 PC(`/home/cgv/data/bags/` 등) 또는 외부 백업에서 확인한다.

1. **`nav_bridge_02` (`bridge_pilot_2`, 11/26) 원 bag 백업 유무 확인**
   - `ESM_2.zip/README.txt` 기준 11/30 로봇 PC 인벤토리에서 누락되어 있음.
   - Windows 측 `ESM_2.zip/floor_class_scan_replay.csv` 대조 결과, `nav_bridge_02` (`423`프레임, `59,643`채널)는 기록 vs 재생의 유효 채널 수가 `50,111 == 50,111`로 100% 일치하고 공통 유효 채널 중앙 오차도 `0.0 m`다. 다만 `0.1 mm` 기준을 넘긴 `3,661`개 채널 쌍(`33`프레임)의 `p95`/`max` 오차 크기(단순 부동소수점 반올림 vs 유의미 오차)는 원 bag 없이는 계산 불가.
   - `nav_test_11_26`의 `3 / 149,037` 불일치(`2`프레임)도 원 bag이 있으면 오차 크기를 함께 기록 가능.
2. **Table 5 `lost` 및 Table 6 Filter B 조기/복구 구간의 실제 RGB 판독 (추가 주행 없이 방어력 보강용)**
   - Windows 측 `ESM_2.zip` 내 `filter_range_gate_episodes.csv` 및 `bridge_pilot_1/2.npz` 계산 결과, 실제 확인해야 할 고유 RGB 프레임 수는 소수다:
     - `bridge_pilot_1` (`nav_bridge_01`): 5m Filter B 조기·복구(`adv=74` + `scr_only=4`) 합집합 = **고유 20프레임**, Table 5 `lost=109`건 = **고유 19프레임**.
     - `bridge_pilot_2` (`nav_bridge_02`): 5m `adv=13` + 10m `scr_only=11` 합집합 = **고유 10프레임**(예: `scr_only` 시작 프레임 `[215, 221, 228, 236, 249]`), Table 5 `lost=107`건 = **고유 29개 시작 프레임(33개 스팬 프레임)**.
   - 로봇 PC(또는 백업)에 `nav_bridge_01`, `nav_bridge_02` 원 bag이 있으면 해당 프레임의 RGB 크롭을 추출해 **실제 장애물 vs 반사광 오검출** 비율을 소규모 표로 보강 가능.

---

## 2. 모델·설정 출처 확인 (로봇 PC / 학습 환경 전용)

3. **`\pending{R3}` YOLO11n-seg 2클래스 학습 데이터셋(`train3`) 원천 정보** (`main.tex:122`)
   - 저장소 내 `experiments/logs/pc_extracted/yolo11n_seg_checkpoint_meta.json`에는 `epoch: -1`, `data: "data.yaml"`, `split: "val"`, `names: {"0": "person", "1": "floor"}`만 남아 있고, 원본 `data.yaml` 경로와 `train / val / test` 이미지 장수는 빠져 있음.
   - 공개 Roboflow URL(`floor-segmentation-wesrg`, Ref. `[18]`)은 단일 `Floor` 클래스 프로젝트이므로, 실제 2클래스(`person`, `floor`) 데이터셋 export 버전, 어노테이션 기준, split 장수를 학습 PC/로봇 PC 또는 Roboflow 계정에서 확인 필요.
4. **`\pending{R2}` 세션별 실제 Nav2 inflation radius (`0.65 m` vs `0.75 m`) 확인** (`main.tex:152, 159`)
   - git `e002382`(`0.75 m`)와 11/28 준비 해시(`0.65 m`) 외에 9/21 및 11/26–27 주행 당시 로봇 PC에 적용된 YAML 파라미터 이력 확인.

---

## 3. 제출 전 편집·교신저자 의사결정 및 정리 항목

5. **`ESM_2.zip` 내 한글 문자열 영문화 (`c_bridge_2026-11-28_29_field_adjudication.csv`, `replay_scan_filter.py`)**
   - Windows 전수 스캔 결과 `JINT_first_draft.pdf`, `JINT_draft_source.zip`, `ESM_1.pdf`는 한글 0건으로 깨끗하나, `ESM_2.zip` 내 `c_bridge_2026-11-28_29_field_adjudication.csv`의 `field_operator_note` 열 20행(`195`단어)과 `replay_scan_filter.py` 주석(`11`줄)에 한글이 남아 있음.
   - 특히 현장 주행 당시 상황을 기록한 `field_operator_note`는 원 주행자/로봇 PC 기록을 기준으로 정확한 영문 노트로 치환 권장.
6. **`cover_letter_draft.md:9` 미출판 거절 이력(`IEEE Access`, `IJCAS`) 기재 여부**
   - `ICCAS 2026 FrBT3.1` 확장 안내는 유지하되, 미출판 `IEEE Access`·`IJCAS` 거절 사실 공개를 뺄지 유지할지 교신저자 최종 결정 필요.
7. **`\pending{R5}`, `\pending{R6}`, `\pending{R7}` 및 선언문 마감** (`main.tex:93, 497-505`)
   - **ICCAS 2026 Ref. `[3]`**: 현재 Papercept 프로그램 페이지(`HTTP 200`) 링크 상태이므로 IEEE Xplore/공식 proceedings DOI 및 쪽수 확정 여부 확인.
   - **Author contributions (`main.tex:505`)**: `All authors contributed equally to this work.` 대신 Springer 권장 CRediT 형식(개별 역할 분담 + 승인 문구)으로 구체화할지 확인.
   - **Funding 구두점 (`main.tex:497`)**: `Republic of Korea. (2026-ANCHOR-15-119)` → `Republic of Korea (2026-ANCHOR-15-119).`로 정리 여부 확인.
