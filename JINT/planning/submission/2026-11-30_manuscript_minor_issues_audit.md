# JINT 원고 세부 오류 · 맥락 누락 · 조판 점검 보고서 (2026-11-30)

> **점검 기준:** `exp/20261123-ijcas-p0` @ `75fffed`  
> **점검 대상:** [`main.tex`](../../manuscript/main.tex), [`JINT_first_draft.pdf`](../../JINT_first_draft.pdf)(23쪽), [`lectern_range_rows.tex`](../../manuscript/lectern_range_rows.tex), [`references.bib`](../../manuscript/references.bib), [`figures/*.pdf`](../../manuscript/figures/), [`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf), [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip), [`floor_detector.py`](../../../src/freespace_detection/freespace_detection/floor_detector.py)  
> **관련 문서:** [`2026-11-30_fig3_lectern_continuity_revision.md`](../figures/2026-11-30_fig3_lectern_continuity_revision.md)

---

## 1. 사실 · 수치 · 구조 불일치 (High — 최우선 수정 권장)

| # | 위치 | 현재 내용 | 실제 확인된 근거 | 권장 수정 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | [`main.tex#L339`](../../manuscript/main.tex#L339) | *"apparent box width increased from 43 to 67 pixels"* | [`box_approach_cues.csv`](../../analysis/evidence/box_approach_cues.csv)의 `vlidar_run01`(21–30프레임) 너비는 `[43, 46, 49, 54, 57, 56, 58, 62, 68, 67]`. 단조 증가가 아니며 **최댓값은 `68 px`(29번 프레임)**이고 Fig. 8(c)도 `68 px`을 `67 px` 오른쪽에 표시함 | *"spanned 43 to 68 pixels (ending at 67 pixels)"* 또는 시작–최대–종료 수치를 정확히 기술 |
| 2 | [`main.tex#L145`](../../manuscript/main.tex#L145) | *"The November 30 hall recording also contained a fixed `camera_link` frame at `(-0.50,0,0.20)` m..."* | [`scan_frame_transforms.csv`](../../analysis/evidence/scan_frame_transforms.csv) 확인 결과 파일럿·벤치마크 **9개 bag 전체**(`nav_bridge_01..05`, `nav_test_11_26`, `nav_trail_1_26`, `vlidar_run01..02`)에도 동일한 `camera_link` TF가 들어 있음 | 11/30 홀만의 특징처럼 쓰지 말고 기록된 파일럿·벤치마크·11/30 홀 bag 전반에 존재함을 명시 |
| 3 | [`main.tex#L115`](../../manuscript/main.tex#L115), `L163`, `L326` | `nav_test_11_26`을 `L115`에선 `corridor frames`, `L163`에선 `two setup runs`, Table 3(`L326`)에선 `Hall test`로 각각 호칭 | [`floor_class_scan_replay.csv`](../../analysis/evidence/floor_class_scan_replay.csv)의 `nav_test_11_26`(`1,055/1,057`)과 [`analysis/README.md#L176`](../../analysis/README.md#L176) 기준, Table 1·5.4절의 `Corridor`(5열람실)와 다른 미식별 좁은 복도임 | `nav_test_11_26`의 호칭을 본문·Table 3 전체에서 하나로 통일해 5열람실(`Corridor`)과 혼동 차단 |
| 4 | [`main.tex#L490`](../../manuscript/main.tex#L490) | *"three lectern data tables"* | [`ESM_2.zip`](../../analysis/evidence/ESM_2.zip) 내부에는 실제로 **4개**(`lectern_field.csv`, `lectern_goals.csv`, `lectern_ranges.csv`, `lectern_turn_samples.csv`)가 수록됨 | `three` → `four lectern data tables`로 정정 |
| 5 | Fig. 1 ([`pipeline.pdf`](../../manuscript/figures/pipeline.pdf), `L111`) | (b) 상단 `LUT: u -> bearing, v -> forward`, 수직 측면도에 `+6.5°` 표기 및 `2.89 m`를 바닥 수평 화살표로 표시 | 식 `(2)`([`main.tex#L126`](../../manuscript/main.tex#L126))는 2D 방사 거리 $r(u,v)=x(v)/\cos\theta(u)$이고 `2.889 m`는 방사 거리, `+6.5°`는 수평 방위각임(측면도 각도 자리에는 피치 $\gamma=2.0^\circ$가 맞음). 또한 (a) 흰 점선(`y=120`)·금색 경계 픽셀, (c) `-1 (unknown)` 설명이 범례/캡션에 누락되고, `lidar_link -0.55 m` 설명 전에 `2.41 m` 점이 먼저 등장 | Fig. 1(b) 측면도 라벨·화살표를 피치 $\gamma$와 수평/방사 기하에 맞게 고치고, (a)·(c) 시각 요소 설명 보완 |
| 6 | [`main.tex#L200`](../../manuscript/main.tex#L200), `L314` | `Table~\ref{tab:filter}`(**Table 5**)를 4.4절에서 `Table 1–4`보다 먼저 인용; `13.49 ms`(Table 4)도 Table 4 등장 전에 선인용 | LaTeX 인용 순서와 표 번호(`1→2→3→4→5`) 불일치 | 선행 본문에서는 결과 표 번호 인용을 빼거나 서술 순서 정리 |

---

## 2. 맥락 단절 · 누락 설명 (Medium)

### A. 장소 · 코호트 · 용어 단절
1. **동일 팔각정 홀의 4가지 명칭 분리:** [`site_views_archive.pdf`](../../manuscript/figures/site_views_archive.pdf)(Fig. 3(a)), [`archive_floor_reflection.pdf`](../../manuscript/figures/archive_floor_reflection.pdf)(Fig. 10), [`lectern_field.pdf`](../../manuscript/figures/lectern_field.pdf)(Fig. 11(b)) 사진이 모두 같은 팔각정 홀을 찍은 것으로 보이는데, 원고에서는 `Reference hall` / `a hall with reflective flooring` / `Reflective hall` / `Palgakjeong Hall`로 서로 연결 없이 따로 부름 ([`Fig. 3–강대상 연결 수정안`](../figures/2026-11-30_fig3_lectern_continuity_revision.md) 참고).
2. **동일 세션의 파편화된 호칭:**
   * `vlidar_run01..02`: `two box approaches`(`L163`), `a hall with reflective flooring`(`L188`), `first reflective-hall recording` / `Reflective hall`(`L196`, Table 5), `separate evening recordings`(`L235`), `two older recordings`(`L316`)이 모두 같은 두 기록임을 명시하지 않음.
   * `nav_bridge_01..05`: `five-run bridge pilot` → `Bridge 01..05` → `pilot 02/05` → `bridge pilot 1/2` → `Pilot 1/2`.
   * **Abstract(`L41`) & Intro(`L87`):** `L41`에서 11/28–29 구름다리 20회와 57회 아카이브 내 11/27 구름다리 20회의 날짜 구분이 없고, `L87`·[`cover_letter_draft.md`](cover_letter_draft.md)는 이전 ICCAS 평가 장소를 `single corridor`라 적어 5.2절(`single-hall`)과 어긋남.
   * **4.1절(`L163`):** 11/29 팔각정 주간 주행 수(`21`: 기존 20 + 햇빛 1)가 빠져 5.9절(`L437`)에서야 처음 나옴.

### B. 설명 없이 등장하는 모델 · 수치 · 구현 요소
* **`sunlight model` / `v2 model` (`L266`, Table 2 `L269`, `L437`):** 3.1절에는 단일 모델만 설명해 두고 후반부에서 사전 정의 없이 등장.
* **누락된 설정·표본 근거:**
  * `y_min_scan = 120` 픽셀(`L106`) 및 `inscribed radius` 수치(`L111, L147`) 미기재.
  * `L139` `"Within the tabulated 2.18--5.00 m interval"` 표현이 LUT 상한을 5.00 m로 오해하게 만들어 `L460`의 `327.74 m` 입력과 충돌처럼 보임.
  * **Pilot 2의 2프레임 이상 11건 소실 이유(`L371`):** `L143`의 "연속 2유한 입력 시작" 규칙만으로는 왜 2프레임 이상 유효 입력이 소실되는지 5.8절에서 이해되지 않음(이전 `>10 m` 유한 입력으로 인한 EMA 잔존 때문임을 연결 필요).
  * `59 selected frames`(`L466`) 출처(`scan_origin_reference_sensitivity.csv`의 31+28) 앞절 미소개.
  * [`floor_detector.py`](../../../src/freespace_detection/freespace_detection/floor_detector.py#L62)의 `enable_mask_stabilizer` 기본값(`True`)과 실험 시 `off` 상태 미기재.
  * `L300`에서 복도 19번 취소 후 `/joint_states`를 인용하면서, 정식 80개 bag에는 `/joint_states`가 0건이었음을 미언급.
  * `L490` `Data availability`에서 11/26 구름다리 2차 파일럿 배열만 특기한 이유(원본 `.db3` 분실, [`analysis/README.md#L71`](../../analysis/README.md#L71))와 `bridge_pilot_1.npz` 수록 사실 누락.

### C. 그림 배치 · 시간 기준 · `Online Resource 1` (`ESM_1.pdf`)
* **플로트 위치 어긋남:** `Fig. 10`이 `5.9절` 첫 문단 3줄과 3줄 사이를 갈라놓고(18–19쪽), `Fig. 1`, `Table 3`, `Table 4`, `Fig. 8`도 본문 절 뒤로 밀려 있음.
* **시간 원점 혼선 (`Fig. 5`, `Fig. 6`):** 패널 상단 카메라 시각(`9.83 s`, `13.509 s` 등)은 **녹화 시작 기준**인데 궤적·본문(`38.86 s`, `47.16 s`)은 **목표 수락 기준**이라 약 6초 차이 설명이 필요.
* **`Fig. 6(b)` ([`class5_chair_scan.pdf`](../../manuscript/figures/class5_chair_scan.pdf)):** 갈색 원(`0.25 m`) 바깥 위쪽에 주황색 스캔 점 1개가 찍혀 있는데 본문/캡션(`L288`)에 `0.25 m` 반경과 `Cost` 컬러바 설명이 빠져 있음.
* **`Fig. 4`, `Fig. 5`:** 횡축(`Lateral`) 양수 방향이 로봇 왼쪽(`+ = left`)이라는 표기 누락(Fig. 6만 표기됨).
* **`Fig. 11` ([`lectern_field.pdf`](../../manuscript/figures/lectern_field.pdf)):** (a, b) 화질이 거칠고, (c)의 Run 02 약 52초 정지(`t ≈ 15–67 s`)와 약 40초 평탄 구간(`t ≈ 90–129.6 s`) 설명이 5.9절에 없음.
* **`Online Resource 1` ([`ESM_1.pdf`](../../analysis/evidence/ESM_1.pdf)):** 본문 인용 순서가 `S8 → S3 → S7 → S6,S4,S9,S5 → S2 → S1(c)`로 비순차적이며 `S1(a,b,d)`는 미인용. `S8`은 장소명(`nav_trail_1_26`)과 가상 스캔 점 표시가 빠졌고, `S9` 좌상단 범례가 그래프 선을 가림.

---

## 3. 자잘한 편집 · 표기 · 소스 정리 (Nitpicks)

* **Table 7 마이너스 기호 ([`lectern_range_rows.tex#L4-L7`](../../manuscript/lectern_range_rows.tex#L4-L7)):** `-1.1`, `-5.0`, `-1.7`이 `$-1.1$` 대신 텍스트 하이픈 `-`로 출력됨.
* **캡션 마침표:** 표 1–7 캡션 끝에는 전부 마침표(`.`)가 있으나 **그림 1–11 캡션 끝에는 전부 마침표가 없음** (`JINT` 스타일 통일 확인 권장).
* **그림 시각 잡티:**
  * `Fig. 10` 범례의 `Lower-band boundary`는 **회색** 점선인데 그림 위 점선은 **흰색**.
  * `Fig. 9(a)` `7.38 m` 문구를 `368 ms` 수직 점선이 관통.
  * `Fig. 2(b)` `35°` 라벨이 윗 점선과 맞닿고 `2.56 m` 하한 미표시.
  * `Fig. 11(c)` 범례 이중 공백(`01  Completed`, `02  Canceled`).
  * `Fig. 8(a–b)` 제목의 `frame 26`/`frame 19` 및 청록색 측정 막대 설명 누락.
* **철자 · 하이픈 · 단위 · 매크로 혼용:**
  * 영국식 `"unlabelled"`(`L424`) vs 미국식 `"labeled"`/`"canceled"`/`"behavior"`.
  * `"sunlight-model"`(`L269`) vs `"sunlight model"`(`L437`), `"Forward camera"`(`L168, L305`) vs `"Forward-camera"`(`L437, L452`), `"Reading room"`(Fig. 3(c)) vs `"Reading Room"`(`L281`).
  * `$...\m$` vs `~m` 혼용(`L172` 한 문장 내 혼재), Table 1 `60 s`/`90 s` non-breaking space 누락, `L229` 소수점 자리(`0.294` vs `0.4997`), Table 3 `1066 / 1066` 천 단위 쉼표 누락 및 `/` 공백, Table 4 `256 × 320` vs 본문 `320 × 256`.
  * `\vlidar{}` 매크로 대신 리터럴 `V-LiDAR` 사용(`L29, 41, 97, 111, 190, 350, 359, 360`).
* **참고문헌 · 조판 · 제출 아카이브 정리:**
  * Ref `[1]` ([`references.bib#L7`](../../manuscript/references.bib#L7)): `pages = {eabm6074}` 대신 `note`를 사용해 DOI 뒤 `. Article eabm6074` 간격 어색; Ref `[3]` 긴 URL 앞 줄 느슨함; Ref `[10]` 쪽수 미기재; Ref `[15]` 저자 `{Projects}` 및 접속일 없음. *(Ref `[7]`, `[13]`은 발행처 약칭 기준 의도 반영됨 확인)*
  * 1쪽 `Categories (3), (6), (7)` raw 출력 및 `68T40 , 68T45` 공백, 21–22쪽 `Supplementary information` 분할, 22–23쪽 Ref `[9]` 분할 및 `Statements and Declarations` 4줄 넘침.
  * 최종 제출 시 `main.tex` 내 `\pending{R1..R7}{...}`·`\ifdraftreview`·미사용 조건부 훅 제거 및 `JINT_draft_source.zip`의 미사용 `lectern_*.csv` 3종·오래된 `.build/` 폴더 정리.
