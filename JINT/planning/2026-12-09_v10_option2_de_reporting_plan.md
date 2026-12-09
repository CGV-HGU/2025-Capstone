# JINT v10 탈보고서투 보완 수정 계획서 (2번 방향 · 팀 검토용) · 2026-12-09

- **기준 계획서**: [`2026-12-09_v10_unified_submission_plan.md`](2026-12-09_v10_unified_submission_plan.md) (`d5f2438`)
- **목적**: `d5f2438` 통합 계획서의 **5대 확정안과 Tier 1 사실·정합성 교정 항목은 100% 유지**하되, 본문에 새로 들어갈 경우 교수님이 지적하신 **'보고서 느낌(보고서투)'을 다시 키울 수 있는 과잉 방어 문구 4곳을 `ESM_2/README.txt`로 정리**하고, **`§§3–6` 본문 전체의 보고서투를 논문 톤으로 정비하는 구체적 수정 기준**을 팀원 검토용으로 정리한다.

---

## 1. `d5f2438` 대비 유지하는 확정 사항 (변경 없음)

1. **추가 실험 1·2·3**: 12/11 초회 투고에서는 전부 제외, Major Revision으로 이관.
2. **제목 (안 2 확정)**: `V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation` (`main.tex` `pdftitle`/`\title`/러닝타이틀, `ESM_1.pdf` p.1·메타데이터, `ESM_2.zip/README.txt`, `cover_letter_draft.md` 일괄 동기화).
3. **근거리 초음파/근접 센서**: Title·Abstract·`§§1–5` 제외, `§6`·`§7` 향후 과제 끝 1구절(`not tested here`)만 대칭 명시.
4. **윤리·중복 투고**: 블로커 없음 (`ICROS` 무관 / `IJCAS`·`IEEE Access` 거절 종결, 선행 확장은 ICCAS 2026 `Ref. [8]`만 유지).
5. **Tier 1 기존 사실 오기·부속자료 교정 전체**:
   - `main.tex`: `L273` `natively` → `under default OpenVINO execution`, `Table 2` 캡션·`DS-P1 costmap`, `Table 5` 4T 서브프로세스 캡션 명확화, `Table 9` 완료 회차 중앙값 명시, `L464` `worst optical-flow-checked case (DS-B1 run 01)`, `L473` `$2.7\times$--$67\times$`, `L476` 쉼표 제거·`unassessable` 연결, `L229–230` 오퍼레이터 라벨 표현을 `ESM_2`와 사실 일치, `Fig. 1–9` 캡션 마침표 통일, `multi-clip` 제거.
   - 그림·부속자료·스크립트: `Fig. 3(a)` (`Palgakjeong Hall` → `Daylight hall`), `ESM_1.pdf` (`S1` 제목·메타데이터, `S3`, `S8–S11`), `ESM_2.zip/README.txt` 구버전 번호·내부명 7건(`Fig. 9(a)→Fig. 5(a)`, `Table 6→7`, `Table 7→4`, `v9`·`Fifth Reading Room` 제거 등), `build_manuscript.sh`(미사용 CSV 제외), `cover_letter_draft.md`(저널 톤 개편 + `prepare_upload.py` 파서 앵커 유지), `JINT_draft_checklist.md`·`JINT/README.md` 갱신.

---

## 2. `d5f2438` 대비 조정하는 2가지 핵심 방향 (보고서투 역효과 차단)

### 2-1. 초록 (`main.tex` L48) — 표본 수 `36` 비노출로 서사 가독성 유지
- `d5f2438`의 안 B(233단어) 구조를 그대로 따르되, `across 36 human-verified indoor frames`를 **`on human-verified indoor frames`**(232단어)로 다듬는다.
- 이유: 1쪽 초록에서 작은 표본 수(`36`)를 직접 노출하면 숫자 과밀과 소표본 첫인상을 줄 수 있으며, 정확한 표본 수 `36`은 본문 `§1`, `§4.2`, `Table 3`, `§7`에 투명하게 기재한다.

### 2-2. 본문에 보고서투를 재유입할 수 있는 과잉 방어 4곳 → `ESM_2/README.txt`로 위임

| 위치 (`main.tex`) | `d5f2438` 원안 (보고서투 재유입 우려) | 2번 방향 수정 기준 (투명성 유지 + 논문 톤) |
| :--- | :--- | :--- |
| **`§4.1` `L186`** | `DS-C1` 결측 3건(`runs 04, 12, 05`)의 중단·미저장 사유를 실험 설계 첫 문단에 장문 삽입 | 본문엔 **`retaining 17 of 20 corridor attempts with original run indices preserved (exclusion details in Online Resource~2)`** 1구절만 두고, `04/12/05` 상세 사유는 `ESM_2/README.txt`에 기재. |
| **`§5.3` `L352` & `§7` `L481`** | `190/387 (49.1%)`, `84/192 (43.8%)`, `102/24`, `wheeled_blue_bin_base` 2문장 추가 + 결론 괄호 방어구 삽입 | `§5.3`엔 **`while trading single-frame admission shifts after >10 m resets (per-episode audit counts are archived in Online Resource~2)`** 및 `>5.0 m` EMA 관성 요약 1구절만 두고, `§7` 결론 괄호 방어구는 제거. 세부 에피소드 수치는 `ESM_2/README.txt`에 기록. |
| **`§5.4` `L421` & `Table 10`** | 3행짜리 방어용 부분집합 표(`Table 10`)를 본문 독립 표로 유지 + 본문에 `runs 05, 17–20`, `47 frames` 중복 나열 | **`Table 10` (`tab:bridge-subsets`) 삭제(총 10표 → 9표, Tables 1–9 번호 불변)** 후 `§5.4` 본문 1문장으로 깔끔히 통합(`17/20 [85.0%]`, `15/20 [75.0%]`, overlap 제외 `15/17·13/17`, baseline만 `13/15·11/15`). |
| **`Data availability` `L494`** | 본문에 ROS CLI 인자(`model_variant:=default`, `enable_mask_stabilizer:=false`) 기재 | 본문엔 **`derived datasets, analysis scripts, and evaluation configuration notes`**로 논문 어조 유지, 실제 `:=` 실행 플래그는 `ESM_2/README.txt`에 기재. |

---

## 3. 본문(`§§3–6`) 탈보고서투 5대 정비 계획

1. **내부 코드명·반복 어휘 정리**: 본문 산문에서 과도하게 반복되는 `\texttt{DS-*}`·`cohort(s)`(23회→표 헤더 중심 ~7회)·`bag(s)`(17회→~6회)·`multi-clip`(4회→0회)을 줄이고, 자연어(`bridge obstacle trials`, `corridor runs`, `retained RGB datasets`) 위주로 서술. `task-oriented` 키워드는 `§1`·`§6`·`§7`에 자연스럽게 연결(본문 0회→9회).
2. **Method (`§3.1 L127`, `§3.3 L176–178`) 설계 중심화**:
   - `§3.1 L127`: 미정의 로그명(`Setup 1`, `Bridge 02`) 및 `1,055/1,057`, `390/423`, `0.1 mm` 체크섬 상세 → `Online Resource 2` 위임 1구절로 압축.
   - `§3.3 L176–178`: CAD 미측량 변명·`0.25 s` 드라이버 쿼크 나열을 덜어내고 공칭 아키텍처·파라미터 중심으로 기술(한계는 `§6`으로 일원화).
3. **Setup (`§4.2 L224, L229–230`) QA 수치 압축**: `>=245` 포화율(`16.6%`, `13.5%`)과 `+0.0004` 정점 수정 델타 등 내부 검수 미세 수치를 프로토콜 설명 2–3문장으로 압축하고, 1문장짜리 `\paragraph{Operator labels.}`를 직전 문단에 병합(표현은 `operator field notes recorded for trial adjudication`으로 `ESM_2`와 일치).
4. **Results (`§5.1`, `§5.2`, `§5.3`, `§5.5`) 결과·메커니즘 중심화**:
   - `§5.1 L239`: `300/300` sanity check 대신 **36프레임 GT IoU (`0.888 mean / 0.959 median`, Table 3)**를 첫 문장에 전면 배치; `frame 28: 6,863→238 px`, `conf=0.12` 세부 로그 압축.
   - `§5.2 L275`: `Table 5`에 없는 `0/198`, `198/198 > 100 ms` 삭제.
   - `§5.3 L379`: `17 bags / 24 intervals / 1.85 mm / 0.84 deg` 정지 TF 점검 1구절 압축.
   - `§5.4 L421`·`§5.5 L460–465`: 콜백 밀리초(`10–19 ms`, `40–188 ms`)·코스트맵 셀 수(`1,456`, `1,811 cells`) 포렌식 대신 **실패 메커니즘(측면 FOV 이탈, `2.18 m` 하단 클리핑, 오도메트리 스톨)** 중심으로 압축.
5. **Discussion (`§6 L467–477`) 학술적 고찰 및 배포 가이드라인 보강**:
   - 문단 순서를 **① `Task-oriented efficiency versus geometric tradeoffs` → ② `Practical guidelines for filtering and blind-zone safety` (3대 실무 원칙) → ③ `Limitations and future work` (`§7`과 대칭)**로 재구성해 초록의 `"practical deployment guidelines"` 약속과 정확히 호응시킨다.

---

## 4. 빌드·페이지 예산 및 검증 기준

- **페이지 예산**: `Table 10` 통합 + `Fig. 6/7/8/9` 폭 미세 조정(`0.66 / 0.70 / 0.68 / 0.68\linewidth`)으로 **정확히 19쪽** 유지 (`Overfull \hbox = 0`, 미해결 참조·인용 0건, `Ref. [8]` = ICCAS 2026).
- **투고 패키지 검증**: `prepare_upload.py --approved-for-submission 2026-12-11`으로 `Cover_letter.pdf`, `JINT_manuscript.pdf`, `JINT_draft_source.zip`, `ESM_1.pdf`, `ESM_2.zip` 5종 생성 확인.
- **시각 검수 대상**: 원고 `p.1`(제목·초록 일반체), `p.6`(Table 2), `p.15–16`(§5.5–§7), `p.19`(References 마감), `Fig. 3(a)`, `ESM_1.pdf` (`S1`, `S3`, `S8–S11`).
- *(참고: 위 수정안의 로컬 사전 빌드 결과는 작성자 로컬 워킹 트리에 보관 중이며, 팀원 합의 후 원격에 일괄 반영한다.)*
