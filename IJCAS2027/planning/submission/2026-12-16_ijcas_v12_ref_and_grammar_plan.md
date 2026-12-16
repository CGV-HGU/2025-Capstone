# IJCAS `초안_12` 참고문헌(IJCAS 본지 인용) 및 `§6` 문법 보완 계획서 · 2026-12-16

- **기준 브랜치 / 커밋**: `paper/ijcas-2026-12` @ `df69909` ([`V-lidar_IJCAS_초안_11.pdf`](../../V-lidar_IJCAS_%EC%B4%88%EC%95%88_11.pdf), 11쪽, 2단 A4, `Overfull \hbox = 0`, `UNDEF = 0`, 참고문헌 `[1]`–`[24]`)
- **검토 대상**: [`main.tex`](../../manuscript/main.tex), [`IJCAS_draft_source.zip`](../../manuscript/IJCAS_draft_source.zip), [`cover_letter_draft.md`](cover_letter_draft.md), [`IJCAS_submission_checklist.md`](IJCAS_submission_checklist.md)
- **작성 목적**: 현재 IJCAS 저널 본지 논문이 0편(`Ref. [8]` ICCAS 2026 초록만 포함)인 `초안_11`에 검증된 IJCAS 관련 선행연구를 반영하고 `§6` 수일치 오류 1건을 교정하기 위한 방안 비교 및 `초안_12` 실행 계획 정리(원고·ZIP·드라이브 파일은 미수정 상태).

---

## 1. 사전 팩트체크 결과 (실물 소스 및 서지 API 검증)

1. **현재 인용 슬롯 및 단독 인용 여부 (`df69909:IJCAS2027/manuscript/main.tex`)**
   - `[1]`–`[24]` 전체에서 *Int. J. Control Autom. Syst.* 본지 논문은 **0편**입니다.
   - `[14]` `jalalnezhad2025avoidance` (*J. Braz. Soc. Mech. Sci. Eng.*, 2025) 및 `[15]` `choi2026costmap` (*Sensors*, 2026)은 **모두 `§2 Related work`에서만 단독 인용**되며 `§1`, `§3`–`§7`과 얽히지 않습니다.
   - `[3]`–`[7]` (`miyamoto2020virtual`, `dang2023irdc`, `dang2024hybrid`, `aulia2025navigation`, `dhushanthan2026monocular`)은 이미 `§1 Introduction`에서 *"Earlier monocular virtual-scan studies ..."*로 함께 묶여 인용되므로, 도로 장면 세그멘테이션 논문(`Xue et al., 2023`) 등으로 1:1 교체할 경우 `§1` 서술과 충돌합니다.
2. **후보 논문 Crossref / OpenAlex 서지 및 내용 검증**
   - **`Chae et al. (2025)`** (`10.1007/s12555-025-0558-8`): *Time-aware Costmap for Smoother and Less Disruptive AMR Navigation With ROS 2*, *Int. J. Control Autom. Syst.*, vol. 23, no. 12, pp. 3587–3598, 2025 (J. Chae, H. Seo, S. Lee, and K.-J. Park). ROS 2 기반 동적 장애물 점유 이력을 활용한 시간 인지 코스트맵 플러그인 연구로 `§2 Costmap integration`과 주제가 직결됩니다.
     - *(주의)* 동일 호(`vol. 23, no. 12`)에 ICCAS 2025 특집호 논문이 수록된 사실은 웹에서 확인됐으나, `ijcas.org` 개별 논문 HTML 차단(421 bytes 응답)으로 `Chae et al. (2025)` 자체가 특집호 소속인지까지는 직접 확인되지 않았으므로 본문·커버레터에서 *"특집호"* 언급 없이 일반 저널 논문으로 다룹니다.
   - **`Lee et al. (2021)`** (`10.1007/s12555-020-0654-8`): *Realtime Object-aware Monocular Depth Estimation in Onboard Systems*, *Int. J. Control Autom. Syst.*, vol. 19, no. 9, pp. 3179–3189, 2021 (S. Lee, C. Lee, H. Kim, and H. J. Kim). 희소 VO와 객체 탐지·추적을 결합한 온보드 경량 단안 깊이 추정 연구입니다.
   - **`Xue et al. (2023)`** (`10.1007/s12555-021-0930-2`): *Multiscale Feature Extraction Network for Real-time Semantic Segmentation of Road Scenes On the Autonomous Robot*, *Int. J. Control Autom. Syst.*, vol. 21, no. 6, pp. 1993–2003, 2023 (J. Xue, Y. Dai, Y. Wang, and A. Qu). 도로/거리 장면 대상 65.5 FPS 실시간 시맨틱 세그멘테이션 연구입니다.
3. **`§6 Limitations and future work` 문법 오류 (`main.tex` L423)**
   - 현행: `Surveyed lens, range, and endpoint ground truth, along with raw wheel-joint telemetry, remain needed...`
   - `, along with ...` 삽입구는 주어 수일치에 영향을 주지 않으므로 단수 주어(`ground truth`)와 복수 동사(`remain`)가 충돌합니다. `ground truth and raw wheel-joint telemetry remain needed...`로 고치면 자연스럽게 복수 주어로 일치합니다.

---

## 2. 반영 방식 비교 및 시뮬레이션 실측 (`df69909` 기반 `pdflatex` 3회)

`IJCAS_draft_source.zip`을 임시 디렉터리에 풀어 각 방안을 실제 3회 컴파일한 결과입니다.

| 방안 | 변경 내용 | 총량 / 쪽수 | `Overfull` / `UNDEF` | `p. 1–9`, `p. 11` 배치 | `p. 10` 우단 하단 (`515.51 pt` 기준) | 장단점 |
| --- | --- | --- | --- | --- | --- | --- |
| **방안 A (1순위 권장)** | `[15]` 1:1 교체 (`choi2026costmap` → `chae2025timeaware`) + `§6` 수일치 | 24편 / **11쪽** | `0` / `0` | **완전 동일** (`0.00 pt` 편차, `Table 1` `p. 4` 유지) | `526.47 pt` (여유 ~`192 pt`) | 번호(`[1]`–`[24]`)·줄 수 불변, 커버레터(`all 24 references`) 수정 불필요. 단, `choi2026costmap`(camera–LiDAR Nav2) 제외됨 |
| **방안 B (순수 추가)** | `chae2025timeaware`(+ 선택 시 `xue2023multiscale`) 순수 추가 + `§6` 수일치 | 25~26편 / **11쪽** | `0` / `0` | `Chae+Xue` 26편 시에도 float 유지 (`p. 8` `L_bot` `0.25 pt` 미세 이동) | 26편 기준 `607.17 pt` (여유 ~`112 pt`) | 기존 `choi2026costmap` 보존 가능. 단, `[15]` 이후 번호가 밀리고 `cover_letter_draft.md`·체크리스트 동시 수정 필요 |
| **방안 C (2편 교체)** | `[14]`(`lee2021realtime`) + `[15]`(`chae2025timeaware`) 1:1 동시 교체 + `§6` 수일치 | 24편 / **11쪽** | `0` / `0` | **완전 동일** (`0.00 pt` 편차, `Table 1` `p. 4` 유지) | `500.57 pt` (여유 ~`218 pt`) | IJCAS 본지 2편 확보 및 24편 유지. 단, 2025년 MDE 제어 논문(`[14]`)이 2021년 논문으로 대체됨 |

- **최종 추천**: 저널 맥락 보강, 레이아웃 안정성(`p. 1–9`, `p. 11` 무변동), 커버레터 정합성 유지 면에서 **방안 A (`[15]` 1:1 교체 + `§6` 문법 수정)**가 가장 깔끔합니다. 기존 `choi2026costmap`을 반드시 남기고 싶을 때만 **방안 B**로 진행합니다.

---

## 3. 적용 코드 명세 (`main.tex`)

### 3-1. `[15]` 1:1 교체 (방안 A 핵심)

- **`§2 Costmap integration` 본문**
  - **Before**:
    ```latex
    Choi et al.\ fused camera detections with 2D LiDAR in the Nav2 obstacle layer \cite{choi2026costmap}, and Lim et al.
    ```
  - **After**:
    ```latex
    Chae et al.\ introduced a time-aware ROS~2 costmap for smoother AMR navigation \cite{chae2025timeaware}, and Lim et al.
    ```
    *(원 논문 제목의 표현 `smoother ... AMR navigation`에 맞췄으며, 위 시뮬레이션에서 `p. 1–9`/`p. 11` 좌표 `0.00 pt` 변동 및 `Overfull = 0` 검증 완료)*
- **`\begin{reference}` `[15]` 자리**
  - **Before**:
    ```latex
    \bibitem{choi2026costmap} \doi{W. Choi, J. H. Bong, and S. Jeong, ``Human-aware costmap generation using camera--LiDAR fusion for mobile robot navigation,'' \textit{Sensors}, vol. 26, no. 21, p. 7046, 2026.}{10.3390/s26217046}
    ```
  - **After**:
    ```latex
    \bibitem{chae2025timeaware} \doi{J. Chae, H. Seo, S. Lee, and K.-J. Park, ``Time-aware costmap for smoother and less disruptive AMR navigation with ROS 2,'' \textit{Int. J. Control Autom. Syst.}, vol. 23, no. 12, pp. 3587--3598, 2025.}{10.1007/s12555-025-0558-8}
    ```

### 3-2. `[14]` 1:1 교체 (방안 C 선택 시에만 추가 적용)

- **`§2 Monocular depth estimation for navigation` 본문**
  - **Before**:
    ```latex
    Recent robot pipelines compared monocular free-space density against RGB-D localization \cite{lopes2025free} or coupled lightweight MDE with behavior-based control \cite{jalalnezhad2025avoidance}.
    ```
  - **After**:
    ```latex
    Robot navigation pipelines have compared monocular free-space density against RGB-D localization \cite{lopes2025free} or deployed object-aware MDE on onboard systems \cite{lee2021realtime}.
    ```
- **`\begin{reference}` `[14]` 자리**
  - **Before**:
    ```latex
    \bibitem{jalalnezhad2025avoidance} \doi{M. Jalalnezhad, B. T. Sayed, Y. Alotaibi, H. K. Al-Mohair, A. K. Kareem, A. Adel, R. H. Khaddour, M. K. Sharma, A. I. Alanssari, and K. A. L. Attabi, ``Real-time vision-based obstacle avoidance for mobile robots using lightweight monocular depth estimation and behavior-driven control,'' \textit{J. Braz. Soc. Mech. Sci. Eng.}, vol. 47, no. 12, p. 668, 2025.}{10.1007/s40430-025-06053-3}
    ```
  - **After**:
    ```latex
    \bibitem{lee2021realtime} \doi{S. Lee, C. Lee, H. Kim, and H. J. Kim, ``Realtime object-aware monocular depth estimation in onboard systems,'' \textit{Int. J. Control Autom. Syst.}, vol. 19, no. 9, pp. 3179--3189, 2021.}{10.1007/s12555-020-0654-8}
    ```

### 3-3. `§6 Limitations and future work` 문법 수정 (공통 적용)

- **Before (`L423`)**:
  ```latex
  Surveyed lens, range, and endpoint ground truth, along with raw wheel-joint telemetry, remain needed
  ```
- **After**:
  ```latex
  Surveyed lens, range, and endpoint ground truth and raw wheel-joint telemetry remain needed
  ```

---

## 4. `초안_12` 실행 및 배포 절차

1. **방안 선택 확정**: 방안 A(`[15]` 단독 교체), 방안 B(순수 추가 25~26편), 방안 C(`[14]`+`[15]` 교체) 중 하나를 확정.
2. **원고 빌드 및 패키징**:
   - `paper/ijcas-2026-12`에서 `main.tex` 수정 후 `pdflatex` 3회 및 `build_manuscript.sh` 실행(`V-lidar_IJCAS_초안_12.pdf`, `IJCAS_draft_source.zip` 생성, 기존 `초안_11.pdf` 대체).
   - **회귀 검증**: 총 11쪽, `Overfull \hbox = 0`, `UNDEF = 0`, `Type 3 = 0`, `unemb = 0`, `Table 1` `p. 4` 유지, `[1]`–`[24]`(방안 B는 `[1]`–`[25/26]`) 첫 등장 순서와 `\bibitem` 순서 1:1 일치 확인.
3. **문서 동기화 및 배포**:
   - `IJCAS_submission_checklist.md` 버전을 `초안_12`로 갱신(방안 B 선택 시 `cover_letter_draft.md`의 `"all 24 references"` 및 체크리스트 참고문헌 수량도 함께 갱신).
   - `paper/ijcas-2026-12` 커밋·푸시 후 Google Drive `IJCAS_V-LiDAR/` 내 `V-lidar_IJCAS_초안_12.pdf`, `main.tex`, `IJCAS_draft_source.zip`, `IJCAS_submission_checklist.md`(및 변경 시 `cover_letter_draft.md`) 갱신 및 구버전 `초안_11.pdf` 정리.
   - *(포털 제출 직전 잔여 확인)* `cover_letter_draft.md` 마지막 `[PENDING COAUTHOR APPROVAL: ...]` 블록 교체 및 `Use of AI-Assisted Tools` 실제 도구명 확정 여부 최종 점검.
