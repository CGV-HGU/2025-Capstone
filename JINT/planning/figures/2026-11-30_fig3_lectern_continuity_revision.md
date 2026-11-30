# JINT 그림 3(Fig. 3) – 5.9절(강대상·Fig. 11) 맥락 연결 수정안 (2026-11-30)

> **기준 커밋:** `d1aeabd` ([`JINT/manuscript/main.tex`](../../manuscript/main.tex))  
> **상태:** 초안 수정 가이드 문서 (기존 원고·그림 파일은 수정하지 않음)

---

## 1. 문제 진단: 왜 갑자기 강대상 사진이 나오는 것처럼 보이는가

현재 원고에서는 아카이브 57회(Table 1)까지 소개하는 **앞부분(4.1절 · Fig. 3)**과, 11/29–30 팔각정 세션을 다루는 **뒷부분(5.9절 · Fig. 11)** 사이의 장소·장애물 연결 고리가 비어 있습니다.

1. **장애물 시각 소개의 단절:**
   * [`main.tex#L165-L170`](../../manuscript/main.tex#L165-L170)의 **Fig. 3**([`site_views_archive.pdf`](../../manuscript/figures/site_views_archive.pdf))는 제목이 `Recorded settings`인데 `(a) Reference hall` (Box), `(b) Daylit bridge` (Bin), `(c) Reading room corridor` (Chair) **3종만 보여주고 바퀴 달린 강대상(`wheeled lectern`)이 없습니다.**
   * 같은 문단 끝([`main.tex#L163`](../../manuscript/main.tex#L163))에서 `wheeled lectern`을 처음 텍스트로 언급하면서도 `Fig.~\ref{fig:lectern-field}(a)--(b)`(Fig. 11) 예고 참조가 빠져 있어, 독자 입장에서는 19~21쪽 **5.9절 Fig. 11**에 가서야 강대상 사진이 처음 등장하는 느낌을 받습니다.
2. **동일 장소 명칭의 단절 (`Reference hall` vs `Palgakjeong Hall`):**
   * `Fig. 3(a)`와 `Table 1`(`main.tex#L219`)에서는 첫 번째 장소를 **`Reference hall` / `Hall`**이라고 부르는 반면, `4.1절` 끝과 `5.9절`([`main.tex#L435`](../../manuscript/main.tex#L435))·`Fig. 11`([`main.tex#L454`](../../manuscript/main.tex#L454))에서는 별도 설명 없이 **`Palgakjeong Hall`**이라고 부릅니다.
   * [`site_views_archive.pdf`](../../manuscript/figures/site_views_archive.pdf) `(a)`와 [`lectern_field.pdf`](../../manuscript/figures/lectern_field.pdf) `(b)`의 바닥 타일·계단 난간·원형 기둥을 보면 **실제로 같은 팔각정 홀 공간**인데, 원고에 "같은 홀"이라는 연결 문장이 없어 독자는 전혀 다른 4번째 장소가 후반에 갑자기 추가된 것으로 오해할 수 있습니다.

---

## 2. 수정 전 1가지 확인 사항

* **장소 동일성 확인:** `Fig. 3(a)`(9월 박스 셋업 사진의 홀)와 `Fig. 11(a)–(b)`(11/30 팔각정 강대상 홀)가 **실제로 같은 팔각정 홀 공간이 맞는지**만 최종 확인합니다. (아래 방안 A·B는 사진상 동일 홀임을 전제로 작성했으며, 다른 구역이라면 `"same building hall"` 또는 `"separate corridor section of the hall"`로 완화하면 됩니다.)

---

## 3. 수정 방안 A (권장 · 텍스트/캡션만 연결, 그림 재제작 불필요)

`Fig. 3`는 "아카이브 57회 3세션 설정"으로 역할을 고정하되, **4.1절·Fig. 3 캡션·5.9절·Fig. 11 캡션**에서 `Reference hall = Palgakjeong Hall`임을 밝히고 `Fig. 11(a)–(b)`를 앞부분에서 미리 연결해 주는 방식입니다. 페이지 수·그림 배치 변화가 거의 없어 가장 안전합니다.

### 수정 위치 1 — 4.1절 본문 (`main.tex#L163`)

* **Before:**
  ```latex
  In Palgakjeong Hall, a wide indoor passage with windows, two further sessions used a wheeled lectern. These comprised retained daylight runs on November~29, and four stationary placements and two observed starts on November~30.
  ```
* **After:**
  ```latex
  In the same hall (locally termed Palgakjeong Hall, Fig.~\ref{fig:site-views}(a)), a wide indoor passage with windows, two further sessions used a wheeled lectern (shown in Fig.~\ref{fig:lectern-field}(a)--(b)). These comprised retained daylight runs on November~29, and four stationary placements and two observed starts on November~30.
  ```
  *(해석: 4.1절 첫 등장 시점에 "Fig. 3(a)와 같은 홀(팔각정)" + "강대상 모습은 Fig. 11(a)–(b) 참조"를 한 번에 연결)*

### 수정 위치 2 — Fig. 3 캡션 (`main.tex#L168`)

* **Before:**
  ```latex
  \caption{Recorded settings. (a) Reference hall with a box in an earlier setup photograph. The photograph cannot be linked to an individual September run. (b) Forward camera frame from a bridge pilot with a bin. (c) Forward camera frame from corridor run 20 with a chair. Arrows identify the objects used in these examples}
  ```
* **After:**
  ```latex
  \caption{Recorded settings for the 57-run archive. (a) Reference hall (Palgakjeong Hall) with a box in an earlier setup photograph; later lectern tests in the same hall appear in Fig.~\ref{fig:lectern-field}. The photograph cannot be linked to an individual September run. (b) Forward camera frame from a bridge pilot with a bin. (c) Forward camera frame from corridor run 20 with a chair. Arrows identify the objects used in these examples}
  ```

### 수정 위치 3 — 5.9절 첫 문장 또는 제목 (`main.tex#L435-L437`)

* **Before:**
  ```latex
  \subsection{Range and passage at a wheeled lectern in Palgakjeong Hall}\label{sec:lectern}

  On November~29 Nav2 completed the forward 10~m goal in all 20 retained runs with the original model directory
  ```
* **After:**
  ```latex
  \subsection{Range and passage at a wheeled lectern in Palgakjeong Hall}\label{sec:lectern}

  Further tests returned to the reference hall (Palgakjeong Hall, Fig.~\ref{fig:site-views}(a)) using a wheeled lectern as the obstacle (Fig.~\ref{fig:lectern-field}(a)--(b)). On November~29 Nav2 completed the forward 10~m goal in all 20 retained runs with the original model directory
  ```

---

## 4. 수정 방안 B (그림 자체까지 손볼 경우 — 선택 사항)

만약 텍스트 연결만으로 부족하고 **앞부분 그림(`Fig. 3`) 안에서도 4종 장애물(`Box · Bin · Chair · Lectern`)을 전부 한눈에 보여주고 싶다면** 아래처럼 바꿀 수 있습니다.

1. **[`JINT/analysis/render_archive_figures.py`](../../analysis/render_archive_figures.py)**에서 `site_views_archive.pdf`를 **2×2 (4패널)**로 확장해 `(d) Palgakjeong Hall (lectern)` 패널(예: 11/30 정지 3 m 또는 11/29 주간 프레임)을 추가하고, 4.1절 본문에서 전체 장소·장애물을 한 번에 `(Fig.~\ref{fig:site-views})`로 묶어 소개합니다.
2. **중복 정리:** 이 경우 **Fig. 11**([`lectern_field.pdf`](../../manuscript/figures/lectern_field.pdf))의 `(b) Camera view`는 Fig. 3(d)와 겹치므로, Fig. 11은 `(a) Tape setup` + `(b) Two 10 m goals` 2패널로 축소하거나 역할을 줄자 배치/궤적 대조 전용으로 분리합니다.
3. **유의점:** 그림 재렌더링·캡션 재배치 및 `build_manuscript.sh` 재빌드가 필요하므로, 공저자 회람·마감 전 작업 범위에 따라 **방안 A(텍스트 연결)**와 **방안 B(4패널 개편)** 중 선택하면 됩니다.
