# JINT 논문 초안 체크리스트

12월 현행 제출 순서와 회신 문안은 [투고 인계서](2026-12-01_handoff.md)에 있다. 아래에는 검증 근거와 선행 원고 이력을 보관한다.

[현재 투고 판단](../../README.md) · [투고 형식 초안 PDF](../../V-lidar초안_12.pdf) · [내부 검토본 PDF](JINT_author_review.pdf) · [LaTeX 원고](../../manuscript/main.tex) · [소스 ZIP](../../manuscript/JINT_draft_source.zip) · [커버레터 초안](cover_letter_draft.md)

현재 원고는 **기존 rosbag 분석, 동일 RGB 재생, 11월 28–29일 구름다리 보관본 20회의 실험자 사후 판정**을 연구 범위로 삼는다. 제출 전에는 기록의 출처·실행 설정·데이터 선언을 교신저자와 대조한다. 내부 검토본의 주황색 표시로 확인 위치를 찾을 수 있다.

## JINT 투고 형식 확인

| 항목 | 확인 내용 |
| --- | --- |
| 페이지 제한 | JINT 공개 투고 지침과 사전 제출 체크리스트에서 일반 연구논문의 최대 페이지 수를 찾지 못했다. 제출 포털에 로그인한 뒤 나타나는 입력 조건은 교신저자가 제출 시 확인한다. |
| 원고 양식 | JINT가 권장하는 Springer Nature 공통 `sn-jnl` 템플릿의 공식 ZIP과 저장소의 클래스·번호 인용 스타일이 일치한다. 공개된 출판 PDF에는 출판 단계의 조판이 적용된다. |
| 첫 페이지 | 분야 번호 (3), (6), (7), 저자별 이름과 소속, 황성수 교신저자의 이메일, MSC 분류 68T40·68T45를 넣었다. 저자 사진·약력은 일반 첫 페이지 필수 항목에 없다. 각 저자의 ORCID는 확인된 경우에 추가한다. |
| 초록·키워드 | 초록 150–250단어, 키워드 4–6개. 현재 초록은 200단어이며 키워드는 6개다. |
| 참고문헌·선언 | 본문은 대괄호 번호 인용을 사용한다. `Statements and Declarations`는 본문 끝(`References` 앞)에 연구비·이해충돌·자료 접근·AI 도구·저자 기여를 기재했다. 저자 기여와 이해충돌은 포털에도 입력한다. |
| 제출 파일 | 투고 형식 PDF와 편집 가능한 LaTeX 소스·그림·서지 파일을 준비한다. 소스 ZIP을 풀어 독립 컴파일을 확인한다. 논문 제목·저널·저자·소속·교신 이메일이 들어 있는 [보충 그림 PDF](../../analysis/evidence/ESM_1.pdf)와 [수치 근거 ZIP](../../analysis/evidence/ESM_2.zip)은 각각 Online Resource 1과 2로 올린다. |

[JINT 공식 투고 지침](https://link.springer.com/journal/10846/submission-guidelines) · [Springer 사전 제출 체크리스트](https://link.springer.com/pre-submission?journalId=10846) · [Springer LaTeX 안내](https://www.springernature.com/la/authors/campaigns/latex-author-support)

IJCAS 원고의 ORCID 4개를 공개 등록 이름과 대조하고, Hyunmo Kang의 공개 ORCID는 이름과 한동대 소속을 확인해 연결했으며, Minseok Lee는 본인 확인 번호를 반영해 6인 전원 제목 페이지에 연결했다. [Hyunwoo Gu](https://orcid.org/0009-0008-2779-648X) · [Gunmin Yoo](https://orcid.org/0009-0001-6453-8075) · [Hyunseo Lee](https://orcid.org/0009-0004-8217-7201) · [Hyunmo Kang](https://orcid.org/0009-0004-7846-649X) · [Minseok Lee](https://orcid.org/0009-0008-5641-2721) · [Sung Soo Hwang](https://orcid.org/0000-0002-0863-7503)

**12/10 초안 12 PDF 교정.** 첫 페이지에서 제목(`V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation`), 저자 6인 전원 ORCID 아이콘, 초록(199단어, 4스레드 누적 CPU 시간 비교), 키워드, 분야 번호 `(3), (6), (7)` 및 MSC 분류까지 1쪽에 완결 배치됨을 확인했다. 본문은 **19쪽, 그림 1–9, 표 1–9, 참고문헌 24편**과 보충자료 1·2(`ESM_1.pdf`, `ESM_2.zip`)로 구성되며, 참고문헌 `[8]`이 ICCAS 2026 `FrBT3.1` 프로그램으로 연결된다. 중복 투고 검토 결과 제어로봇시스템학회지(ICROS)는 V-LiDAR와 무관한 별도 논문이며, IJCAS(`JCAS-D-26-00860`) 및 IEEE Access(`Access-2026-51740`)는 모두 거절 종결로 블로커가 없다. [ICCAS 프로그램](https://ras.papercept.net/conferences/conferences/ICCAS2026/program/ICCAS2026_ContentListWeb_4.html#frbt3_01)

**저자 확인.** Methods에 AI가 수행한 표본 이미지 검토와 실험자가 제공한 구름다리 사후 통과 판정의 출처를 밝혔다. 공저자가 직접 확인한 이미지·수치의 범위와 근거를 대조한 뒤 최종 문구를 확정한다. 사사는 ICCAS 승인 문구를 반영했다. 공저자에게 이해충돌·동등 기여·최종본 승인을, 교신저자에게 보관 rosbag 제공 조건을 확인한다. [JINT 투고 지침](https://link.springer.com/journal/10846/submission-guidelines)

## 원고에 남은 항목

| 표시 | 원고 위치 | 완료 기준과 참고 자료 |
| --- | --- | --- |
| **R1 기록과 판정** | Experimental setup and evaluation metrics · Evaluation datasets and outcome metrics | 기준 홀 20회·구름다리 추적 20회·5열람실 보존 17개의 회차 번호와 결과표를 대조한다. 11/28–29 구름다리 20회는 시각과 모델이 일치한 별도 분모로 유지하고 통과 17회와 Nav2 완료 15회를 구분한다. Nav2 결과·odom 목표 접근·실제 도달의 근거를 구분한다. [기준 홀 분석](../../analysis/README.md#기존-원고-주행-결과의-재사용) · [5열람실 분석](../archive/2026-11-27_class5_review.md) |
| **R2 실차 설정** | System and method | 기록된 TF·카메라 보정·배포 모델 및 LUT·버전 자료와 본문을 맞춘다. 실행 설정이 확인되지 않는 회차는 출처가 확인된 참고 설정과 구분한다. [PC 스냅샷](../../analysis/evidence/robot_checkout_snapshot_2026-11-26.json) · [기록된 스캔 TF](../../analysis/evidence/scan_frame_transforms.csv) |
| **R3 학습 데이터** | Floor segmentation and obstacle-edge extraction | 배포 코드의 ID 0 설정은 복도·구름다리의 실제 기록 스캔과 재생 스캔을 대조했다. 원본 `data.yaml`이나 내보낸 데이터셋에서 출처·버전, 학습 라벨 정의, train/val/test 수를 확인한다. [체크포인트 메타데이터](../../../experiments/logs/pc_extracted/yolo11n_seg_checkpoint_meta.json) · [배포 클래스 검증](../../analysis/README.md#배포-클래스-검증) |
| **R4 결과와 해석** | Results · Discussion · Abstract · Conclusion | 구름다리 카트·5열람실 의자의 시각·스캔·코스트맵을 대조한다. 정체·복구의 사건 순서와 원인이 남은 사례를 구분한다. 초록과 결론을 각 세션의 지표에 맞춘다. [카트 기록](../archive/2026-11-27_bridge_review.md) · [의자 기록](../../analysis/evidence/class5_20_chair_scan.csv) |
| **R5 저자 선언** | Statements and Declarations | IEEE 원고의 저자 6명과 순서를 적용했고, 저자 6인 전원 ORCID를 연결했다. 교신저자는 황성수 교수님이며, 전원 동등 기여 문구를 넣었다. 사사 2026-ANCHOR-15-119와 이해충돌 없음 문구를 반영했다. 공저자가 최종본을 승인한다. [저자 정보 정리](authors.md) · [IEEE Access 원고](../../../paper/workspace/IEEE_Access/main.tex) |
| **R6 자료 공개** | Data availability | CPU 시간·스캔 갱신률·시간 필터의 수치 근거와 재계산 스크립트는 Online Resource 2에 있다. 원자료를 제공할 수 있는 범위와 접근 방식을 확인한다. 11/26 구름다리 파일럿 02는 기존 재생 수치·필터 배열이 남아 있고 현재 PC에서 원 bag을 찾지 못했다. [수치 근거 ZIP](../../analysis/evidence/ESM_2.zip) · [현재 rosbag 목록](../../analysis/evidence/rosbag_inventory.csv) |
| **R7 선행 발표·투고 상태** | Introduction · 커버레터 | ICCAS는 확인된 기술 프로그램을 인용했다. 커버레터에 ICCAS 발표와 이번 원고의 차이를 설명했다. IJCAS와 IEEE Access의 거절 종결 근거는 아래 내부 이력표에 있다. ICCAS 개별 proceedings 서지가 확인되면 인용을 갱신한다. [커버레터와 근거](#공저자-확인용) |

## 근거와 그림

- **환경과 회피.** Figure 3의 세 장소 사진과 구름다리 카트·통 및 5열람실 의자 기록을 사용한다. 5열람실 의자 아래 픽셀, 가상 스캔, 코스트맵의 대응을 새로 확인했다. [세 장소 그림](../../manuscript/figures/site_views_archive.pdf) · [의자 그림](../../manuscript/figures/class5_chair_scan.pdf)
- **정체와 복구.** 5열람실 20번에서 초기화 요청과 움직임 재개 시각을 대조했다. 19번의 정지 진단은 보고된 바퀴 위치와 odom이 함께 기록된 구간으로 제한한다. [복구 수치](../../analysis/evidence/class5_20_recovery_costmap.csv)
- **계산·필터.** 같은 영상에서 CPU 시간과 세 방법의 박스 접근 신호 순서를 비교하고, 필터 전후의 거리 변화·유효 전환·확인 지연을 보고한다. [수치 ZIP](../../analysis/evidence/ESM_2.zip)

## 제출 파일 확인

1. `JINT/`에서 `bash manuscript/build_manuscript.sh`로 초안 PDF, 공저자 검토 PDF, LaTeX 소스 ZIP을 다시 만든다.
2. 본문 인용, 그림·표 참조, 수치 ZIP 안의 CSV, 소스 ZIP 독립 컴파일 결과를 확인한다. 최종 투고 파일에는 투고 형식 PDF·소스 ZIP·두 보충자료·커버레터를 사용한다.
3. 교신저자는 연구비·이해충돌·원자료 접근 방법을 포함한 최종본에 대한 공저자 동의를 받아 커버레터를 마감한다.

## 공저자 확인용

| 선행 자료 | 확인한 상태 | JINT에서 공개할 관계 |
| --- | --- | --- |
| ICCAS 2026 FrBT3.1 | 2026-10-30 삿포로 구두 세션 프로그램에 저자 4명과 초록이 실려 있다. 공식 proceedings 페이지에는 2026-11-10 날짜의 배포본이 표시된다. 해당 논문의 개별 수록 파일·쪽수·DOI는 미확인이다. | 기존 단안 바닥 분할·LUT·Nav2 구성과 단일 복도 평가를 서론에서 프로그램 초록으로 인용한다. 개별 수록을 확인하면 서지를 갱신한다. [프로그램](https://ras.papercept.net/conferences/conferences/ICCAS2026/program/ICCAS2026_ContentListWeb_4.html#frbt3_01) · [Proceedings 페이지](https://sigongji.2026.iccas.org/Proceedings/HomeIF.asp) · [ICCAS–IJCAS 연계 안내](https://2026.iccas.org/iccas-news/?keyword=2026&mod=document&uid=1) |
| IJCAS 관련 원고 | 보관된 원고와 AE 의견 기록을 확인했고, 최종 처분은 거절(Reject)로 확인됐다. | 공유하는 바닥 투영과 초기 단일 복도 실험을 밝힌다. JINT의 분석 범위는 바퀴 odom 주행 기록의 스캔·경로·복구 분석과 필터 재생 실험이다. [IJCAS 보관 원고](../../../IJCAS/ICCAS/IJCAS_Manuscript.pdf) · [AE 의견 기록](../../../paper/review/09_IJCAS_Review_Priority_and_3D_LiDAR_Option_20261118.md) |
| IEEE Access `Access-2026-51740` | 2026-11-12 거절 통지에 재투고 불가가 명시돼 있다. | 단안 가상 스캔, 반사·플리커 처리, MiDaS·Depth Anything 비교는 관련 원고에도 있었다. JINT에서는 같은 영상에서 CPU 시간을 다시 측정했고, 같은 박스 영상의 방법별 접근 신호, 스캔 시각·필터 확인 지연·계획 회복, 기존 20회의 Nav2 클라이언트·서버 결과와 최종 odom 거리를 재분석했다. [IEEE Access 원고](../../../paper/workspace/IEEE_Access/main.tex) · [거절 통지](../../../paper/review/01_IEEE_Access_Decision_and_Raw_Reviews.md) |

JINT 지침은 같은 원고의 동시 심사를 제한하고 선행 연구를 확장할 때 재사용 범위를 밝히도록 안내한다. 공저자 전원이 최종본과 JINT 단독 투고에 동의한 뒤, 교신저자는 [커버레터](cover_letter_draft.md)에 실제 제출일과 아래 확인 문구를 넣는다.

> All authors have approved this version and agree to its exclusive submission to the Journal of Intelligent & Robotic Systems.

[JINT 투고 지침](https://link.springer.com/journal/10846/submission-guidelines#Ethical%20Responsibilities%20of%20Authors) · [Springer 커버레터 안내](https://support.springernature.com/en/support/solutions/articles/6000245674-cover-letter)
