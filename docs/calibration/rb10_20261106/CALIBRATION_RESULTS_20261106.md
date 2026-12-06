# 2026-11-06 카메라 캘리브레이션 결과

기존 측정·평가 JSON을 2026-11-30에 정리했다. 이번 정리에서는 재측정하거나 보정값을 수정하지 않았다.

## 최종 구성

- 로봇: RB10. 실기 기준 `World == link0`.
- Eye-in-hand: 손목의 D405, ChArUco + PARK로 optical → tcp 변환 추정.
- Eye-to-hand: 외부 고정 ZED, 위 D405 보정값과 두 카메라의 공통 AprilTag 관측을 연결해 ZED optical → link0 변환 추정.
- D405의 AprilTag 기반 hand-eye도 계산·비교했으나 최종 선택은 ChArUco/PARK.
- 최종 세션: `session_20261106_fixed_base`. 보정용 10개 자세, 계산에서 제외한 별도 검증 2개 자세.
- 최종 선택 파일 생성: 2026-11-06 14:26:39 KST. `selection=user_accepted_measured_calibration`.

## 잔차 비교

다음 수치는 고정 타깃/카메라 추정값의 일관성 잔차이며 외부 계측 기준 절대 정확도가 아니다.

| 구분 | 보정 위치 잔차 평균 | 보정 위치 잔차 최대 | 보정 회전 잔차 최대 | 별도 검증 위치 잔차 1 / 2 | 별도 검증 회전 잔차 1 / 2 |
|---|---:|---:|---:|---:|---:|
| D405 ChArUco/PARK — 최종 선택 | 1.781 mm | 4.662 mm | 0.576° | 1.498 / 1.457 mm | 0.111 / 0.241° |
| D405 AprilTag/PARK — 비교 후보 | 1.862 mm | 3.328 mm | 0.729° | 1.941 / 1.385 mm | 0.243 / 0.518° |
| ZED AprilTag + ChArUco D405 기준 — 최종 선택 | 7.945 mm | 11.865 mm | 0.634° | 4.641 / 12.087 mm | 0.179 / 0.600° |

ChArUco는 AprilTag보다 보정 위치 최대 잔차가 작지는 않지만, 한 샘플씩 제외하고 재계산했을 때 변환의 위치 변화 최대가 3.259 mm로 AprilTag의 18.852 mm보다 작았다. 별도 검증 회전 잔차도 두 자세 모두 작았다. 이는 ChArUco 선택을 뒷받침하는 기록상의 근거다.

PARK 외 HORAUD, ANDREFF, DANIILIDIS도 비교했다. ChArUco/HORAUD의 보정 잔차는 평균 1.779 mm, 최대 4.663 mm로 PARK와 거의 같았다.

## 최종 변환값

`p_target = R × p_source + t`. 아래 translation은 mm로 환산했으며, 원본 JSON 단위는 m이다. quaternion 순서는 x, y, z, w.

| 항목 | D405 optical → tcp | ZED optical → link0 (= World) |
|---|---|---|
| translation [mm] | [10.779954, -76.939900, 68.705032] | [-362.293297, 514.519985, 938.390969] |
| quaternion [x,y,z,w] | [0.009979075, -0.694079032, 0.719829165, -0.000830033] | [-0.370422259, 0.600286387, -0.593453646, 0.387629171] |
| 원본 변환 키 | `T_d405_optical_to_tcp` | `T_base_zed_optical` / `T_world_zed_optical` |

- ChArUco: 5 × 7칸, 한 칸 30 mm, 마커 22 mm, `DICT_5X5_100`.
- AprilTag: `tag36h11`, ID 1, 크기 150 mm.
- Optical frame: `d405_color_optical_frame`, `zed_left_camera_frame_optical`.

## 초기 시도와 한계

초기 `session_20261106`의 10개 샘플 결과는 `candidate_not_applied`로 남아 있다. D405 ChArUco/PARK 잔차는 평균 20.539 mm / 최대 98.617 mm, AprilTag/PARK는 평균 17.229 mm / 최대 79.968 mm였다. 최종 `fixed_base` 세션에서는 위 표 수준으로 줄었다. 폴더명만으로 초기 문제의 원인을 확정하지 않는다.

최종 D405 ChArUco 변환은 URDF 명목 변환과 위치 25.021 mm, 회전 2.381° 차이가 있다. 위치 차이의 대부분은 z축 24.955 mm다. 이 차이는 명목값에 맞춰 보정하지 않고 측정값 그대로 유지했다. AprilTag 후보와 ChArUco 후보 사이에도 변환 차이 11.379 mm / 0.463°가 남아 있다.

ZED의 별도 검증 위치 잔차는 최대 12.087 mm이며 검증 자세는 2개뿐이다. 따라서 이 자료만으로 전체 작업 공간의 절대 정확도를 보장할 수 없다. 평가 파일의 ZED 태그 포즈 안정성 값은 거의 0이지만, 이를 절대 정확도나 독립적인 정밀도 측정으로 해석하지 않는다.

## 저장 및 적용 상태

`validation_summary.json`의 `evaluated_not_applied`와 `assessment_10.json`의 후보 상태는 평가 단계 기록이다. 이후 `selected_runtime`에 사용자 채택 결과가 저장됐다.

2026-11-30 확인 시 다음 두 런타임 파일은 `selected_runtime` 보관본과 바이트 단위로 일치했다.

- `/home/Minjea/sketch_robot_ws/d405_eyeinhand_charuco_calibration.json`
- `/home/Minjea/sketch_robot_ws/zed_d405_apriltag_calibration.json`

`selected_runtime_manifest.json`에는 파일 경로·이전값 백업 경로와 함께 `runtime_nodes_started=false`, `robot_commands_sent=false`가 기록되어 있다. 즉 파일 저장은 확인되지만 이 기록만으로 노드 실행 및 실제 동작 검증까지 완료했다고 말할 수는 없다.

## 원본 근거

모두 이 문서와 같은 폴더 아래에 있다.

- `session_20261106_fixed_base/selected_runtime/d405_eyeinhand_charuco_calibration.json`
- `session_20261106_fixed_base/selected_runtime/zed_d405_apriltag_calibration.json`
- `session_20261106_fixed_base/assessment_10.json`
- `session_20261106_fixed_base/validation_summary.json`
- `session_20261106_fixed_base/d405_model_comparison.json`
- `session_20261106_fixed_base/selected_runtime_manifest.json`
- `session_20261106/assessment_10.json`
