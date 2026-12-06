# RB10 카메라 보정 기록 (2026-11-06)

2026-11-06 `session_20261106_fixed_base` 세션에서 사용자 채택한 보정값의 기록 사본이다.

| 파일 | 내용 |
|---|---|
| `d405_eyeinhand_charuco_calibration.json` | Eye-in-hand: 손목 D405, ChArUco + PARK, `T_d405_optical_to_tcp` |
| `zed_d405_apriltag_calibration.json` | Eye-to-hand: 고정 ZED, AprilTag + D405 기준, `T_world_zed_optical` (World == link0) |
| `CALIBRATION_RESULTS_20261106.md` | 잔차·방법 비교·한계 요약 |

- 이 폴더는 **기록용**이다. 런타임은 여전히 `~/sketch_robot_ws/` 루트의 같은 이름 파일을 읽으며,
  보정값은 기기별이므로 `scripts/export_runtime.py --calibration-only`로 따로 전달한다(`.gitignore` 참고).
- 적용하려면 해당 RB10 장비에서 두 JSON을 `~/sketch_robot_ws/`로 복사한다.
- 요약 문서의 "원본 근거" 경로(세션 샘플·평가 JSON)는 이 저장소에 포함되지 않았다.
- JSON 안의 `source_session`, `reference_calibration` 경로는 보정한 PC 기준 절대 경로다.
