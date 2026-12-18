# 빌드

| 의존성 | 버전 | 출처 |
|---|---|---|
| unitree_sdk2 | 2.0.0, commit `b7fec60` | github.com/unitreerobotics/unitree_sdk2 (CycloneDDS 포함) |
| ONNX Runtime | 1.22.0, CPU | github.com/microsoft/onnxruntime/releases/tag/v1.22.0 |
| yaml-cpp | 0.6.2 (Ubuntu 20.04), 0.8.0 | `libyaml-cpp-dev` |

ONNX Runtime 패키지는 아키텍처에 맞는 것을 받아 압축만 풉니다. 시스템에 설치하지 않습니다.

| 패키지 | SHA-256 |
|---|---|
| `onnxruntime-linux-aarch64-1.22.0.tgz` | `bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702` |

## Jetson (Ubuntu 20.04, GCC 9.4, CMake 3.16)

**아직 Jetson에서 빌드하지 않았습니다.** 라이브러리 파일을 분석해 확인한 내용은 다음과 같습니다.

| 라이브러리 (aarch64) | 요구하는 최고 버전 | Ubuntu 20.04 |
|---|---|---|
| `libonnxruntime.so.1.22.0` | GLIBC 2.27, GLIBCXX 3.4.22 | GLIBC 2.31, GLIBCXX 3.4.28 |
| `libddsc.so`, `libddscxx.so` | GLIBC 2.17, GLIBCXX 3.4.26 | 같음 |
| `libunitree_sdk2.a` | GCC 9.4.0으로 빌드됨 | GCC 9.4.0 |

설치 전에 Jetson의 상태를 읽기 전용으로 확인합니다. 이 스크립트는 아무것도 설치하거나 바꾸지 않습니다.

```bash
ssh <사용자>@<jetson> 'bash -s' < tools/deploy/check_onboard_env.sh | tee jetson_env.txt
```

## ROS 2와 함께 쓸 때

ROS 2는 `LD_LIBRARY_PATH`에 다른 CycloneDDS를 넣습니다. 우리 프로그램은 실행 파일 안의 경로(RPATH)로 SDK의 DDS를 먼저 찾으므로 환경 변수를 바꿀 필요가 없습니다. `tests/test_libraries.sh`가 이를 확인합니다. 빌드 후 SDK2나 ONNX Runtime 폴더를 옮기면 다시 빌드해야 합니다. 직접 확인하려면:

```bash
ldd build/g1_ctrl | grep -E 'ddsc|onnx'
```

`CYCLONEDDS_URI`는 프로그램이 시작할 때 자기 프로세스에서만 지웁니다.

## 시험

`ctest`는 로봇 없이 실행됩니다. 일부 시험은 DDS 도메인 1과 `lo`를 사용하므로 시뮬레이터를 끄고 실행합니다. 정책 파일이 없으면 `test_policy`가 실패합니다. 학습 환경의 기록(`tests/data/o2_samples.bin`)이 없으면 `test_policy_reference`가 "Skipped"로 표시됩니다. 이 기록은 저장소에 공개하지 않습니다. 실제 정책을 쓰는 시간 측정은 `ctest`에 없고 따로 실행합니다: `timeout -k 5 150 build/tests/test_loopback timing`(약 80초).
