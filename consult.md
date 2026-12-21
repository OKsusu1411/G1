# 게임패드 터미널 로깅

## 결론

`g1_control/src/logger.cpp`에서 새로운 LowState를 수신할 때마다 게임패드의 버튼 16개, 원본 바이트 2·3, 양쪽 조이스틱의 X·Y축 및 L2 아날로그 값을 `printf`로 출력합니다.

## 로직

- `Io::read_gamepad()`에서 이미 각 버튼 비트를 디코딩하므로 `io.get_gamepad()`와 `button_columns`를 재사용합니다. 인덱스는 0부터 시작합니다.
- `wireless_remote()[2]`의 bit 0~7은 `r1`, `l1`, `start`, `select`, `r2`, `l2`, `f1`, `f2`이고, `[3]`의 bit 0~7은 `a`, `b`, `x`, `y`, `up`, `right`, `down`, `left`입니다. 원본 바이트는 16진수로, 개별 버튼은 눌림 `1`, 떼어짐 `0`으로 출력합니다.
- 왼쪽 스틱은 `lx`, `ly`, 오른쪽 스틱은 `rx`, `ry`이며 `l2` 아날로그 값까지 소수점 여섯 자리로 출력합니다.
- 기존 100ms 샘플링 주기에 맞춰 버튼마다 한 줄씩 출력합니다. 각 줄에 바이트 인덱스, 비트 번호, 버튼 이름, 눌림 상태를 표시하고 양쪽 스틱과 L2 아날로그 값도 개별 줄로 출력합니다. 한 샘플의 출력을 마치면 즉시 `stdout`을 flush합니다. 100ms보다 짧은 버튼 입력은 샘플 사이에 발생하면 누락될 수 있습니다.
- CSV 기록과 동일한 수신 스냅샷을 사용합니다.

## 코드

### `g1_control/src/logger.cpp` 125행 (`write_row()` 앞)

현재 수신된 원본 버튼 바이트, 디코딩된 16개 버튼 및 아날로그 값을 출력하는 함수를 추가합니다.

```cpp
// Print the raw button bytes, decoded buttons and analog axes.
void print_gamepad(const g1::Io& io) {
  const auto& bytes = io.get_low_state().wireless_remote();
  const g1::GamepadData& gamepad = io.get_gamepad();

  std::printf("\n[Gamepad] byte[2]=0x%02X byte[3]=0x%02X\n",
              static_cast<unsigned int>(bytes[2]),
              static_cast<unsigned int>(bytes[3]));
  for (std::size_t index = 0; index < gamepad.buttons.size(); ++index) {
    std::printf("  byte[%zu] bit[%zu] %-6s = %d\n",
                2 + index / 8, index % 8, button_columns[index],
                static_cast<int>(gamepad.buttons[index]));
  }
  std::printf("  Left stick  lx=%+.6f ly=%+.6f\n", gamepad.lx, gamepad.ly);
  std::printf("  Right stick rx=%+.6f ry=%+.6f\n", gamepad.rx, gamepad.ry);
  std::printf("  l2_axis = %+.6f\n", gamepad.l2);
  std::fflush(stdout);
}
```

### `g1_control/src/logger.cpp` 237~239행

`io.update()`가 새 LowState를 수신했을 때 CSV 기록과 함께 터미널 출력을 실행합니다.

```diff
       if (io.update()) {
         write_row(file, io, std::chrono::steady_clock::now());
+        print_gamepad(io);
       }
```

## 출력 예시

```text
[Gamepad] byte[2]=0x01 byte[3]=0x02
  byte[2] bit[0] r1     = 1
  byte[2] bit[1] l1     = 0
  byte[2] bit[2] start  = 0
  byte[2] bit[3] select = 0
  byte[2] bit[4] r2     = 0
  byte[2] bit[5] l2     = 0
  byte[2] bit[6] f1     = 0
  byte[2] bit[7] f2     = 0
  byte[3] bit[0] a      = 0
  byte[3] bit[1] b      = 1
  byte[3] bit[2] x      = 0
  byte[3] bit[3] y      = 0
  byte[3] bit[4] up     = 0
  byte[3] bit[5] right  = 0
  byte[3] bit[6] down   = 0
  byte[3] bit[7] left   = 0
  Left stick  lx=+0.250000 ly=-0.500000
  Right stick rx=+0.000000 ry=+0.750000
  l2_axis = +0.000000
```

## 검증

승인 후 `cmake --build build --target g1_control`로 컴파일을 확인합니다. 실물 게임패드 수신 검증은 로봇 및 게임패드가 연결된 환경이 필요합니다.
