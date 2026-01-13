# Quick Start Guide - Ackermann Controller

## 5분 안에 시작하기

### 1. 빌드

```bash
cd ~/ros2_ws
colcon build --packages-select ackermann_controller
source install/setup.bash
```

### 2. 시뮬레이션 실행

```bash
# 터미널 1: Gazebo + 제어 시스템 시작
ros2 launch ackermann_controller simulation_with_control.launch.py world:=test_map
```

### 3. 로봇 제어 테스트

```bash
# 터미널 2: 키보드로 로봇 제어
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav
```

**키 설명**:
- `i`: 전진
- `,`: 후진
- `j`: 좌회전
- `l`: 우회전
- `k`: 정지
- `q/z`: 속도 증가/감소

### 4. 제어 성능 모니터링

```bash
# 터미널 3: 속도 명령 추적 시각화
rqt_plot /cmd_vel_nav/linear/x /cmd_vel/linear/x /odom/twist/twist/linear/x
```

**그래프 설명**:
- 빨강 (cmd_vel_nav): Nav2 원본 명령
- 초록 (cmd_vel): 필터링/스무딩 후 명령
- 파랑 (odom): 실제 로봇 속도

### 5. 파라미터 실시간 조정

```bash
# 터미널 4: PID 게인 조정
ros2 param set /velocity_smoother linear_pid_kp 1.5

# 가속도 제한 조정
ros2 param set /velocity_smoother max_linear_acceleration 1.5

# 필터 비활성화 (즉각 응답 테스트)
ros2 param set /twist_stabilizer enable_exponential_filter false
```

---

## 일반적인 사용 시나리오

### 시나리오 1: Nav2와 함께 사용

```bash
# 1단계: Gazebo 시작
ros2 launch mentorpia1_simulator gazebo_ackermann.launch.py world:=test_map

# 2단계: 제어 시스템 시작
ros2 launch ackermann_controller ackermann_control.launch.py

# 3단계: Nav2 시작
ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true \
    params_file:=your_nav2_params.yaml
```

**토픽 연결**:
```
Nav2 Controller → /cmd_vel_nav
                ↓
Twist Stabilizer → /cmd_vel_filtered
                ↓
Velocity Smoother → /cmd_vel
                ↓
Gazebo/Hardware
```

### 시나리오 2: MPC 경로 추종 테스트

```bash
# MPC 활성화하여 시작
ros2 launch ackermann_controller ackermann_control.launch.py \
    enable_mpc:=true \
    enable_twist_stabilizer:=false

# 경로 퍼블리시 (예시)
ros2 topic pub /plan nav_msgs/Path "..."
```

### 시나리오 3: 실제 로봇에서 사용

```bash
# 하드웨어 드라이버 시작 (로봇 제조사 제공)
ros2 launch mentorpi_bringup robot.launch.py

# 제어 시스템 시작 (시뮬레이션 시간 비활성화)
ros2 launch ackermann_controller ackermann_control.launch.py use_sim_time:=false
```

---

## 설정 프리셋

### 프리셋 1: 안전/보수적 (실내 배송 로봇)

`config/controller.yaml`에서:
```yaml
velocity_smoother:
  ros__parameters:
    max_linear_acceleration: 0.5
    max_linear_deceleration: 1.0
    linear_pid_kp: 1.0

twist_stabilizer:
  ros__parameters:
    exponential_alpha: 0.2
    jerk_limit_linear: 3.0
```

### 프리셋 2: 균형 (기본값)

현재 설정 그대로 사용

### 프리셋 3: 공격적 (데모/경쟁)

```yaml
velocity_smoother:
  ros__parameters:
    max_linear_acceleration: 2.0
    max_linear_deceleration: 3.0
    linear_pid_kp: 1.5
    linear_pid_kd: 0.25

twist_stabilizer:
  ros__parameters:
    exponential_alpha: 0.5
    jerk_limit_linear: 10.0
```

---

## 문제 해결 체크리스트

### ✓ 로봇이 움직이지 않음
```bash
# 1. 노드 실행 확인
ros2 node list | grep -E "(velocity_smoother|twist_stabilizer)"

# 2. 토픽 연결 확인
ros2 topic info /cmd_vel

# 3. 명령 수신 확인
ros2 topic echo /cmd_vel --once
```

### ✓ 로봇이 떨림
```bash
# PID 게인 감소
ros2 param set /velocity_smoother linear_pid_kp 0.8
ros2 param set /velocity_smoother angular_pid_kp 1.0
```

### ✓ 응답이 느림
```bash
# 가속도 증가
ros2 param set /velocity_smoother max_linear_acceleration 1.5

# 필터 완화
ros2 param set /twist_stabilizer exponential_alpha 0.4
```

### ✓ 경로 이탈
```bash
# 제어 주기 확인
ros2 topic hz /cmd_vel  # 목표: ~50 Hz

# Nav2 파라미터 확인
ros2 param get /controller_server controller_frequency
```

---

## 성능 벤치마크

### 테스트 1: 가속 성능
```bash
# 로봇에게 최대 속도 명령
ros2 topic pub --once /cmd_vel_nav geometry_msgs/Twist \
    "{linear: {x: 1.0}, angular: {z: 0.0}}"

# 예상 결과: ~1.5초 내 1.0 m/s 도달
```

### 테스트 2: 급정지
```bash
# 이동 중
ros2 topic pub --once /cmd_vel_nav geometry_msgs/Twist \
    "{linear: {x: 1.0}, angular: {z: 0.0}}"

# 5초 후 정지
ros2 topic pub --once /cmd_vel_nav geometry_msgs/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}"

# 예상 결과: ~0.7초 내 완전 정지
```

### 테스트 3: 경로 추종
```bash
# S자 경로 생성 및 실행 (Nav2 필요)
ros2 run nav2_simple_commander example_nav_to_pose.py
```

---

## 다음 단계

1. **[CONTROLLER_SPECIFICATION.md](CONTROLLER_SPECIFICATION.md)** 읽기
   - 상세한 파라미터 설명
   - 튜닝 가이드
   - 이론적 배경

2. **실제 환경에서 테스트**
   - 다양한 속도로 테스트
   - 좁은 공간 테스트
   - 장애물 회피 테스트

3. **파라미터 최적화**
   - 로봇의 특성에 맞게 튜닝
   - 벤치마크로 성능 측정
   - 결과 기록 및 비교

4. **Nav2 통합**
   - Nav2 설정 파일 수정
   - 코스트맵 파라미터 조정
   - 전체 자율주행 시스템 검증

---

## 유용한 명령어 모음

```bash
# 모든 제어 파라미터 확인
ros2 param list /velocity_smoother
ros2 param list /twist_stabilizer

# 특정 파라미터 값 확인
ros2 param get /velocity_smoother linear_pid_kp

# 노드 재시작 (파라미터 파일 변경 후)
ros2 lifecycle set /velocity_smoother shutdown
ros2 run ackermann_controller velocity_smoother

# 로그 레벨 변경 (디버깅)
ros2 run ackermann_controller velocity_smoother --ros-args --log-level debug

# 제어 토픽 리매핑 (필요시)
ros2 run ackermann_controller velocity_smoother --ros-args \
    -r cmd_vel_raw:=/my_cmd_vel_raw \
    -r cmd_vel:=/my_cmd_vel
```

---

**즐거운 로봇 제어 되세요!** 🤖

문제가 발생하면 [README.md](../README.md)의 Troubleshooting 섹션을 참조하세요.
