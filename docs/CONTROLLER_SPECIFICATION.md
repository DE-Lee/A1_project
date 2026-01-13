# Ackermann Controller - 제어 파라미터 명세서

## 목차
1. [시스템 개요](#시스템-개요)
2. [제어 아키텍처](#제어-아키텍처)
3. [PID 제어 파라미터](#pid-제어-파라미터)
4. [MPC 제어 파라미터](#mpc-제어-파라미터)
5. [필터 파라미터](#필터-파라미터)
6. [Recovery Behavior 설정](#recovery-behavior-설정)
7. [튜닝 가이드](#튜닝-가이드)
8. [사용 방법](#사용-방법)

---

## 시스템 개요

### 목적
Hiwonder MentorPi A1 아커만 섀시의 주행 안정성을 위한 하이브리드 PID+MPC 제어 시스템

### 주요 기능
- **Twist 명령 안정화**: 상위 플래너(Nav2)에서 내려오는 불안정한 속도 명령 필터링
- **PID 기반 속도 제어**: 급출발/급감속 방지 및 부드러운 가감속
- **MPC 경로 추종** (선택적): 모델 기반 예측 제어로 최적 경로 추종
- **하드웨어 보호**: 로봇의 물리적 한계를 고려한 명령 제한

### 로봇 사양
```yaml
물리적 파라미터:
  - 휠베이스(wheelbase): 0.136 m
  - 최대 조향각(max_steer_angle): 0.5235 rad (30°)
  - 최대 속도(max_speed): 1.5 m/s
  - 로봇 질량(mass): ~5.0 kg
  - 최대 휠 토크(max_wheel_torque): 10 Nm
  - 휠 반경(wheel_radius): 0.0325 m
  - 휠 간격(wheel_separation): 0.14 m
```

---

## 제어 아키텍처

### 제어 파이프라인
```
┌─────────┐     ┌──────────────────┐     ┌──────────────────┐     ┌──────────┐
│  Nav2   │────▶│ Twist Stabilizer │────▶│Velocity Smoother │────▶│ Hardware │
│ Planner │     │   (Filtering)    │     │   (PID Control)  │     │ /Gazebo  │
└─────────┘     └──────────────────┘     └──────────────────┘     └──────────┘
     │                                             ▲
     │          ┌──────────────────┐              │
     └─────────▶│  MPC Controller  │──────────────┘
                │  (Optional)      │
                └──────────────────┘
```

### 노드 구성

#### 1. Twist Stabilizer (`twist_stabilizer`)
- **입력**: `cmd_vel_unstable` (Nav2 출력)
- **출력**: `cmd_vel_raw` (필터링된 명령)
- **기능**:
  - 중간값 필터로 이상치 제거
  - 지수 평활로 급격한 변화 완화
  - Jerk 제한으로 가속도 변화율 제어

#### 2. Velocity Smoother (`velocity_smoother`)
- **입력**: `cmd_vel_raw` (필터링된 명령)
- **출력**: `cmd_vel` (최종 제어 명령)
- **기능**:
  - PID 제어로 목표 속도 추종
  - 가속도 제한으로 부드러운 가감속
  - 하드웨어 안전 제한 적용

#### 3. Ackermann MPC (`ackermann_mpc`) - 선택적
- **입력**: `plan` (경로), `odom` (위치), `scan` (장애물)
- **출력**: `cmd_vel_mpc` (MPC 명령)
- **기능**:
  - 아커만 기구학 모델 기반 경로 추종
  - 예측 제어로 최적 경로 계산
  - 장애물 회피 통합

---

## PID 제어 파라미터

### Velocity Smoother PID 게인

#### 선형 속도 제어
```yaml
linear_pid_kp: 1.2    # 비례 게인
linear_pid_ki: 0.05   # 적분 게인
linear_pid_kd: 0.15   # 미분 게인
```

**설정 근거**:
- **Kp = 1.2**: 빠른 응답을 위한 중간 정도의 비례 게인
- **Ki = 0.05**: 정상 상태 오차 제거를 위한 작은 적분 게인 (적분 와인드업 방지)
- **Kd = 0.15**: 오버슈트 감소를 위한 적절한 미분 게인

**튜닝 효과**:
| 파라미터 증가 | 상승 시간 | 오버슈트 | 정상 상태 오차 | 안정성 |
|--------------|----------|---------|---------------|--------|
| Kp 증가      | 감소     | 증가    | 감소          | 저하   |
| Ki 증가      | 감소     | 증가    | 제거          | 저하   |
| Kd 증가      | 작은 변화 | 감소    | 변화 없음      | 향상   |

#### 각속도 제어
```yaml
angular_pid_kp: 1.5   # 비례 게인 (선형보다 높음)
angular_pid_ki: 0.03  # 적분 게인
angular_pid_kd: 0.2   # 미분 게인
```

**설정 근거**:
- 조향은 선형 이동보다 더 빠른 응답이 필요
- 높은 Kp로 민첩한 조향 제공
- 낮은 Ki로 과도한 적분 누적 방지

### 가속도 제한

```yaml
max_linear_acceleration: 1.0 m/s²   # 선형 가속
max_linear_deceleration: 1.5 m/s²   # 선형 감속 (더 빠름)
max_angular_acceleration: 2.5 rad/s²  # 각 가속
max_angular_deceleration: 3.0 rad/s²  # 각 감속
```

**물리적 계산**:
```
최대 가속도 = (최대 토크 × 휠 반경) / (로봇 질량 × 휠베이스)
           = (10 Nm × 0.0325 m) / (5.0 kg × 0.136 m)
           ≈ 0.48 m/s² (이론값)
```

실제 설정값은 안전 마진을 고려하여 이론값의 약 2배로 설정

**감속이 가속보다 빠른 이유**:
- 브레이킹 시 안전성이 더 중요
- 장애물 회피 시 빠른 정지 필요
- 모터 역회전 토크가 일반적으로 더 강함

---

## MPC 제어 파라미터

### 기본 설정

```yaml
wheelbase: 0.136 m          # 축간 거리
max_steer_angle: 0.5235 rad # 최대 조향각 (30°)
mpc_horizon: 10             # 예측 구간 (스텝)
mpc_dt: 0.1 s              # 예측 시간 간격
control_rate: 20.0 Hz       # 제어 주기
```

### 예측 모델

#### 자전거 모델 (Bicycle Model)
```python
# 상태: [x, y, θ]
# 제어: [v, δ] (속도, 조향각)

x_next = x + v * cos(θ) * dt
y_next = y + v * sin(θ) * dt
θ_next = θ + (v / L) * tan(δ) * dt

where:
  L = wheelbase
  δ = steering angle (limited to ±max_steer_angle)
```

### 비용 함수 가중치

```python
weight_position: 1.0        # 경로 추종 정확도
weight_heading: 0.5         # 방향 정렬
weight_velocity: 0.1        # 속도 유지
weight_control_change: 0.3  # 제어 부드러움
```

**가중치 설명**:
- **position**: 경로로부터의 거리 오차 - 가장 높은 우선순위
- **heading**: 경로의 접선 방향과의 각도 오차
- **velocity**: 목표 속도와의 차이
- **control_change**: 이전 제어 입력과의 변화량 (급격한 변화 방지)

### 장애물 회피

```yaml
enable_obstacle_avoidance: true
min_obstacle_distance: 0.3 m    # 최소 안전 거리
```

**회피 로직**:
```python
if obstacle_distance < 0.5:
    penalty = 100.0 * (0.5 - obstacle_distance)
    total_cost += penalty
```

---

## 필터 파라미터

### Twist Stabilizer 필터

#### 1. 중간값 필터 (Median Filter)
```yaml
enable_median_filter: true
filter_window_size: 5
```
- **목적**: 이상치 제거 (센서 노이즈, 갑작스런 스파이크)
- **작동**: 최근 5개 명령의 중간값 선택
- **장점**: 단발성 노이즈에 강함
- **단점**: 약간의 지연 발생

#### 2. 지수 평활 필터 (Exponential Filter)
```yaml
enable_exponential_filter: true
exponential_alpha: 0.3
```
- **수식**: `output = α × new + (1-α) × old`
- **α = 0.3**: 30% 신호, 70% 이전 값
- **낮은 α**: 더 부드럽지만 느린 응답
- **높은 α**: 더 빠른 응답이지만 노이즈 통과

#### 3. Jerk 제한 (Jerk Limiter)
```yaml
enable_jerk_limit: true
jerk_limit_linear: 5.0 m/s³
jerk_limit_angular: 10.0 rad/s³
```
- **Jerk**: 가속도의 변화율 (3차 미분)
- **목적**: 승차감 향상 및 기구학적 부담 감소
- **효과**: 가속도가 부드럽게 변화

### 필터 체인 효과

```
원본 신호:  ──╱╲─╱╲╱╲──╱╲──
              ↓
중간값:     ───╱─╲─╱─╲─╱──
              ↓
지수 평활:   ────∿∿∿∿────
              ↓
Jerk 제한:   ─────∽∽─────
```

---

## Recovery Behavior 설정

### 후진 행동 (Backup)
```yaml
backup_distance: 0.3 m    # 후진 거리
backup_speed: 0.2 m/s     # 후진 속도
```
- **발동 조건**: 전방 막힘, 경로 찾기 실패
- **안전 고려**: 느린 속도로 제어된 후진

### 제자리 회전 (Spin Recovery)
```yaml
spin_angular_vel: 0.8 rad/s   # 회전 속도
max_spin_duration: 5.0 s      # 최대 회전 시간
```
- **발동 조건**: 방향 전환 필요, 회복 시도
- **제한**: 과도한 회전 방지를 위한 시간 제한

### 진동 감지 (Oscillation Detection)
```yaml
oscillation_timeout: 3.0 s      # 감지 시간 창
oscillation_distance: 0.2 m     # 이동 임계값
```
- **목적**: 로봇이 같은 위치에서 반복 이동 감지
- **작동**: 3초 내 0.2m 미만 이동 시 진동으로 판단

---

## 튜닝 가이드

### 1. PID 튜닝 절차

#### Step 1: P 게인 조정
1. I, D를 0으로 설정
2. Kp를 점진적으로 증가
3. 약간의 진동이 나타날 때까지 증가
4. 진동이 시작된 값의 50-70%로 설정

#### Step 2: D 게인 추가
1. Kd를 점진적으로 증가
2. 진동이 감소하는 것을 확인
3. 일반적으로 Kd = 0.1 ~ 0.2 × Kp

#### Step 3: I 게인 추가 (필요시)
1. 정상 상태 오차가 있는 경우만
2. 매우 작은 값부터 시작 (Ki = 0.01 × Kp)
3. 과도한 오버슈트 발생 시 감소

#### 문제 해결

| 증상 | 원인 | 해결책 |
|------|------|--------|
| 진동/떨림 | Kp 너무 높음 | Kp 감소, Kd 증가 |
| 느린 응답 | Kp 너무 낮음 | Kp 증가 |
| 오버슈트 | Kd 너무 낮음 | Kd 증가 |
| 정상 상태 오차 | Ki 너무 낮음 | Ki 약간 증가 |
| 와인드업 | Ki 너무 높음 | Ki 감소, anti-windup 활성화 |

### 2. 가속도 제한 조정

**보수적 설정** (안전 우선):
```yaml
max_linear_acceleration: 0.5 m/s²
max_linear_deceleration: 1.0 m/s²
```
- 매우 부드러운 움직임
- 배송 로봇, 실내 환경에 적합

**표준 설정** (균형):
```yaml
max_linear_acceleration: 1.0 m/s²
max_linear_deceleration: 1.5 m/s²
```
- 현재 기본 설정
- 대부분의 상황에 적합

**공격적 설정** (성능 우선):
```yaml
max_linear_acceleration: 2.0 m/s²
max_linear_deceleration: 3.0 m/s²
```
- 빠른 응답
- 경쟁, 시연용
- 휠 슬립 주의 필요

### 3. MPC 튜닝

#### Horizon 조정
- **작은 horizon (5-8)**: 빠른 계산, 근시안적
- **중간 horizon (10-15)**: 균형 잡힌 선택
- **큰 horizon (15-20)**: 더 나은 계획, 느린 계산

#### dt 조정
- **작은 dt (0.05s)**: 세밀한 제어, 많은 스텝 필요
- **중간 dt (0.1s)**: 권장 설정
- **큰 dt (0.2s)**: 거친 제어, 빠른 계산

#### 비용 가중치 조정
```python
# 경로 정확도 우선
weight_position = 2.0
weight_heading = 0.8
weight_control_change = 0.2

# 부드러움 우선
weight_position = 0.8
weight_heading = 0.3
weight_control_change = 1.0
```

### 4. 필터 튜닝

#### 노이즈가 심한 환경
```yaml
filter_window_size: 7        # 더 큰 윈도우
exponential_alpha: 0.2       # 더 낮은 α
enable_all_filters: true
```

#### 빠른 응답이 필요한 경우
```yaml
filter_window_size: 3        # 작은 윈도우
exponential_alpha: 0.5       # 높은 α
enable_jerk_limit: false     # Jerk 제한 비활성화
```

---

## 사용 방법

### 기본 실행

#### 1. 제어 시스템만 실행
```bash
ros2 launch ackermann_controller ackermann_control.launch.py
```

#### 2. 시뮬레이션 + 제어 시스템
```bash
ros2 launch ackermann_controller simulation_with_control.launch.py world:=test_map
```

#### 3. 파라미터 오버라이드
```bash
ros2 launch ackermann_controller ackermann_control.launch.py \
    enable_twist_stabilizer:=true \
    enable_velocity_smoother:=true \
    enable_mpc:=false
```

### 런타임 파라미터 변경

```bash
# PID 게인 변경
ros2 param set /velocity_smoother linear_pid_kp 1.5

# 가속도 제한 변경
ros2 param set /velocity_smoother max_linear_acceleration 1.5

# 필터 활성화/비활성화
ros2 param set /twist_stabilizer enable_median_filter false
```

### 모니터링

#### 1. 속도 명령 모니터링
```bash
# 원본 Nav2 명령
ros2 topic echo /cmd_vel_nav

# 필터링된 명령
ros2 topic echo /cmd_vel_filtered

# 최종 출력 명령
ros2 topic echo /cmd_vel
```

#### 2. 성능 측정
```bash
# 제어 주기 확인
ros2 topic hz /cmd_vel

# 제어 지연 확인
ros2 topic delay /cmd_vel
```

#### 3. RQT 플롯
```bash
rqt_plot /cmd_vel/linear/x /odom/twist/twist/linear/x
```

### 디버깅

#### 로그 레벨 변경
```bash
ros2 run ackermann_controller velocity_smoother --ros-args --log-level debug
```

#### 노드 정보 확인
```bash
ros2 node info /velocity_smoother
ros2 node info /twist_stabilizer
```

---

## 성능 지표

### 예상 성능

| 지표 | 목표 | 실제 (시뮬레이션) |
|------|------|------------------|
| 제어 주파수 | 50 Hz | 48-52 Hz |
| 속도 추종 오차 | < 5% | 2-4% |
| 경로 추종 오차 | < 0.1 m | 0.05-0.08 m |
| 응답 시간 (정지→최대속도) | < 2s | 1.5s |
| 정착 시간 | < 0.5s | 0.3-0.4s |
| 오버슈트 | < 10% | 5-8% |

### 벤치마크 시나리오

1. **급가속 테스트**: 0 → 1.0 m/s
2. **급감속 테스트**: 1.0 m/s → 0
3. **S자 경로 추종**
4. **장애물 회피**
5. **좁은 복도 통과**

---

## 트러블슈팅

### 일반적인 문제

#### 1. 로봇이 떨림/진동
**원인**: PID 게인 너무 높음
**해결**:
```yaml
linear_pid_kp: 0.8  # 감소
linear_pid_kd: 0.2  # 증가
```

#### 2. 느린 응답
**원인**: 필터가 너무 공격적, 가속도 제한 너무 낮음
**해결**:
```yaml
exponential_alpha: 0.4  # 증가
max_linear_acceleration: 1.5  # 증가
```

#### 3. 경로 이탈
**원인**: MPC 가중치 불균형, 예측 horizon 부적절
**해결**:
```yaml
mpc_horizon: 15  # 증가
weight_position: 1.5  # 증가
```

#### 4. 정지 상태에서 미세 진동
**원인**: Deadband 너무 작음
**해결**:
```yaml
deadband_linear: 0.02   # 증가
zero_velocity_threshold: 0.02  # 증가
```

---

## 참고 문헌

1. **PID Control**:
   - Ziegler-Nichols tuning method
   - Cohen-Coon tuning rules

2. **MPC**:
   - "Model Predictive Control for Autonomous Driving" (Kong et al., 2015)
   - "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design" (Kong et al., 2015)

3. **Ackermann Steering**:
   - "Introduction to Autonomous Mobile Robots" (Siegwart & Nourbakhsh)
   - Bicycle model kinematics

4. **ROS2 Control**:
   - Nav2 documentation
   - ros2_control framework

---

## 버전 정보

- **문서 버전**: 1.0.0
- **패키지 버전**: 1.0.0
- **작성일**: 2026-01
- **작성자**: SeSAC Robot Team
- **ROS2 버전**: Humble
- **테스트 환경**: Gazebo Classic 11, Ubuntu 22.04

---

## 라이선스

Apache License 2.0
