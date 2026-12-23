# ik_walk

ik_walk with ros2

#실행 방법

```
cd ~/colcon_ws
colcon build --packages-select ik_walk
source install/setup.bash
ros2 run ik_walk ik_walk
```

## ROBIT Placo 미리보기 (ROS 2 Jazzy)

기본 빌드에서는 꺼져 있습니다. 아래 명령은 기존 인터페이스 패키지가 빌드된
워크스페이스와 `src/humanoid_upper_body_export_description/.venv-placo`의
Placo 0.12.0 휠, Eigen3 헤더를 사용합니다. 휠과 동일한 v0.12.0 헤더를
사용하세요. 다른 경로는 CMake의 `PLACO_VENV`, `ROBIT_DESCRIPTION`으로 지정합니다.

```bash
cd ~/dohun_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
if [ ! -d /tmp/robit-placo-v0.12.0 ]; then
  git clone --depth 1 --branch v0.12.0 https://github.com/Rhoban/placo.git /tmp/robit-placo-v0.12.0
fi
colcon build --packages-select ik_walk --cmake-args \
  -DBUILD_PLACO_PREVIEW=ON -DPLACO_SOURCE=/tmp/robit-placo-v0.12.0
source install/local_setup.bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run ik_walk placo_preview
```

실행 시에도 휠과 원본 모델 디렉터리가 필요합니다. ROS 프로세스가
`urdf/humanoid_upper_body_export.urdf`의 메시 경로와 Placo 프레임 별칭을
임시 사본에 적용합니다. 별도 C++ 프로세스가 Placo로 2초 준비 구간과
첫 계획 전체를 계산합니다. 이로써 Fast DDS와 휠의 tinyxml2가 분리됩니다.
보행 설정은 현재 `walk.py` 기준으로 `preview/compute.cpp`에 고정되어 있습니다.

미리보기는 재계획 없이 0~9.450초를 5ms 간격으로 한 번 발행하고 종료합니다.
처음부터 기록하려면 같은 ROS 환경에서 구독자를 먼저 시작하세요.

| 토픽 | 메시지 | 내용 |
| --- | --- | --- |
| `/placo_preview/joint_states` | `sensor_msgs/msg/JointState` | 이름 오름차순 13개 관절의 position (rad) |
| `/placo_preview/poses` | `geometry_msgs/msg/PoseArray` | world 기준 FK 자세, 골반(base_link), 왼발(left_sole_link), 오른발(right_sole_link) 순서 |

두 메시지의 시각은 동일하며 위치는 m, 방향은 쿼터니언입니다. 실제 수신 간격은
OS 스케줄링과 DDS 전송에 따라 달라질 수 있습니다. 모터 명령은 발행하지 않습니다.
기존 빌드 캐시에서 옵션을 끄려면 `--cmake-args -DBUILD_PLACO_PREVIEW=OFF`를 사용하세요.

### 실물에서 Placo 첫 계획 1회 실행

두 터미널에서 Jazzy와 워크스페이스 환경을 로드하고 같은 로컬 ROS 도메인을
사용합니다. 로봇을 낙상 방지 지그로 지지하고 비상 전원 차단을 준비하세요.
드라이버 launch는 활성화 시 토크를 켭니다.

```bash
# 터미널 1
ros2 launch dynamixel_hardware_interface dynamixel_hardware.launch.py status_every:=1
# 터미널 2
ros2 run ik_walk placo_ready_pose --walk --apply
```

현재각과 첫 자세 목표각을 확인하고 `WALK`를 입력하면 첫 자세에 저속으로
접근합니다. 도달 확인 후 드라이버의 100 Hz 주기에 맞춰 10 ms마다 보행 목표를
전송합니다. 마지막 자세 도달 확인 후 종료합니다. 위치 피드백은 관절 추종만
확인하며 IMU 균형 보정은 적용하지 않습니다. 중단 시에도 드라이버는 마지막
목표와 토크를 유지할 수 있습니다. 로봇을 지지한 상태에서 다음 명령으로
토크를 해제합니다.

```bash
ros2 lifecycle set /dynamixel_hardware_interface deactivate
```

`--apply`를 생략하면 계획 정보와 첫 자세만 출력합니다.
