# Delto Gripper

<center><img src="https://cdn.imweb.me/thumbnail/20240102/cc620fcfefe42.png" style="width: 80%;"/></center>

<center><img src="https://cdn.imweb.me/thumbnail/20240102/4404e0bb0eae6.png" style="width: 80%;"/></center>

Delto Gripper ROS 2 패키지입니다.


참고: [Delto 3F Gripper](https://en.tesollo.com/DG-3F)

참고: [Delto 2F Gripper](https://en.tesollo.com/DG-2F)


## 빌드 상태

<table width="100%">
  <tr>
    <th>ROS Distro</th>
    <th>ROS2 (22.04)</th>
  </tr>
  <tr>
   <th> Branch </th>
   <th> Humble </th> 
  </tr>
</table>

## ⚠️ 주의: DG3FB (펌웨어 v2.3 이상)

DG3FB (Delto 3F Gripper B 타입) 펌웨어 버전 2.3 이상은 다른 통신 프로토콜을 사용하며 이 저장소와 호환되지 않습니다.

DG3FB (펌웨어 2.3+)의 경우 [DELTO\_M\_ROS2](https://github.com/Tesollo-Delto/DELTO_M_ROS2)를 사용하고 예제 스크립트 [dg3fb.py](https://github.com/Tesollo-Delto/DELTO_M_ROS2/blob/humble/dg_sdk_ros2_bridge/example/dg3fb.py)를 참고하세요.


## 저장소 내 패키지:

  - `delto_3f_description` - URDF, mesh 파일

  - `delto_3f_driver` - Delto Gripper 3F ROS2 드라이버

  - `delto_3f_moveit` - Delto Gripper용 MoveIt 설정 예제

  - `delto_2f_driver` - Delto Gripper 2F ROS2 드라이버

일부 물리적 측정값(PID Gain, 관성 등)이 정확하지 않을 수 있습니다. 완벽한 시뮬레이션이나 작동을 위해 조정이 필요할 수 있습니다.


## 시작하기

1. **ROS2 설치** 

- [ROS 2 Humble 설치 사이트](https://docs.ros.org/en/humble/Installation.html) 참고

  
2. **Gazebo Ign 설치**

- [Gazebo 설치 사이트](https://gazebosim.org/docs/latest/ros_installation) 참고
```
sudo apt-get install ros-humble-ros-gz
```

3. **MoveIt 설치**
```
sudo apt install ros-humble-moveit
```

4. **ROS2 Control 설치**
```
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers
```

5. **새 ROS2 워크스페이스 생성**:

  ```bash
  cd your_ros2_ws/src
  git clone https://github.com/Tesollo-Delto/DELTO_ROS2
  colcon build 
  ```

## Delto Gripper 사용법

드라이버 실행 (그리퍼의 IP와 포트 지정):
```bash
ros2 launch delto_3f_driver delto_3f_bringup.launch.py delto_ip:=169.254.186.72 delto_port:=10000
```

### ROS2 토픽

#### 발행 토픽 (Gripper → ROS2)

| 토픽 | 타입 | 설명 |
|------|------|------|
| `gripper/joint_states` | `sensor_msgs/JointState` | 현재 관절 위치 (12개) |
| `gripper/electric_current` | `std_msgs/Int16MultiArray` | 각 관절의 모터 전류 (12개 값) |
| `gripper/response/gain` | `std_msgs/Int16MultiArray` | PID 게인 응답 |
| `gripper/response/grasp_mode` | `std_msgs/Int32` | 현재 파지 모드 응답 |

#### 구독 토픽 (ROS2 → Gripper)

| 토픽 | 타입 | 설명 |
|------|------|------|
| `gripper/target_joint` | `std_msgs/Float32MultiArray` | 목표 관절 위치 (12개 값) |
| `gripper/grasp` | `std_msgs/Bool` | 파지 모드 활성화/비활성화 |
| `gripper/grasp_mode` | `std_msgs/Int32` | 파지 모드 설정 (1-6) |
| `gripper/fixed_joint` | `std_msgs/Int16MultiArray` | 고정 관절 위치 설정 |
| `gripper/write_register` | `std_msgs/Int16MultiArray` | 직접 Modbus 레지스터 쓰기 [주소, 값] |
| `gripper/request/gain` | `std_msgs/Int16MultiArray` | PID 게인 값 요청 |

#### 포즈 티칭 토픽

| 토픽 | 타입 | 설명 |
|------|------|------|
| `gripper/save_current_pose` | `std_msgs/Int32` | 현재 그리퍼 위치를 슬롯에 저장 (1-30) |
| `gripper/save_target_pose` | `std_msgs/Int32` | 목표 위치를 슬롯에 저장 (1-30) |
| `gripper/load_pose` | `std_msgs/Int32` | 저장된 포즈 불러오기 및 이동 (1-30) |

#### 제어 토픽

| 토픽 | 타입 | 설명 |
|------|------|------|
| `gripper/set_free` | `std_msgs/Bool` | 프리 모드 활성화/비활성화 (핸드 티칭) |
| `gripper/rom_write` | `std_msgs/Bool` | 설정을 EEPROM에 저장 |
| `gripper/moving_average_filter` | `std_msgs/Bool` | 이동 평균 필터 활성화/비활성화 |
| `gripper/set_step` | `std_msgs/Int32` | 모션 스텝 값 설정 |
| `gripper/set_grasp_torque` | `std_msgs/Int32` | 파지 토크 설정 (0-200) [0.1 N] |
| `gripper/set_io_low_torque` | `std_msgs/Int32` | IO 로우 토크 임계값 설정 |
| `gripper/set_io_high_torque` | `std_msgs/Int32` | IO 하이 토크 임계값 설정 |
| `gripper/set_coil` | `std_msgs/Int16MultiArray` | 일반 코일 제어 [주소, 값(0/1)] |

#### 네트워크 설정 토픽

| 토픽 | 타입 | 설명 |
|------|------|------|
| `gripper/set_ip` | `std_msgs/String` | 그리퍼 IP 주소 설정 (예: "192.168.1.100") |
| `gripper/set_subnet_mask` | `std_msgs/String` | 서브넷 마스크 설정 (예: "255.255.255.0") |
| `gripper/set_gateway` | `std_msgs/String` | 게이트웨이 주소 설정 |

#### 액션 서버

| 액션 | 타입 | 설명 |
|------|------|------|
| `delto_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | MoveIt 연동을 위한 관절 궤적 액션 |

### 예제: 포즈 티칭 워크플로우

```bash
# 터미널 1: 드라이버 시작
ros2 launch delto_3f_driver delto_3f_bringup.launch.py

# 터미널 2: 핸드 티칭을 위해 프리 모드 활성화
ros2 topic pub --once /gripper/set_free std_msgs/Bool "data: true"

# 손으로 그리퍼를 원하는 위치로 이동...

# 현재 위치를 슬롯 1에 저장
ros2 topic pub --once /gripper/save_current_pose std_msgs/Int32 "data: 1"

# 프리 모드 비활성화
ros2 topic pub --once /gripper/set_free std_msgs/Bool "data: false"

# EEPROM에 저장 (영구 저장)
ros2 topic pub --once /gripper/rom_write std_msgs/Bool "data: true"

# 나중에 저장된 포즈 불러오기
ros2 topic pub --once /gripper/load_pose std_msgs/Int32 "data: 1"
```

### 포즈 티칭 스크립트 사용

키보드로 편리하게 포즈 티칭을 할 수 있는 스크립트:
```bash
ros2 run delto_3f_driver pose_teaching_example.py
```

키보드 조작법:
- `f`: 프리 모드 ON (핸드 티칭 활성화)
- `l`: 프리 모드 OFF (핸드 티칭 비활성화)
- `p`: 현재 관절 위치 출력
- `c`: 현재 위치를 포즈로 저장 (1-30)
- `t`: 타겟 위치를 포즈로 저장 (1-30)
- `r`: 저장된 포즈 불러오기 (1-30)
- `s`: 시작 포즈 설정 (1-30)
- `w`: EEPROM에 저장 (영구 저장)
- `h`: 도움말
- `q` 또는 `ESC`: 종료

- 상세 정보: [Delto Driver](https://github.com/Tesollo-Delto/DELTO_ROS2/tree/main/delto_3f_driver)


[![DG3F](https://img.youtube.com/vi/cFbdHVstmg4/0.jpg)](https://www.youtube.com/watch?v=cFbdHVstmg4)

  
## Delto Gripper를 로봇 암과 연결하기

**그리퍼 URDF 파일을 로봇 암과 연결하기**

새로운 조인트 생성 (robot_arm_end_link - gripper_base_link)


**예제: Delto와 로봇 암 연결 (Universal Robot)**

```xacro

...

</joint>
  <joint name="ee_joint" type="fixed">
    <origin rpy="0 1.57 0" xyz="0 0 0"/>
    <parent link="wrist_3_link"/>
    <child link="delto_base_link"/>
    <!-- <axis xyz="0.0 1.0 0.0"/> -->
 </joint>
 
 ...
  
```

## Delto Gripper 시각화

```bash
ros2 launch delto_description dg3f_display.launch.py
```

```bash
ros2 launch delto_description dg2f_display.launch.py
```

```bash
ros2 launch delto_3f_driver delto_3f_bringup.launch.py delto_ip:=192.168.0.100 delto_port:=502
```

## 기능 요청 및 버그 리포트

기능 요청, 수정 제안, 또는 버그를 발견하셨다면 GitHub에서 이슈를 생성하거나 support@tesollo.com으로 연락해 주세요.
