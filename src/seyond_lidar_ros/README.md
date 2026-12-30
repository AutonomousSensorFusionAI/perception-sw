## 필요 환경 설치

sudo apt-get update

sudo apt-get install -y  libyaml-cpp-dev

git submodule update --init --recursive


## seyond_sdk 빌드
#### https://github.com/Seyond-Inc/seyond_ros_driver/blob/main/src/seyond_lidar_ros/README.md 참고

cd /home/wise/adsp_perception_lidar/src/seyond_lidar_ros/src/seyond_sdk/build

./build_unix.sh


## seyond_lidar_ros 빌드

cd /home/wise/adsp_perception_lidar

colcon build


## launch
ros2 launch seyond start_with_config_fl.py

ros2 launch seyond start_with_config_fr.py

ros2 launch seyond start_with_config_calib.py






## robin IP 변경

1. ATC PC 준비

2. seyond_lidar_ros/src/seyond_sdk/apps/tools/lidar_util 위치로 접속

3. ls → innovusion_lidar_util 파일 있는지 확인

4. chmod 777 innovusion_lidar_util

4. (default IP 확인) ./innovusion_lidar_util <lidar IP> get_network

    ./innovusion_lidar_util 192.168.0.131 get_network

    ./innovusion_lidar_util 192.168.0.132 get_network

5. (IP 변경) ./innovusion_lidar_util <lidar IP> set_network <바꿀 IP> <바꿀 netmask> <바꿀 gateway>

    ./innovusion_lidar_util 192.168.0.131 set_network 192.168.1.201 255.255.255.0 192.168.1.1

    ./innovusion_lidar_util 192.168.0.132 set_network 192.168.2.201 255.255.255.0 192.168.2.1

6. (라이다 재부팅) ./innovusion_lidar_util <lidar IP> soft_reboot

    ./innovusion_lidar_util 192.168.0.131 soft_reboot

    ./innovusion_lidar_util 192.168.0.132 soft_reboot

7. (IP 변경 확인) ./innovusion_lidar_util <lidar IP> get_network

    ./innovusion_lidar_util 192.168.1.201 get_network

    ./innovusion_lidar_util 192.168.2.201 get_network

8. 홈페이지 접속

    192.168.1.201:8675

    192.168.2.201:8675
