## Limo pro + RoArm m3 
Ubuntu-22.04 ROS2 Humble

### 1. 워크스페이스 생성 및 이동
mkdir -p ~/[워크스페이스 이름]/src

cd ~/[워크스페이스 이름]/src

### 2. 깃허브에서 소스 코드 다운로드
git clone [깃허브 주소]

### 3. 의존성 패키지 설치 (Limo 관련 패키지 등이 누락되지 않게 확인)
cd ..
rosdep update
rosdep install --from-paths src --ignore-src -r -y

### 4. 빌드 및 환경 설정
colcon build --symlink-install
source install/setup.bash
