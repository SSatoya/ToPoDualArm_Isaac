# ToPoDualArm ROS 2

![RVizで両腕の軌道を実行したToPoDualArm](../media/moveit-both-arms.png)

## 環境構築

接続方式に合わせて設定してから起動します。

- **V-Sido**。PCの有線LANにIPアドレスを設定します。 [V-Sido接続方法](../v-sido.md)
- **U2D2**。Linuxホストで [U2D2の接続と設定](../u2d2.md) を行います。

### Dockerで起動する場合

Ubuntuのデスクトップから実行します。V-Sidoが既定です。U2D2を使う場合は `ros2/.env` に次の2行を設定します。

```dotenv
TOPOARM_BACKEND=u2d2
U2D2_DEVICE=/dev/u2d2-follower
```

個別の機体YAMLは `TOPOARM_CONFIG` で指定できます。RVizを別のターミナルから表示する場合は `DISPLAY` と `XAUTHORITY` も設定します。

```sh
git clone https://github.com/fuzzrobo/ToPoDualArm.git
cd ToPoDualArm/ros2
docker compose up -d
docker compose exec ros2 bash
```

`exec` で入ったら下の実機起動コマンドを実行します。既定はJazzyです。Humbleは `ROS_DISTRO=humble docker compose up -d`、更新後は `docker compose up -d --build` で起動します。コンテナの機体YAMLは `/workspace/config/hardware/follower.yaml` です。

### `ros2_ws/src` にクローンして起動する場合

UbuntuにROS 2 HumbleまたはJazzyをインストールしてから実行します。

```sh
source /opt/ros/jazzy/setup.bash  # Humbleでは jazzy を humble に変更
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
git clone https://github.com/fuzzrobo/ToPoDualArm.git src/ToPoDualArm
sudo apt update
sudo apt install build-essential cmake python3-rosdep python3-colcon-common-extensions
sudo rosdep init  # 初回のみ
rosdep update --rosdistro "$ROS_DISTRO"
rosdep install --from-paths src/ToPoDualArm/ros2 --ignore-src --rosdistro "$ROS_DISTRO" -y
colcon build --base-paths src/ToPoDualArm/ros2
source install/setup.bash
```

## 実機起動

Dockerでは次の2コマンドを順に実行します。パンチルトを使う場合は機体YAMLに `modules: [pan_tilt]` を指定します。

### Bringup

`/joint_states` で状態を受信し、`/joint_trajectory_controller/follow_joint_trajectory` で軌道を指定できます。

```sh
ros2 launch topoarm_bringup hardware.launch.py
```

### MoveIt

Bringupを起動したまま、別のターミナルから同じコンテナに `docker compose exec ros2 bash` で入り、次を実行します。

```sh
ros2 launch topoarm_moveit moveit.launch.py
```

Dockerを使わず直接起動する場合は、機体YAMLと接続方式を `config_file`・`backend` で指定します。実機を動かす場合は `use_fake_hardware:=false torque:=true`、Bringupを別に起動済みの場合はMoveIt側に `start_hardware:=false` を付けます。

RVizの **MotionPlanning** で関節グループと目標を選び、**Plan & Execute** を押します。

![RVizで両腕の軌道を計画・実行する](../media/moveit-both-arms.gif)
