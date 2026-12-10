# ToPoDualArm_Isaac

[![ROS 2 CI](https://github.com/fuzzrobo/ToPoDualArm/actions/workflows/ci.yml/badge.svg?event=pull_request)](https://github.com/fuzzrobo/ToPoDualArm/actions/workflows/ci.yml?query=event%3Apull_request)

![ToPoDualArm-Max](media/topodualarm-max.png)

[fuzzrobo/ToPoDualArm](https://github.com/fuzzrobo/ToPoDualArm) をベースに、**NVIDIA Isaac Sim 6.2.0 / Isaac Lab 3.0.0 / ROS 2 Jazzy** 向けのシミュレーション・強化学習環境を追加したフォークリポジトリです。

ToPoDualArm-Maxは、フィジカルAIの研究開発向けに、左右それぞれ7自由度のアームを備えた双腕ロボットです。各軸にはROBOTIS製DYNAMIXEL XM430／XM540とベアリングを採用し、把持操作やロボット制御の実験に使えるYUBI互換のToPoGripperを標準搭載しています。

YUBI Gloveと組み合わせて導入する場合は、[ToPoDualArm-Max フィジカルAIキット](https://fuzzrobo-shop.i17.bcart.jp/product.php?id=137)をご覧ください。

---

## Isaac Sim / Isaac Lab 環境

### 追加構成

| パス | 内容 |
| --- | --- |
| `docker/` | Isaac Sim 6.2.0 + Isaac Lab 3.0.0 + ROS 2 Jazzy の Docker 環境 (`container.sh`) |
| `models/300mm/robot_with_pan_tilt.urdf` | 両腕・グリッパーに首（pan/tilt）を統合した URDF |
| `models/300mm/isaac/robot_with_pan_tilt/` | Isaac Sim 用 USD アセット (`robot_with_pan_tilt.usda`) |
| `models/300mm/isaac/scripts/configure_joints.py` | 実機同定値に基づく全 20 軸の Drive / Armature 一括設定スクリプト |
| `isaac_lab/` | Isaac Lab 3.0.0 外部プロジェクト (`topoarm_isaac`) |

### クイックスタート

#### 1. コンテナのビルド・起動・ログイン

```bash
cd docker
./container.sh build
./container.sh start
./container.sh enter
```

#### 2. Isaac Sim の起動（コンテナ内）

```bash
# WebRTC ストリーミングで起動（リモート環境向け）
runheadless.sh

# ローカル X11 画面に直接 GUI を表示して起動
runapp.sh
```
