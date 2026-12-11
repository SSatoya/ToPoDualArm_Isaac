# topoarm_isaac

ToPoDualArm 向けの Isaac Lab タスクパッケージです（`uv` の `src` レイアウト準拠）。

## 登録タスク

| タスク名 | 内容 | デフォルト物理エンジン | 切替可能なプリセット (`physics=...`) |
| --- | --- | --- | --- |
| `TopoDualArmIsaac-Reach` | 両腕 TCP（USD の `L_tcp`/`R_tcp`、`L_link7`/`R_link7` から約 11 cm 先）のリーチング（14 軸：片腕 7 軸の関節位置制御）。グリッパー・mimic ジョイント・カメラは対象外 | `isaacsim_physx` | `newton_mjwarp`, `newton_kamino`, `ovphysx` |

タスクの詳細:

- **計測点**: 命令・報酬・成功判定・メトリクスはすべて TCP（`TcpPoseCommand` が rigid body に定数ツールオフセットを適用。オフセットは URDF の `link7 → gripper_base → tcp` 鎖由来）。
- **目標範囲**（root frame）: x (0.1, 0.35)、y 左 (0.1, 0.3) / 右 (−0.3, −0.1)、z (0.1, 0.3)。成功条件は両腕同時達成で、位置 5 cm 以内 + （カリキュラム進行後）姿勢誤差 0.35 rad（20°）以内。
- **goal の向き**: 初期は固定姿勢（world を y 軸周りに −90°。goal x+ = world z+、y+ = y+、z+ = world x−）。手首が `L/R_joint6`・`L/R_joint7` の 2 DoF のため 3 軸ランダムは達成不能であり、**yaw のみ**カリキュラムで広げる（pitch・roll は固定）。
- **報酬**: 左右それぞれ `-0.2 × ‖TCP位置誤差‖` と `+0.12 × (1 - tanh(‖TCP位置誤差‖ / 0.1))`、両腕同時成功で `+10`。姿勢項（`-0.05 × ‖axis-angle‖` と `+0.05 × (1 - tanh(‖axis-angle‖ / 0.35))`）は初期重み 0 で登録し、カリキュラムで立ち上げる。制御ペナルティは `action_rate` / `joint_vel`（初期重み `-0.0001`）。
- **姿勢カリキュラム**（`reach/mdp/curriculums.py`、イテレーション番号は `num_steps_per_env=24` 基準。obs に左右の姿勢誤差 axis-angle ベクトルを追加するため**位置のみ学習モデルからの warm start は不可**）:
  | iter | yaw 範囲（±） | 姿勢報酬重み（tracking / fine） | 姿勢成功閾値 |
  | --- | --- | --- | --- |
  | 0–300 | 0（固定姿勢） | 0 / 0（無効） | 無効（位置のみ） |
  | 300–600 | 0 → 30° | 0 → −0.05 / 0 → +0.05 | 無効 |
  | 600–750 | 30° → 90° | −0.05 / +0.05 | 0.7 rad で有効化、線形に締まる |
  | 750–1000 | **90°（上限）** | −0.05 / +0.05 | 最終 **0.35 rad（20°）**（600→1000 の線形） |

  yaw の上限は ±90°。初回に ±180° まで広げたところ iter 700 以降で success が 0.88 → 0.4 に崩れ
  位置追従も悪化した（アプローチ軸まわりのフルロールは手首 2 DoF ではカバーしきれない）ため、
  事前合意の緩和条件どおり ±90° で頭打ちにした。
- **学習スケールと結果**: カリキュラムが iter 1000 で全固定になるため、**総イテレーションは 2000 以上が必須**
  （1000 iter で打ち切ると固定難易度での詰めがなく success 51% で終了した）。4096 envs × 2000 iter の実測:
  谷（iter 850）で success 0.34 まで落ちたのち回復し、**最終 success 98.5%**・位置誤差 0.058/0.048 m・
  姿勢誤差 0.09/0.10 rad（約 5°）。モデルは `logs/rsl_rl/reach_topodualarm/2026-12-11_11-41-55/model_1999.pt`。
- **アクション**: `JointPositionActionCfg(scale=0.5, use_default_offset=True)`。action noise の `std_range` は未設定（rsl_rl の既定に従う）。
- **curriculum（制御ペナルティ）**: `mdp.modify_reward_weight` を `num_steps=1000` で登録し、`action_rate` を `-0.001`、`joint_vel` に `-0.00025` へ**置き換える**（超過後に一度だけ切り替わる方式で、滑らかな減衰ではない）。`common_step_counter` は 1 対話ステップで +1 なので、`num_steps_per_env=24` なら約 42 イテレーションで切り替わる。

> [!NOTE]
> コミット `f44a1cd` のメッセージにある「curriculum で線形減衰（1.0 → 0.1）」「`std_range (0.05, 1.6)`」は誤りです。
> 実装（`tasks/reach/reach_env_cfg.py`）と学習時の記録 `logs/rsl_rl/reach_topodualarm/2026-12-11_05-05-38/params/env.yaml` が正です。

---

## クイックスタート（Docker コンテナ内）

`docker/container.sh` で起動した `topoarm_isaac_lab` コンテナ内から実行します。

### 1. 動作確認

```bash
# タスク一覧と利用可能な物理プリセットを確認
isaaclab list_envs --show_presets

# ポリシーなしで環境を起動して動作確認
isaaclab zero_agent --task TopoDualArmIsaac-Reach --num_envs 2
```

### 2. 学習・推論（Play）

> [!NOTE]
> 学習ログは `isaac_lab/logs/` に相対解決されるため、`train` / `play` は **`isaac_lab/` ディレクトリから実行**してください
> （`--checkpoint latest` は実行ディレクトリの `logs/` を探します。詳細は `docs/TROUBLESHOOTING.md`）。

```bash
# スモークテスト（1 イテレーションだけ回して動作確認）
isaaclab train --rl_library rsl_rl --task TopoDualArmIsaac-Reach \
  --num_envs 64 presets=smoke

# 学習の実行
isaaclab train --rl_library rsl_rl --task TopoDualArmIsaac-Reach --num_envs 256

# 学習済みモデルの再生（推論）
# newton viewer
isaaclab play --rl_library rsl_rl --task TopoDualArmIsaac-Reach --checkpoint latest
# isaac sim
isaaclab play --rl_library rsl_rl --task TopoDualArmIsaac-Reach --checkpoint latest  --vis kit  
# GUI が使えない環境では mp4 に録画（moviepy が必要: pip install "moviepy>=1.0.3,<2.0.0" imageio-ffmpeg）
isaaclab play --rl_library rsl_rl --task TopoDualArmIsaac-Reach --checkpoint latest --video --video_length 600
```

> [!NOTE]
> `--video` の出力は `logs/rsl_rl/reach_topodualarm/<run>/videos/play/clip_model_<iter>_0000.mp4`（env_0、600 step ≒ 20 s）。
> `--livestream 2`（WebRTC）は同梱のブラウザプレイヤーが無いため、headless では `--video` を使う。

### 3. 物理エンジンの切替・アセット確認

```bash
# タスク定義を変えずに物理バックエンドだけ切り替える
isaaclab zero_agent --task TopoDualArmIsaac-Reach --num_envs 2 \
  physics=newton_mjwarp

# アセット・関節名・エンドエフェクタ位置・観測形状の確認
cd /workspace/ToPoDualArm_Isaac/isaac_lab
isaaclab -p scripts/inspect_asset.py --num_envs 1
```

---

## その他の実行コマンド

汎用コマンド（`uv` 環境では先頭に `uv run` を付けて実行します）。

```bash
# ランダムアクションでの動作確認
isaaclab random_agent --task TopoDualArmIsaac-Reach --num_envs 16

# マルチ GPU での分散学習
isaaclab train_multigpu --rl_library rsl_rl --task TopoDualArmIsaac-Reach --num_gpus 2

# 実行速度・学習のベンチマーク
isaaclab benchmark runtime --task TopoDualArmIsaac-Reach --num_envs 16 --num_steps 1000
isaaclab benchmark training --rl_library rsl_rl --task TopoDualArmIsaac-Reach --max_iterations 10
```

---

## ディレクトリ構成とアセット

```text
isaac_lab/
├── scripts/
│   └── inspect_asset.py                 # アセット・関節・観測の検査スクリプト
├── src/topoarm_isaac/
│   ├── assets/
│   │   ├── robot.py                     # TOPO_DUAL_ARM_CFG / TOPO_DUAL_ARM_USD 定義
│   │   └── data/                        # プロジェクト固有データ配置先 (TOPOARM_ISAAC_ASSETS_DIR)
│   └── tasks/
│       └── reach/
│           ├── reach_env_cfg.py         # タスク共通の MDP 構成
│           ├── mdp/                     # カスタム MDP 項
│           └── config/topodualarm/      # ロボット固有のシーン・登録・エージェント設定
└── tests/
```

- **タスク・ロボットの拡張:** 別ロボットは `reach/config/topodualarm` と同階層に、別タスクは `tasks/reach` と同階層にディレクトリを作成します。
- **USD アセットの参照:** `models/300mm/isaac` にある USD ファイルをコピーせず**直接参照**しています。

```python
from topoarm_isaac.assets.robot import TOPO_DUAL_ARM_CFG, TOPO_DUAL_ARM_USD

print(TOPO_DUAL_ARM_USD)  # <repo>/models/300mm/isaac/robot_with_pan_tilt/robot_with_pan_tilt.usda
```

- **パスの上書き:** wheel インストール等で配置が異なる場合は、環境変数 `TOPOARM_ISAAC_MODELS_DIR` でモデルルートを上書きできます。
- **アクチュエータ設定:** ゲインは `models/300mm/isaac/scripts/configure_joints.py` に基づいて Python 側で定義しており、USD ファイル自体は書き換えません。グリッパーと mimic ジョイントはデフォルト姿勢に固定され、アクション・観測から除外されています。

---

## ローカル環境（`uv`）でのセットアップ

Docker を使わずローカルの [uv](https://docs.astral.sh/uv/getting-started/installation/) で環境を作る場合の手順です。

```bash
# デフォルト環境の作成（Newton バックエンドのみ。Isaac Sim は含まれません）
uv sync
```

- `pyproject.toml` は Isaac Lab のソースチェックアウト先を相対パスで editable 参照しています。ディレクトリを移動した場合は `[tool.uv.sources]` を更新してください。
- 共同開発者と環境を揃えるため、`pyproject.toml` と `uv.lock` はコミットしてください。
- 必要な物理エンジンや機能は `--extra` で指定して実行します（全一覧は `pyproject.toml` を参照）。

```bash
# スタンドアロン OV PhysX
uv run --extra ovphysx isaaclab random_agent --task TopoDualArmIsaac-Reach physics=ovphysx

# PhysX + RTX レンダリング付き Isaac Sim
uv run --extra isaacsim isaaclab random_agent --task TopoDualArmIsaac-Reach physics=isaacsim_physx

# Rerun ビジュアライザ付き Isaac Sim
uv run --extra isaacsim --extra rerun isaaclab random_agent --task TopoDualArmIsaac-Reach --viz rerun
```

> `all` extra は Isaac Lab 側の `all` をそのまま引き継ぎます。`ov` extra は `ovphysx` と `ovrtx` の両方を入れますが、個別指定も可能です。

---

## 開発・エディタ設定

### テストとコード品質チェック

```bash
uv run pytest
uv run pre-commit run --all-files
```

> Isaac Lab リポジトリの `source/isaaclab_tasks/test` にあるテストヘルパーは配布パッケージに含まれません。テストフィクスチャは本プロジェクト内で管理し、公開 API を使用してください（`env_test_utils.py` をコピーする場合は上流変更への追従が必要です）。

### VS Code / Cursor の補完設定

以下のコマンドで、Isaac Sim 拡張機能や `src` パスを自動解決する `pyrightconfig.json`（Git 管理外）を生成できます。

```bash
# 通常
uv run isaaclab --editor

# isaacsim extra を使っている場合
uv run --extra isaacsim isaaclab --editor

# 外部にインストールされた Isaac Sim バイナリを指定する場合
uv run isaaclab --editor --isaac_path <isaac-sim-path>
```

- **VS Code:** Pylance を使用し、上記コマンドを実行した Python インタプリタを選択します。
- **Cursor:** Pylance の代わりに [basedpyright](https://marketplace.visualstudio.com/items?itemName=detachhead.basedpyright) をインストールし、同じインタプリタを選択してウィンドウをリロードします。

### トラブルシューティング

- **VS Code / Cursor でモジュールを解決できない:** 選択中のインタプリタが `isaaclab --editor` を実行したものと一致しているか確認し、ウィンドウをリロードしてください。
- **拡張機能の追加やメモリ削減を行いたい:** ルート直下の `pyrightconfig.json` にある `extraPaths` 配列を編集し、不要なシミュレータ拡張機能のディレクトリを削除してください。