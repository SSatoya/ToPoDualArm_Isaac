# トラブルシューティング

ToPoDualArm Isaac Lab 環境で確認済みの問題と、その原因・対処をまとめます。

## 複数 env で全ロボットが同じ座標に重なって表示される

### 症状

`zero_agent` を複数 env で起動すると、すべてのロボットが同一のワールド座標に重なって表示されます。
Isaac Sim（Kit）のビューポートでも Newton viewer でも同じ見え方になります。

```bash
/opt/isaaclab-venv/bin/isaaclab zero_agent --task TopoDualArmIsaac-Reach --num_envs 10 --vis kit
```

起動ログには次の警告が出力されます。

```text
[Warning] [omni.physx.plugin] Cloning joints /World/envs/env_1/Robot/Physics/base_footprint_to_base
without a body rel may cause issues, since the localPose won't be updated.
```

### 切り分け結果

この現象は描画だけの問題ではなく、PhysX では実際にロボットが重なっていました。

| 確認項目 | 結果 |
| --- | --- |
| USD 上の `/World/envs/env_i` の座標 | 正常（`env_spacing = 2.5 m` のグリッド） |
| Newton backend の root 位置 | 正常（各 env の原点に配置） |
| PhysX の root 位置（zero action で 5 step 後） | 全 10 台が env_0 の座標 `(3.75, -2.5, 0.02)` に収束 |

### 原因

既定の `robot_with_pan_tilt/robot_with_pan_tilt.usda` には、URDF→USD 変換時に生成された固定関節
`base_footprint_to_base` が含まれています。この関節の `physics:body0` は rigid body ではない
`</topoarm>` を指しているため、PhysX では world アンカーとして扱われます。

Isaac Lab が env を clone するとき、この絶対パスのアンカーが env_0 のまま共有されるため、
すべてのロボットが env_0 へ引き寄せられます。Newton はこの関節を正しく扱うため、PhysX でのみ再現します。

この固定関節は冗長です。`base_link` はすでに articulation root であり、`xformOp:translate = (0, 0, 0.02)`
によって高さオフセットも保持しているため、関節を無効化してもロボットの構成は変わりません。
なお 16 軸版の `robot/robot.usda` も同じ構造です。

### 対処（実装済み）

USD ファイルは変更せず、`src/topoarm_isaac/assets/robot/topodualarm.py` の spawn ラッパーで
spawn 時に当該関節の `physics:jointEnabled` を `False` に設定しています。

```python
def _spawn_without_world_anchor(prim_path, cfg, translation=None, orientation=None, **kwargs):
    prim = sim_utils.spawn_from_usd(prim_path, cfg, translation, orientation, **kwargs)
    joint_prim = prim.GetStage().GetPrimAtPath(f"{prim.GetPath()}/Physics/base_footprint_to_base")
    if joint_prim.IsValid():
        attr = joint_prim.GetAttribute("physics:jointEnabled")
        if attr:
            attr.Set(False)
    return prim
```

この設定は `TOPO_DUAL_ARM_CFG.spawn.func` に適用されています。
`fix_root_link=False` や `articulation_root_prim_path` では解消しませんでした。

### 修正後の確認方法

回帰テスト `tests/test_env_smoke.py::test_reach_env_zero_agent_and_grid_positions` が、
zero action で 5 step 進めた後に `robot.data.root_pos_w` と `env.scene.env_origins` が一致することを検証します。

```bash
cd /workspace/ToPoDualArm_Isaac/isaac_lab
RUN_SIM_TESTS=1 /opt/isaaclab-venv/bin/isaaclab -p -m pytest -q tests/test_env_smoke.py
```

Kit アプリの起動は `tests/conftest.py` のセッション fixture が行います。`isaaclab -t` は
Isaac Lab 本体のテストスイートを起動し、カレントディレクトリのテストは対象にならないため注意してください。

手動で確認する場合は、付属の inspect スクリプトで各 env の位置を出力してください。

```bash
/opt/isaaclab-venv/bin/isaaclab -p scripts/inspect_asset.py --num_envs 10
```

期待値: 各ロボットの root 位置の X/Y が `env_origins` の X/Y と一致し、Z が約 `0.02 m` になります。

### 関連ファイル

- `src/topoarm_isaac/assets/robot/topodualarm.py` — spawn ラッパーとアセット設定
- `tests/test_env_smoke.py` — 複数 env の位置ズレ回帰テスト
- `tests/conftest.py` — sim テスト用の Kit アプリ起動 fixture
- `src/topoarm_isaac/tasks/reach/config/topodualarm/topodualarm_reach_env_cfg.py` — env 設定

## 土台（root link）が固定されずロボットがドリフトする

### 症状

上記の重複バグ対応で `base_footprint_to_base` を無効化した構成で学習・再生すると、
腕の動きで機体が押し退けられ、root が spawn 位置から移動します。
ランダムな関節位置アクション（±3 rad）を 120 step 加えた実測で **最大 4.6 cm・平均 3.6 cm** のドリフト。
リ―チ成功判定（5 cm）と同オーダーで、方策が「機体ごと移動して目標に近づく」ことを
利用できてしまうため、学習結果が実機（土台固定）と乖離します。

### 原因

`base_footprint_to_base` は env 間で env_0 を共有してしまう問題がありましたが、
同時に**ワールドアンカーとして機体を固定する役割も果たしていました**。
spawn ラッパーで無効化したことで、root が自由なフロートベースになっていました。

### 対処（実装済み）

`TOPO_DUAL_ARM_CFG` の spawn 設定（`sim_utils.UsdFileCfg`）に **`fix_root_link=True`** を指定しました。
これは spawn 時に各 env の articulation root ごとに固定関節を生成する機構で、
絶対パスの共有が発生していた `base_footprint_to_base` と違い env ごとに正しく固定されます。
無効化ラッパーはそのまま（絶対アンカーは無効、固定は `fix_root_link` で行う、という分担です）。

### 確認方法

腕を激しく振っても root が 1 マイクロンも動かないことを確認しました:

- `fix_root_link=True` 導入前: 120 step で最大 0.046 m のドリフト
- 導入後: 同条件で drift 0.0000 m

注意点として、**ドリフト中に学習されたチェックポイントはすべて無効**です。
土台固定後に再学習してください。

## 学習が進まない（position_error が横ばい・success_rate がほぼ 0）

### 症状

256 envs × 1000 iter で学習すると、`position_error` が 0.24 m 前後で横ばい、
`success_rate` が 0〜4% のまま改善しませんでした。Mean reward は約 -2.1 で負の項が支配的でした。

### 原因

1. **curriculum によるペナルティの即時強化**: `modify_reward_weight` は `common_step_counter > num_steps`
   を超えた時点で重みを**即時置換**します（段階的な ramp ではない）。`num_steps = 4500`（約 18 iter）だと
   開始早々 action_rate が -0.0001 → -0.005（50 倍）、joint_vel が -0.0001 → -0.001（10 倍）になり、
   探索より「動かいないことの利得」が勝って局所解に落ちました。
2. **dense 報酬が負の距離のみ**: 「動けば動くほど被罰」で、成功ボーナス（+10）は両腕同時 5 cm という
   稀疏な条件でしか得られず、到達への勾配がほとんどありませんでした。
3. **`action_l2` ペナルティの悪影響**: `use_default_offset=True` の関節位置アクションでは、
   `action_l2` は「デフォルト姿勢から離れること」への罰になり、遠いターゲットへの到達と正面から衝突していました。
4. **総サンプル数不足**: 6.2M steps（256 envs）では桁が足りません。

### 対処（実装済み）

ROBOTIS の [cyclo_lab](https://github.com/ROBOTIS-GIT/cyclo_lab)（Apache-2.0）の双腕リーチタスク
`manipulation/reach/config/ffw_bg2` を参考に、`reach_env_cfg.py` を修正しました。

- `ee_position_fine_l` / `ee_position_fine_r` を追加（`mdp.position_command_error_tanh`、weight +0.12、std 0.1）。
  Isaac Lab core 内蔵関数の `1 - tanh(dist / std)` カーネルで、ターゲットに近づくほど増える有界の正報酬により
  「動かいない局所解」を解消します
- `action_magnitude`（`mdp.action_l2`）を削除
- 学習は 2048 envs 以上（推奨 4096）・1000 iter で行う（README「学習スケールの目安」参照）

修正後の 2048 envs × 300 iter 短走で success_rate 0% → 73%、position_error 0.12 m まで改善しました。

### 副次的問題: 4096 envs の学習が NaN で落ちる

curriculum の `num_steps` を 100000 に延長した設定で 4096 envs 本走を行ったところ、
166 iter 前後で `Mean action std` が 1.0 → 1.8 まで単調増加したのち
「`policy` 観測に NaN が含まれる」エラーで学習が落ちました。

`common_step_counter` は環境インタラクションごとに +1（イテレーションあたり `num_steps_per_env` 増）なので、
`num_steps = 100000` は約 4000 iter 相当であり、1000 iter では事実上ペナルティが効きません。
entropy ボーナス（0.01）のもとで探索標準偏差が抑え込まれず、action scale 0.5 と相まって
PD トルクの振動が PhysX を発散させました。

さらに調査すると、4096 envs のログには次の PhysX エラーが 1 万回以上出現していました
（2048 envs では 0 回）。

```text
[Error] [omni.physx.plugin] PhysX error: Patch buffer overflow detected,
please increase its size to at least 163857 in the scene desc!
```

既定の `gpu_max_rigid_patch_count = 163840`（4096 envs で 40 patch/env）が接触データ量で不足し、
接触情報が欠落して数値発散を招いていました。実測需要は探索が進むと約 78 patch/env
（4096 envs で約 32 万）まで増えるため、まず 262144（64/env）にしてもまだ overflow し、
**1048576（256/env）** として解消しました。env 数を増やす場合も必要量が増えるため、
ログの `grep -c "Patch buffer overflow"` とエラーメッセージ内の要求値を確認して引き上げてください。

並行して、探索の暴走抑止も強化しました。対処として、cyclo_lab と同じ `num_steps = 1000`（約 40 iter で切替）に戻し、
加えて `GaussianDistributionCfg(std_range=(0.05, 1.6))` で探索標準偏差に上限を課しました。
最終重みは cyclo_lab（-0.005 / -0.001）の 1/5 程度（action_rate -0.001、joint_vel -0.00025）に緩和しています。
cyclo_lab 準拠の強い重みでは到達学習が過剰に減速し（300 iter で success_rate 23%）、
この緩和設定で v1 と同じ速度（300 iter で 59%）かつ std 約 1.2 で安定することを確認しました。
当初の停滞の主因は curriculum ではなく `action_l2` と正報酬の欠落でした。

### 関連ファイル

- `src/topoarm_isaac/tasks/reach/reach_env_cfg.py` — 報酬・curriculum 定義
- `src/topoarm_isaac/tasks/reach/config/topodualarm/agents/rsl_rl_ppo_cfg.py` — PPO ハイパーパラメータ（std 上限）
- <https://github.com/ROBOTIS-GIT/cyclo_lab> — 同型タスクの参考実装

## 姿勢 obs 追加後に 2048 envs の学習が success_rate 35% で停滞する

### 症状

姿勢カリキュラム導入後（policy obs が 62 次元、姿勢誤差 axis-angle ベクトルを追加）の
2048 envs × 300 iter 短走で、`Metrics/success_rate` が iter 200 で 12%、iter 288〜299 で
0.31〜0.43 のまま横ばいとなった。NaN・クラッシュはなく、カリキュラム term のログ
（yaw=0・姿勢重み 0・閾値無効）は位置のみフェーズで正常。

### 切り分け結果

同一コードで env 数だけ変えて比較した。

| 設定 | iter 50 | iter 100 | iter 200 | iter 300 |
| --- | --- | --- | --- | --- |
| 4096 envs（新コード・obs 62） | 0.16 | 0.93 | 1.00 | 1.00 |
| 2048 envs（新コード・obs 62） | 0.00 | 0.00 | 0.12 | 0.34 |
| 4096 envs（位置のみ・obs 56） | 0.81 | 0.75 | 1.00 | 0.95 |

### 原因と対処

主因は **env 数（サンプルサイズ）**。4096 envs では obs 62 次元でも位置のみモデルと
同じ速さで iter 200 までに success 100% へ到達するため、obs 追加自体は無害。
2048 envs はこのタスクの臨界を下回っており、前述の「学習が進まない」項と同一の
教訓（**学習は 4096 envs・1000 iter で行う**）に帰着する。

停滞を見たらまず env 数を疑い、コード変更が原因かどうかは tensorboard の event
ファイル（`logs/rsl_rl/reach_topodualarm/<run>/events.*`）を同イテレーションで
突き合わせて切り分ける。

## 姿勢カリキュラムで success が middle 段階（yaw 展開時）に崩れる

### 症状

姿勢カリキュラム付き（obs 62 次元・4096 envs × 1000 iter）で、位置のみフェーズ
（iter 300 まで success 1.0）から yaw を ±30° 以上に広げ始めると success が低下。
yaw を ±180° まで広げた初回は iter 700 以降 0.88 → 0.33 に崩れ、位置誤差も
0.05 → 0.13 m 前後へ悪化した。閾値を 0.35 rad に締め切る iter 1000 で学習も終了するため、
回復しないまま終わる。

### 原因

1. **yaw ±180° は手首 2 DoF では過難**（アプローチ軸まわりのフルロールをカバーしきれない）。
   成功ボーナス（+10）がほぼ取れなくなり、位置追従の勾配も一緒に失われる。
2. **カリキュラムがちょうど最終 iter で締め切る設計**だと、固定難易度での
   「詰め区間」がゼロになる。±90° に緩和した走でも 1000 iter では success 0.51 で終了した。

### 対処（実装済み）

- yaw は iter 750 で **±90° に達して頭打ち**（`CurriculumCfg.goal_yaw` の waypoint）。
- **総イテレーション 2000** で学習する（iter 1000 以降すべての curriculum term が最終値で
  固定され、そのまま詰め区間になる）。実測で iter 1100 に 0.75、iter 1250 に 0.94、
  **最終 0.985**（位置 0.058/0.048 m、姿勢 0.09/0.10 rad）まで回復。

## play の画面が見られない（GUI なし・`--livestream` でもブラウザで見られない）

### 症状

- `--vis kit` で起動すると `Cannot setup ExternalDragDrop without a default window` などの
  エラーが出てウィンドウが開かない（X サーバがない / X 認証が通らない）。
- `--livestream 2` を付けても http://localhost:8211 は待ち受けていない。
  WebRTC シグナリングポート（49100）は開くが、この世代の Isaac Sim は**ブラウザ用プレイヤーを
  同梱していない**（専用クライアントアプリが必要）。

### 対処

headless のまま **mp4 録画**してファイルで確認する。

```bash
# 初回のみ（コンテナ内 venv）
pip install "moviepy>=1.0.3,<2.0.0" imageio-ffmpeg
isaaclab play --rl_library rsl_rl --task TopoDualArmIsaac-Reach --checkpoint latest \
  --video --video_length 600
```

出力は `logs/rsl_rl/reach_topodualarm/<run>/videos/play/clip_model_<iter>_0000.mp4`（env_0、30 fps）。
切り出し確認は同梱の ffmpeg（`python -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())"`）で
フレームを PNG に書き出せばよい。GUI 表示を使う場合は X 認証の許可（`xhost`）と
`-e DISPLAY=:0` の受け渡しが必要。

## `--checkpoint latest` の play が起動直後に終了する

### 症状

`isaaclab play --rl_library rsl_rl --task TopoDualArmIsaac-Reach --checkpoint latest`
が「Launching simulation」プログレスバー数秒後にプロンプトへ戻る。Kit のログには
クラッシュなし（数秒で通常シャットダウン）。トレースバックはローディング画面の
後ろに埋もれて見えないことがある。

### 原因

チェックポイント解決は**実行ディレクトリ基準の相対パス** `logs/rsl_rl/<experiment>/`
で行われる。リポジトリルート（`ToPoDualArm_Isaac/`）から実行すると
`ToPoDualArm_Isaac/logs/` を探してしまい、

```text
ValueError: No compatible manifested run with a checkpoint was found in '.../logs/rsl_rl/reach_topodualarm'.
```

となって Kit 起動直後に終了する（Isaac Lab 共通 CLI の仕様）。

### 対処

- `isaac_lab/` ディレクトリに `cd` してから実行する（学習ログは `isaac_lab/logs/` にある）
- または `--checkpoint` に**絶対パス**（例: `isaac_lab/logs/rsl_rl/reach_topodualarm/<run>/model_999.pt`）を渡す

