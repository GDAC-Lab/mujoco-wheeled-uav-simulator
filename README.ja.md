# mujoco-wheeled-uav-simulator

> English documentation: [README.md](README.md)

[MuJoCo](https://mujoco.org/) 上の車輪付きクアッドロータを、Python シミュレータと MATLAB／Python コントローラの UDP 通信で動かすシミュレータです。研究プロジェクトで使い回せるシミュレーション基盤と、論文の制御則を再現するための参照実装を兼ねています。

![壁面走行の最小デモ: 接近・壁面接触・上昇・保持・下降を2つのカメラアングルで表示](docs/media/wall_demo.gif)

*同梱の `wall_demo` プリセット: 無改造のホバリング制御に「壁より奥の目標位置」を与えるだけで、壁の反力が押し付け力になり車輪が壁面を転がります。**左**（斜め前）: 緑の縦線が登攀経路、緑の球が移動する目標位置。**右**（真横）: 車輪と壁の接触点・接触力ベクトルを描画。`simulate --preset wall_demo --record wall_demo.gif` で録画。*

---

## 目次（やりたいこと別）

| セクション | 内容 |
|---|---|
| [クイックスタート](#クイックスタート) | `uv` での環境構築、シミュレータ起動、MATLAB / Python コントローラ接続 |
| [よく使う実行例](#よく使う実行例) | 単体ホバー、壁面走行デモ、リモート／HIL、編隊・多数機、複数インスタンス、モデル検証 |
| [機能・ドキュメント一覧](#機能ドキュメント一覧) | プラントモデル、システム同定、空力、シーン拡張、時刻同期、fidelity、バイナリパケット |
| [自分のリポジトリから使う](#自分のリポジトリから使う) | Git submodule として組み込み、独自の機体メッシュ・パラメータを使う方法 |
| [詳細リファレンス](#詳細リファレンス) | ディレクトリ構成、ポート規則、`vehicle_params.json`、曲面環境、傾斜ロータ、ログ、トラブルシュート |

---

## 特徴と実行シナリオ

- **車輪付きクアッドロータの物理シミュレーション**: 平面・傾斜面・壁面・関数ベース曲面に対応（`drone.wheels.enabled: false` で通常のマルチコプタも可）
- **共有パラメータ管理**: Python シミュレータと MATLAB コントローラが同じ `vehicle_params.json` を参照
- **多様な構成**: 単体機、独立マルチインスタンス、単一 world 編隊、リモート／HIL、Python インプロセス `Simulator`、PX4 HITL
- **充実した記録機能**: `.mat` 形式の状態・制御・接触ログ、複数アングル合成のオフスクリーン `.mp4` / `.gif` 録画

| 目的 | シミュレータ `pacing_mode` | コントローラ |
|---|---|---|
| 対話操作・リモート HIL | `realtime`（既定） | `hover-controller` または MATLAB コントローラ |
| 壁面走行の最小デモ | `realtime` | `wall_demo_controller`（MATLAB）+ `--preset wall_demo` |
| CI・バッチ・高速実験 | `accelerated` | 同上（実時間待ちなし・`state.time` 基準） |
| 決定論的コシミュレーション・完全再現 | `lockstep` | 同上（コマンド受信まで物理がブロック） |

> [!TIP]
> ペーシングは `--pacing-mode`（または JSON の `simulation.pacing_mode`）で切り替えられます。詳しい起動例と診断指標は [docs/CONTROLLERS.ja.md](docs/CONTROLLERS.ja.md) を参照してください。

---

## 機能・ドキュメント一覧

| トピック | 概要 | ドキュメント |
|---|---|---|
| **コントローラと実行シナリオ** | `realtime` / `accelerated` / `lockstep`、HIL、CI の組み合わせ | [docs/CONTROLLERS.ja.md](docs/CONTROLLERS.ja.md)（[EN](docs/CONTROLLERS.md)） |
| **時刻同期** | シミュレータ時刻・実時間・UDP サンプル周期・コントローラ実装規則 | [docs/TIMING.ja.md](docs/TIMING.ja.md)（[EN](docs/TIMING.md)） |
| **プラントモデル & Python API** | ロータ遅れ・むだ時間、電池電圧降下、抗力・地面効果、センサ雑音・欠測、ランダム化、インプロセス `Simulator` | [docs/PLANT_MODEL.ja.md](docs/PLANT_MODEL.ja.md)（[EN](docs/PLANT_MODEL.md)） |
| **システム同定** | 飛行ログからのむだ時間・時定数・推力倍率・抗力・電池・k ステップ予測誤差の同定 | [docs/SYSTEM_IDENTIFICATION.ja.md](docs/SYSTEM_IDENTIFICATION.ja.md)（[EN](docs/SYSTEM_IDENTIFICATION.md)） |
| **空力効果モデル** | 設定ゲート付きの壁面効果力注入 | [docs/AERODYNAMICS.ja.md](docs/AERODYNAMICS.ja.md)（[EN](docs/AERODYNAMICS.md)） |
| **シーン拡張** | 独自 Python コードでボディ・関節・力・指令・状態を追加する拡張機構 | [docs/EXTENSIONS.ja.md](docs/EXTENSIONS.ja.md)（[EN](docs/EXTENSIONS.md)） |
| **Fidelity モード** | `baseline` / `hil` の使い分けと論文向けログ指標 | [docs/FIDELITY_MODES.ja.md](docs/FIDELITY_MODES.ja.md)（[EN](docs/FIDELITY_MODES.md)） |
| **バイナリ状態パケット** | 多数機編隊向けのコンパクトな固定長 UDP パケット仕様 | [docs/STATE_PACKETS.ja.md](docs/STATE_PACKETS.ja.md)（[EN](docs/STATE_PACKETS.md)） |
| **PX4 HITL（実機 Pixhawk 接続）** | MuJoCo をプラントに実機 PX4 の EKF2・制御スタックを稼働（`uv sync --extra hil` 後、`uv run python -m wheeled_uav.px4_hitl --help`。`HilConfig.controls_to_ctrl` や `run_bridge(..., link=...)` で拡張可能） | CLI `--help` |

---

## 必要なもの

- **Python 3.12 以上** および **[uv](https://docs.astral.sh/uv/)**
- **MuJoCo GUI を表示できるローカル実行環境**
- **MATLAB**（MATLAB サンプルコントローラ利用時。Python コントローラのみなら不要）

<details>
<summary>MuJoCo 4 依存関係と移行時の注意点</summary>

`uv sync` は `uv.lock` から MuJoCo 4.2 を導入します（パッケージ要件は `mujoco>=3.6.0`、テストは 3.6.0・4.0.1・4.1.0・4.2.0 で通過）。

- **パッケージ分割**: MuJoCo 4 では `mujoco-core` と `mujoco-studio` に分かれています。`uv sync` は 3.x 環境を自動移行しますが、`pip` 管理環境では更新前に `pip uninstall -y mujoco` を実行してください。
- **`RK4` 積分器**: MuJoCo 4 では free・ball 関節姿勢を 4 次精度で積分するため、`RK4` 指定時は MuJoCo 3 と軌道がわずかに変わります。既定（`Euler`）は不変です。
- **ビューア照明**: ヘッドライト既定が `auto` になり見た目の明るさが変わる場合があります（物理計算への影響なし）。

</details>

---

## クイックスタート

### 1. 依存関係のインストール

```powershell
uv sync
```

### 2. シミュレータの起動（ターミナル 1）

`wuav` は `mujoco-wheeled-uav-simulator` の短縮エイリアスです。

```powershell
uv run wuav simulate
# 同等: uv run mujoco-wheeled-uav-simulator simulate
```

オフスクリーン動画を録画する場合（`.mp4` や `.gif`。解像度・fps は `environment.recording` で指定）:

```powershell
uv run wuav simulate --record logs/run.mp4
```

### 3. コントローラの起動（ターミナル 2 または MATLAB）

**MATLAB:**

```matlab
hovering_controller
```

**または Python（MATLAB 不要）:**

```powershell
uv run wuav hover-controller
```

---

## よく使う実行例

### 単体機ホバリング

```powershell
# シミュレータ
uv run wuav simulate

# Python コントローラ（MATLAB の `hovering_controller` の代替）
uv run wuav hover-controller
```

### 壁面走行の最小デモ

壁面専用の制御則を持たない意図的にシンプルなベースラインです。**無改造の共有ホバリング制御に壁面より奥の目標位置を与え**、高さ目標を上昇→保持→下降させることで車輪が壁面を転がります。スポーン・壁接触・接触力計測とロギングの一連の流れを確認できます。

```powershell
# ターミナル: wall_demo プリセットでシミュレータ起動
uv run wuav simulate --preset wall_demo
```

```matlab
% MATLAB: 壁面走行デモコントローラ
wall_demo_controller
```

### リモート／分散構成・HIL モード

シミュレータとコントローラは別マシンで実行できます。`vehicle_params.json` とパケット仕様を揃えるため両マシンに同じリポジトリをクローンしてください（`192.168.0.42` = コントローラ側 IP、`192.168.0.10` = シミュレータ側 IP）。

```powershell
# MuJoCo を動かすマシン
uv run wuav simulate --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42

# コントローラを動かすマシン
uv run wuav hover-controller --bind-ip 0.0.0.0 --target-ip 192.168.0.10
```

`--fidelity-mode hil` を付けると、`vehicle_params.json` の `network_fidelity`（送受信遅延・ジッタ・パケット欠落・古い指令処理）が有効になります。

```powershell
uv run wuav simulate --fidelity-mode hil --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42
uv run wuav hover-controller --fidelity-mode hil --bind-ip 0.0.0.0 --target-ip 192.168.0.10
```

| モード | 挙動 |
|---|---|
| `--fidelity-mode baseline` | 理想化された基準経路。ネットワーク遅延・パケット欠落・追加のセンサ／アクチュエータ劣化を入れません。 |
| `--fidelity-mode hil` | `network_fidelity` 設定を反映。ログに `sequence`・`source_state_sequence`・`wall_time_send_ns`・`state_age_ms`・計算時間などのメタデータを保存します。 |

<details>
<summary>単一 UAV UDP パケット仕様（Python / MATLAB 共通）</summary>

- **状態パケット（JSON）**: 少なくとも `time`、`position`（3 要素）、`velocity`（3 要素）、`angular_velocity_body`（3 要素）、`rotation_matrix`（row-major 3×3 を 1 次元化した 9 要素）を含みます。
- **指令パケット（JSON）**: `rotor_thrusts`（4 要素）、`rotor_omega`（4 要素）、または `wrench`（`[f_z, M_x, M_y, M_z]` 機体レンチ。ロータ幾何由来の配分行列の擬似逆で各ロータへ分配）を持ちます。
- **シーン拡張**: 拡張を有効化した場合、指令パケットに `extensions`（名前→指令）を送れ、状態パケットに `extensions` 状態が返ります（[docs/EXTENSIONS.ja.md](docs/EXTENSIONS.ja.md)）。
- **単一機チェック**: `hover-controller` は複数機パケット（`uavs` キー付き）を受信すると明示的にエラー終了します。
- **推力配分の整合性**: Python・MATLAB とも `actuation.rotors` の幾何情報（位置・推力軸・回転方向）から配分行列を導出するため、ロータ順序変更や固定傾斜ロータでも MuJoCo アクチュエータと常に一致します。

</details>

### 1 つの MuJoCo world での編隊制御・多数機実行

```powershell
uv run wuav simulate --num-uavs 3
```

```matlab
multi_uav_formation_controller('num_uavs', 3)
multi_uav_formation_controller('num_uavs', 3, 'formation_radius', 2.0, 'spawn_radius', 2.0, 'base_height', 1.8)
```

多数機（例: 32 機以上）では、物理計算の並列化とバイナリ状態パケットを有効化できます（いずれも既定はオフ）。

```powershell
uv run wuav simulate --num-uavs 32 --physics-threads 8 --state-format binary
```

- **`--physics-threads N`**（`simulation.physics_threads`）: 機体ごとに独立した物理 world を持ち `N` スレッドで並列計算します（計算結果は `N` に非依存）。機体間衝突は発生せず、接近時に初回のみ警告を出します。`--record` とは併用不可。
- **`--state-format binary`**（`simulation.state_format`）: 固定長バイナリ形式（[docs/STATE_PACKETS.ja.md](docs/STATE_PACKETS.ja.md)）で送信し、JSON の約 1/4 サイズで最大約 170 機を 1 UDP データグラムに収容します（JSON は約 40 機が上限）。`uavsim.Protocol.read_latest_state` と Python コントローラは JSON と同じ構造へ復号します。接触サマリのみ含み、接触詳細・アクチュエータ・センサ真値・空力ログとは併用できません。

### 独立した複数シミュレータインスタンス

単体機の切り分け比較実験に向いています。

```powershell
uv run wuav simulate --instance-id 0
uv run wuav simulate --instance-id 1
uv run wuav simulate --instance-id 0 --bind-ip 0.0.0.0 --state-target-ip 192.168.0.42
```

```matlab
hovering_controller('instance_id', 0)
hovering_controller('instance_id', 1)
```

### モデル生成確認のみ

シミュレーションループを起動せず XML 生成と MuJoCo 読み込みだけを検証します。

```powershell
uv run wuav check-model
uv run wuav check-model --instance-id 1
uv run wuav check-model --num-uavs 3
```

---

## 自分のリポジトリから使う

本リポジトリは再利用可能なシミュレータ基盤＋少数のサンプルという構成を保っています。独自プロジェクトを作る場合は以下を推奨します。

1. 本リポジトリを **Git submodule** として組み込む。
2. コントローラ・設定ファイル・機体メッシュは自分のリポジトリ側で管理する。
3. 実行時に `simulate --params-file <your_params.json>` で自前のパラメータファイルを渡す。

パラメータファイル内の相対メッシュパスはそのファイルのディレクトリを優先して解決されるため、シミュレータ本体を編集せずに独自メッシュや較正済みパラメータを同梱できます。

---

## 詳細リファレンス

<details>
<summary>リポジトリ構成（トップレベル・Python パッケージ・MATLAB 構成）</summary>

### トップレベルの主なファイル

| パス | 役割 |
|---|---|
| `wheeled_uav/` | Python シミュレータ本体パッケージ |
| `hovering_controller.m` | MATLAB ルート入口 → `matlab/controllers/hovering_controller_impl.m` |
| `wall_demo_controller.m` | MATLAB ルート入口 → `matlab/controllers/wall_demo_controller_impl.m` |
| `multi_uav_formation_controller.m` | MATLAB ルート入口 → `matlab/controllers/multi_uav_formation_controller_impl.m` |
| `matlab/+uavsim/` | MATLAB 共有ライブラリパッケージ（セッション、UDP、パラメータ、制御計算、ジョイスティック） |
| `matlab/shared/simulation_logger.m` | MATLAB 側 `.mat` ロガークラス（出力先 `logs/`） |
| `vehicle_params.json` | Python / MATLAB 共有の機体・アクチュエータ・環境パラメータ |
| `configs/` | プリセット設定（`vehicle_params.wall_demo.json` など） |
| `wheeled_uav.template.xml` | 実行時に `build/generated_xml/` へ XML を生成する MuJoCo テンプレート |
| `pyproject.toml` / `uv.lock` | Python 依存関係・ロックファイル（CLI 名: `mujoco-wheeled-uav-simulator`, `wuav`） |

### Python パッケージ（`wheeled_uav/`）

| モジュール | 役割 |
|---|---|
| `cli.py` | CLI 入口（`simulate`, `check-model`, `hover-controller`, `identify`, `predict`, `excite`, `convert-ulog`） |
| `config.py` / `paths.py` / `types.py` | パラメータ読込、主要パス・定数、共有 dataclass |
| `protocol.py` / `timing.py` | MuJoCo 非依存の UDP ワイヤフォーマット、ペーシング・タイミングヘルパ |
| `model/` | MuJoCo モデル生成（`builder.py`, `surface.py`, `poses.py`, `xml_format.py`） |
| `runtime/` | シミュレーション実行系（`scene.py`, `loop.py`, `state_publisher.py`, `command_dispatcher.py`, `fidelity.py`, `contact.py`, `aerodynamics.py`, `visuals.py`） |
| `controllers/` | MuJoCo 非依存の参照コントローラ（`hover.py`）。コントローラ専用ホストで利用可 |
| `plant/` | プラントモデル（[docs/PLANT_MODEL.ja.md](docs/PLANT_MODEL.ja.md)） |
| `sim.py` | UDP なしで Python から直接進められるインプロセス `Simulator` |
| `extensions/` | シーン拡張ローダと `Marker` 例（[docs/EXTENSIONS.ja.md](docs/EXTENSIONS.ja.md)） |
| `flightlog.py` / `flightlog_ulog.py` | 中立飛行ログ形式と PX4 ULog 変換 |
| `sysid/` | システム同定と k ステップ予測誤差（[docs/SYSTEM_IDENTIFICATION.ja.md](docs/SYSTEM_IDENTIFICATION.ja.md)） |

### MATLAB 構成（`matlab/`）

ルート直下の `.m` ファイルはパス設定と `matlab/controllers/*_impl.m` への委譲だけを行う薄いラッパのため、リポジトリ直下からそのまま `hovering_controller` 等を実行できます。

| パス | 役割 |
|---|---|
| `matlab/+uavsim/Session.m` | セッション初期化（パラメータ読込、ポート診断付き UDP、任意自動起動） |
| `matlab/+uavsim/Protocol.m` | UDP ワイヤフォーマット（JSON/バイナリ復号、重複判定、指令生成・送信） |
| `matlab/+uavsim/Params.m` | `vehicle_params.json` 解釈とロータ幾何由来の配分行列／ミキサ |
| `matlab/+uavsim/Control.m` | ホバー PD、SO(3) 姿勢モーメント、レンチ→推力変換 |
| `matlab/+uavsim/Joystick.m` | ジョイスティック入力（`sim3d.io.Joystick` / `vrjoystick`） |
| `matlab/+uavsim/Launch.m` | シミュレータ起動コマンド生成と UDP ポート確認 |
| `matlab/+uavsim/RunOptions.m`, `Metrics.m`, `LogFiles.m`, `Util.m` | オプション解析、計測、ログ探索、小物ヘルパ |
| `matlab/controllers/` | サンプルコントローラ実装本体（`*_impl.m`） |
| `matlab/shared/simulation_logger.m` | 状態・制御・目標値・接触ログの `.mat` 保存クラス |

</details>

<details>
<summary>通信ポートと実行モード</summary>

単一インスタンス（`instance_id = 0`）では、Python 側が `127.0.0.1:5001` へ状態を送り、`127.0.0.1:5000` で制御指令を受け取ります。

`instance_id = i` の場合のポート規則:

| 方向 | ポート番号 |
|---|---|
| シミュレータ受信（指令入力） | `5000 + 2*i` |
| シミュレータ送信（状態出力） | `5001 + 2*i` |

例: `instance_id = 1` では `5002`（指令受信）と `5003`（状態送信）を使い、MATLAB 側は `hovering_controller('instance_id', 1)` で起動します。

- **ポート競合の診断**: 別 MATLAB セッション等がポートを占有している場合、`uavsim.Session` が期待ポート（Windows では可能な限り所有プロセス情報も含む）を表示して早期停止します。
- **単一 world 編隊制御**: `multi_uav_formation_controller` + `simulate --num-uavs N` は 1 つの MuJoCo world に `N` 機を配置し、1 組のポートで配列パケットを送受信します（編隊実験の推奨方式）。

</details>

<details>
<summary>パラメータ管理（vehicle_params.json）</summary>

Python と MATLAB の両方が `vehicle_params.json` を参照します。Python 側は `wheeled_uav.template.xml` から `build/generated_xml/wheeled_uav.generated.xml`（`instance_id != 0` は `wheeled_uav.generated.instance_N.xml`）を生成して読み込みます。

#### シミュレーション・ソルバ設定

- 重力・刻み幅・任意ソルバ設定: `simulation.integrator`（`Euler`, `RK4`, `implicit`, `implicitfast`）、`simulation.cone`（`pyramidal`, `elliptic`）、`simulation.iterations`、`simulation.noslip_iterations`。
- 送信間引き・描画周期: `simulation.state_publish_every_n_steps`（既定 `1`、同梱設定は `5` = 200 Hz）、`simulation.viewer_fps`（既定 `60`、物理レートと非同期）。
- 多数機向け: `simulation.physics_threads`（既定 `0`、`N >= 1` で機体別 world を `N` スレッド並列計算）、`simulation.state_format`（`"json"` / `"binary"`）。CLI の `--physics-threads` / `--state-format` で上書き可。
- 起動時フリーズ: `simulation.hold_until_first_command`（既定設定 `true`）は初回指令まで姿勢・初速度を保持（床置きプリセットは `false`）。`--hold-until-first-command` / `--no-hold-until-first-command` で上書き可。`lockstep` では不要。

#### スポーン姿勢・初速度（`drone.initial_spawn`）

- `mode`: `"surface"`（既定・地形接地静定）、`"wall_contact"`（床＋壁。`wall_clearance_m` 既定 5 mm、任意の `b2_body`/`b3_body`。複数機は壁沿いに一列配置し `--spawn-radius` が列の半長。`environment.wall_euler` で壁を回転させた場合は `center_x` を明示）、`"explicit"`（`positions_xy` で任意配置、`center_x` 指定可）。
- `yaw_deg`、`forward_speed` [m/s]、`turn_rate` [rad/s]（全機共通スカラーまたは機体別リスト、既定 `0`）: 世界 z 軸まわり回転、「車軸 × 接触法線」方向の滑りなし転がり初速度、接触法線まわりヨーレートを設定。`hold_until_first_command` 待機中も保持され、`lockstep` では初回状態に反映されます。

#### 機体形状・慣性・車輪

- **慣性基準（`drone.inertial_reference`）**: `"body_only"`（中央ボディのみ、車輪を加算）または `"total_vehicle"`（全機体値から車輪の解析寄与を減算）を必ず明示してください。未指定時は `"body_only"` とみなされ Python（`InertialReferenceWarning`）および MATLAB（`uavsim:Params:inertialReferenceUnset`）が警告を出します。
- **車軸高さ（`drone.wheels.offset_z`、既定 `0`）**: 機体原点から機体 z 方向の車軸位置。`"total_vehicle"` では原点は全機体重心のまま維持され、スポーン位置は車軸基準で配置されます。
- **車輪なし機体**: `drone.wheels.enabled: false`（または `drone.wheels` 省略）で通常マルチコプタになります。車輪関連キー・慣性補正は無視され、surface スポーンでは機体原点を地形法線に合わせて `initial_position.z` に配置します（`wall_contact` では `initial_spawn.center_x` 明示が必要、車輪接触グループは空）。
- **推進系**: アーム長または各ロータ幾何 `actuation.rotors`（位置・推力軸・回転方向・反トルク比）、`max_rotor_thrust`、`thrust_coefficient`、`yaw_moment_ratio`。

#### 接触・摩擦・録画・Fidelity・空力

- **接触パラメータ**: `solref`、任意の `solimp`・`condim`。車輪（`drone.wheels.solimp`/`condim`）と地表（`environment.surface.solimp`/`condim`）はネスト、壁（`environment.wall_solimp`, `environment.wall_condim`）はフラット接頭辞です。
- **摩擦**: `drone.wheels.friction` と `environment.wall_friction` は MuJoCo の 3 要素ベクトル `[sliding, torsional, rolling]`。`drone.wheels.friction` の sliding 値が壁面転がり時の横方向グリップ μ を決めます。
- **オフスクリーン録画（`environment.recording`）**: `width`, `height`, `fps`、任意の `views`（`{azimuth, elevation, distance_scale}` のリストで横並び合成）、`show_contacts: true`（録画内に接触点・接触力を描画。対話ビューア設定には影響しません）。
- **Fidelity / 空力**: `fidelity_mode`, `network_fidelity`, `actuator_dynamics`, `sensor_fidelity`, `logging_config`（`include_contact_details` で per-contact 詳細切替。サマリは常時送信）→ [docs/FIDELITY_MODES.ja.md](docs/FIDELITY_MODES.ja.md)、[docs/AERODYNAMICS.ja.md](docs/AERODYNAMICS.ja.md)。
- **センサ**: MuJoCo センサ名と対象ボディ。

#### コントローラ・編隊の既定値

- **`controller` 節**: `desired_heading`, `position_gain`, `velocity_gain`, `attitude_gain`, `angular_velocity_gain`、および MATLAB / Python 共通ホバー則の大変位セーフティクランプ `position_error_limit_m`（既定 `1.5` m）・`max_tilt_deg`（既定 `35°`、`<= 0` で無効）。
- **`formation` 節**: `num_uavs`, `spawn_radius`, `base_height`, `centroid_target_xy`, `formation_radius`, `centroid_gain`, `formation_gain`, `duration_seconds`, `idle_sleep_seconds`, `status_display_interval`、および `controller` を継承するゲイン／クランプ上書き。
- **編隊ログ**: 既定では統合ファイル `formation_bundle*.mat` のみ保存（`formation_log.logs` および `formation_log.uavs.uav_1` 等で参照）。個別ファイルも残す場合は `multi_uav_formation_controller('formation_log_mode', 'bundle_and_individual')` を指定します。

</details>

<details>
<summary>曲面環境</summary>

`environment.surface` で平面または `z = h(x, y)` 型の曲面を指定できます。日常的な切替は `environment.surface.mode`（`"plane"` / `"floor"`, `"slope"`, `"paraboloid"`, `"sinusoidal"`, `"gaussian"`）を変更するだけです。

```json
"surface": {
  "mode": "slope"
}
```

- `mode` は簡易トグルで、詳細形状は `type`, `plane`, `height_function`, `parameters` が決めます。
- 既定の `follow_surface_for_initial_position = true` により `initial_position.z` は地表からの相対高さになり、曲面へのめり込みを防ぎます。接地初期化では左右車輪からロール角、`dh/dx` から初期ピッチ角を計算し、初期クリアランスは `initial_wheel_contact_clearance`（既定 `0.0001` m）で調整できます。
- `type = "plane"` は通常の MuJoCo plane geom。
- `type = "height_function"` は安全性のため名前付き関数（`flat`, `slope`, `paraboloid`, `sinusoidal`, `gaussian`）のみ受け付けます。平面表現できる `flat`/`slope` は plane geom に自動変換し、非平面は MuJoCo hfield として埋め込みます。`gaussian` では `amplitude`（負でくぼみ）、`center_x`, `center_y`, `sigma_x`, `sigma_y` を指定します。

```json
"surface": {
  "type": "height_function",
  "material": "floor_mat",
  "solref": [0.002, 1.0],
  "contact": {
    "contype": 1,
    "conaffinity": 1
  },
  "height_function": {
    "x_range": [-3.0, 3.0],
    "y_range": [-3.0, 3.0],
    "grid_resolution": [121, 121],
    "name": "slope",
    "parameters": {
      "z_offset": 0.0,
      "slope_x": 0.08,
      "slope_y": 0.0
    }
  }
}
```

</details>

<details>
<summary>固定傾斜ロータと入力モード切替</summary>

固定傾斜ロータは `actuation.rotors` で各ロータの位置・推力軸（自動正規化）・反トルク向き（`spin_sign`: `1` または `-1`）を指定します。

```json
"actuation": {
  "command_mode": "omega",
  "max_rotor_thrust": 20.0,
  "yaw_moment_ratio": 0.02,
  "thrust_coefficient": 2.0e-5,
  "rotors": [
    {
      "name": "fr",
      "position_body": [0.08, -0.1, 0.012],
      "thrust_axis_body": [-0.14834, 0.197905, 0.968912],
      "yaw_moment_ratio": 0.02,
      "spin_sign": 1
    }
  ]
}
```

- 既定の `vehicle_params.json` は全ロータ上向き `[0, 0, 1]` です。約 14.3° 外向き傾斜の例は [vehicle_params.tilted_rotor_example.json](vehicle_params.tilted_rotor_example.json) にあり、`uv run wuav check-model` で確認できます。
- **`actuation.command_mode`**（既定 `"omega"`）:
  - `"thrust"`: MATLAB が `rotor_thrusts` を直接送信。
  - `"omega"`: MATLAB が `rotor_omega = sqrt(T / k_f)` に変換して送信し、Python が `thrust_coefficient` で推力へ戻します。モータ一次遅れ・レート制限は `hil` モードの `actuator_dynamics`（[docs/FIDELITY_MODES.ja.md](docs/FIDELITY_MODES.ja.md)）または全モード対応の `plant.actuation`（上げ下げ別の時定数・指令むだ時間、[docs/PLANT_MODEL.ja.md](docs/PLANT_MODEL.ja.md)）で有効化できます。

</details>

<details>
<summary>MATLAB からの自動起動</summary>

各サンプルコントローラは `'auto_launch', true` で MATLAB から MuJoCo を自動起動できます（デバッグ容易性のため既定は無効、別ターミナル起動を推奨）。

```matlab
hovering_controller('auto_launch', true)
wall_demo_controller('auto_launch', true, 'shutdown_on_exit', true)
```

動作順: (1) `uavsim.Session` が UDP 受信ポートを確保 → (2) ルートに `.venv\Scripts\python.exe` があればそれを使用、無ければ `uv run --project <simulator_root> mujoco-wheeled-uav-simulator simulate ...` にフォールバック。`'shutdown_on_exit', true` でコントローラ終了時にシミュレータも停止します。

</details>

<details>
<summary>ログ保存と解析</summary>

`matlab/shared/simulation_logger.m` が `logs/` 配下（`.gitignore` 対象）に以下のグループで `.mat` を出力します。

| グループ | 内容 |
|---|---|
| `meta` | 保存時刻・保存理由などのメタデータ |
| `config` | 制御ゲイン、配分行列、目標値、実行設定 |
| `state` | 時刻、位置、速度、角速度、姿勢行列 |
| `control` | 各ロータ推力、および（該当時）各ロータ角速度 |
| `reference` | 目標位置 |
| `contact` | 全体およびグループ別（`left_wheel`, `right_wheel`, `surface`, `wall`）サマリ、`details`（相手 geom・位置・貫入量・接触座標系力／トルク・法線力）、曲面接触情報（`surface_contact`, `surface_height`, `surface_normal`） |

- 保存モード（`finalize` / `periodic` / `periodic_and_finalize`）は各コントローラ実装の `uavsim.RunOptions.build_logging_options` で変更できます。
- 各機体の接触データには自機 geom が関わる接触のみ入ります（機体同士の接触は双方に入り、独自 XML で追加した無関係な物体同士の接触は入りません）。MuJoCo の各ステップ接触力をそのまま記録し、衝撃インパルス後処理は行いません。

</details>

<details>
<summary>トラブルシュート</summary>

- **`uv` が見つからない**: インストール後にシェルを開き直してください。
- **MuJoCo ウィンドウが出ない**: GUI を利用できるローカル環境で実行しているか確認してください。
- **MATLAB 起動時のポート競合**: 同一 MATLAB セッション内の古い `udpport` や別コントローラが同じ `instance_id` を使っていないか確認してください（起動時に古い `udpport` の解放を試みます）。
- **自動起動が失敗する**: `.venv` または `uv` で Python 実行経路が通っているか確認してください。

</details>

---

## 補足

- **ルート配置と環境変数**: `vehicle_params.json` と `wheeled_uav.template.xml` はリポジトリ直下に置く前提です。Python 側は `WHEELED_UAV_PARAMS_PATH`・`WHEELED_UAV_XML_TEMPLATE_PATH`・`WHEELED_UAV_GENERATED_XML_DIR` でも上書きできます。
- **見た目用メッシュ（任意・物理への影響なし）**:
  - 機体本体: `drone.mesh.file` に STL を指定（パラメータファイルのディレクトリ → テンプレートのディレクトリの順で相対解決）。未指定時はプリミティブ表示。
  - 車輪・プロペラ: `drone.wheels.mesh.left` / `.right`（車輪と一緒に回転）および `drone.propeller.mesh.cw` / `.ccw`（`spin_sign = 1` → `cw`、`-1` → `ccw`、原点をロータ点 + `pos`、z 軸を推力方向に配置）。CAD 組立から書き出した部品は `pos` / `quat` で組立座標のまま配置でき、`scale`・`rgba`・`contact` は部品別・ブロック一括のどちらでも指定可能。
  - `contact` を指定しない限り接触・質量を持たず、物理計算はビット単位で同一です。元プリミティブをビューアで隠すには `drone.wheels.contact.group` と `drone.propeller.group` を `3` に設定します（MuJoCo は既定でグループ 0〜2 を表示、キー `3` で切替）。
- **ネットワーク既定**: UDP 既定は `127.0.0.1` です（リモート／HIL は `--bind-ip` / `--state-target-ip` / `--target-ip` で上書き）。

## Citation・ライセンス

研究で利用する場合は [CITATION.cff](CITATION.cff)（GitHub の **Cite this repository** ボタン）を用いて引用してください。物理エンジン [MuJoCo](https://mujoco.org/) の引用は MuJoCo 公式ドキュメントに従ってください。

本プロジェクトは [MIT License](LICENSE) で公開しています。
