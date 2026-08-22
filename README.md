# toio_fleet_adapter

[![colcon-test](https://github.com/atinfinity/toio_fleet_adapter/actions/workflows/colcon-test.yml/badge.svg)](https://github.com/atinfinity/toio_fleet_adapter/actions/workflows/colcon-test.yml)

toio Core Cube用のOpen-RMFフリートアダプタ(EasyFullControl API)。
複数のtoioをRMFのタスク割当・交通調停の下で運用する。

## 対応環境

- Ubuntu 24.04
- ROS 2 Jazzy(対応ディストリはJazzyのみ)
- Open-RMF(`rmf_fleet_adapter_python` のEasyFullControl APIを使用)
- Nav2(`NavigateToPose` アクション)

## 関連パッケージとの関係

本パッケージはRMFとNav2の間に立つ「フリートアダプタ」であり、地図資材・Nav2設定・
ロボット本体は持たない。通常は [toio_rmf_bringup](https://github.com/atinfinity/toio_rmf_bringup)
から一括起動される。

```mermaid
flowchart LR
    RMF["Open-RMF コア<br/>rmf_traffic_ros2 / rmf_task_ros2<br/>(apt: ros-jazzy-*)"]
    MAPS["toio_rmf_maps<br/>nav_graphs/0.yaml"]
    FA["<b>toio_fleet_adapter</b><br/>EasyFullControl"]
    NAV["toio_navigation<br/>Nav2"]
    REAL["toio_ros2<br/>実機BLEブリッジ"]
    SIM["toio_gazebo / toio_description<br/>シミュレーション"]
    BRINGUP["toio_rmf_bringup<br/>一括起動"]

    RMF <-->|"タスク割当・交通調停<br/>(EasyFullControl API)"| FA
    MAPS -->|"navグラフ読込"| FA
    FA -->|"/toioN/navigate_to_pose"| NAV
    NAV -->|cmd_vel| REAL
    NAV -->|cmd_vel| SIM
    REAL -.->|"/toioN/toio/pose<br/>/toioN/toio/battery_state"| FA
    SIM -.->|"TF map -> toioN/center"| FA
    BRINGUP -.->|launch| FA
    BRINGUP -.->|launch| NAV
```

| パッケージ | 入手方法 | 本パッケージとの関係 |
|---|---|---|
| Open-RMF一式 | apt (`ros-jazzy-rmf-dev` ほか) | EasyFullControl APIでタスク・交通調停を受ける |
| [toio_rmf_maps](https://github.com/atinfinity/toio_rmf_maps) | ソース | navグラフ(`-n` 引数)を提供。RMF座標系=Nav2 map座標系の根拠 |
| `toio_navigation` | ソース (`jazzy`) | `NavigateToPose` の相手。ロボット毎に名前空間付きで起動 |
| `toio_ros2` | ソース (`jazzy`) | 実機。pose / battery_state の発行元(シミュレーション時は不要) |
| `toio_gazebo` / `toio_description` | ソース | シミュレーション。poseはTFフォールバックで取得 |
| [toio_rmf_bringup](https://github.com/atinfinity/toio_rmf_bringup) | ソース | 本アダプタを含む全体の一括起動 |

## 構成

```
toio_fleet_adapter/
├── fleet_adapter.py     # main: FleetConfiguration読込 → add_easy_fleet → 状態更新ループ(10Hz)
├── robot_adapter.py     # EasyFullControlコールバック(navigate/stop/execute_action)
├── nav2_bridge.py       # ロボット毎のNav2接続層(rmf_demosのREST層を置換)+ 後退脱出
└── ros_connections.py   # フリート共通ROSインタフェース(レーン閉鎖・速度制限・action notice)
```

- RMF→ロボット: 名前空間付き `NavigateToPose` アクション(`/toioN/navigate_to_pose`)。
  ドック時のみ、到着後に `/toioN/dock_to_pose`(toio_ros2)で精密停車する
- ロボット→RMF: `/toioN/toio/pose`(実機)または TF `map -> toioN/center`(シミュレーション
  フォールバック)、`/toioN/toio/battery_state`(`percentage` 0.0-1.0 をSoCとして使用)
- RMF座標系 = Nav2 map座標系(恒等変換)のため座標変換なし
  ([toio_rmf_maps](https://github.com/atinfinity/toio_rmf_maps) 参照)
- BLE切断中(pose途絶)は状態報告を停止し、復帰後に再開
- Nav2ゴール失敗時は新しいcmd_idで自動リトライ(古い結果の誤完了を世代IDで防止)
- Nav2が連続失敗する場合(他機のコストマップ内で停止しプランナが経路を引けない等)は
  cmd_vel直接発行で短く後退して脱出する(`escape` 設定。マット外へ出ない範囲でのみ実行)
- `delivery_pickup` / `delivery_dropoff` はキューブが搬送できないため、LED点灯+チャイムで
  その場保持するタイムドアクションとして実装(`actions` 設定)
- レーン閉鎖(`lane_closure_requests`)・速度制限(`speed_limit_requests`)・
  `action_execution_notice` を rmf_fleet_msgs トピックで受け付ける(ros_connections.py)

## 設定

設定ファイルは `config/toio_fleet_config_a3.yaml`(A3マット用)と `_a4.yaml`(A4マット用)。
`-c` で指定する。1つのYAMLに読み手の異なる2つのセクションが入っている。

| セクション | 読み手 | 内容 |
|---|---|---|
| `rmf_fleet:` | Open-RMF(`FleetConfiguration.from_config_files()`) | EasyFullControlの標準スキーマ |
| `toio:` | 本アダプタ(`fleet_adapter.py`) | RMF側からは無視される。toio固有の設定 |

### `rmf_fleet:` — 1/10スケールへの調整

toioは32mm角、A3マットは0.42 x 0.30 mで、いずれもRMFの想定するメートルスケールの約1/10。
幾何量をデフォルトのままにするとレーンへのマージや到達判定が成立しないため、
以下を縮小してある。

| キー | 値 | 意味 |
|---|---|---|
| `profile.footprint` | 0.023 | 32mm角キューブの外接半径 [m] |
| `profile.vicinity` | 0.06 | 他機を回避し始める半径 [m] |
| `limits.linear` | [0.1, 0.3] | 速度 [m/s] / 加速度 [m/s²] |
| `max_merge_waypoint_distance` | 0.02 | この距離内なら頂点上とみなす [m] |
| `max_merge_lane_distance` | 0.06 | この距離内ならレーン上とみなす [m](実測に基づく。下限・上限の根拠はconfigのコメント参照) |
| `min_lane_length` | 0.005 | これより短いレーンを無視する閾値 [m] |

`battery_system` / `mechanical_system` も実機の値(3.7 V、0.13 Ah、61 g)に合わせてあり、
`account_for_battery_drain: true` によりRMFのタスク計画で消費電力が考慮される。

### `toio:` — 本アダプタ固有

| キー | 既定値 | 意味 |
|---|---|---|
| `robot_state_update_frequency` | 10.0 | RMFへ状態を報告する周期 [Hz] |
| `pose_timeout` | 5.0 | poseがこの秒数途絶したら状態報告を停止する(BLE切断対策)[s] |
| `robots.<名前>.namespace` | ロボット名 | トピック/アクションの接頭辞(`/toio1/navigate_to_pose` など) |
| `robots.<名前>.map` | `"L1"` | RMF側のマップ(階)名 |
| `dock.enabled` | `true` | dock付きdestinationを2フェーズで処理する。`false` なら通常のNav2ゴール扱い |
| `dock.server_timeout` | 1.0 | `/toioN/dock_to_pose` を待つ上限 [s]。不在の判定は30秒キャッシュされる |
| `dock.override_schedule` | `false` | ドック中の姿勢をRMFスケジュールに予約する。他機の割り込みは防げるが、コマンド完了ごとにreplanを誘発する |
| `dock.hold` | 10.0 | その予約の保持時間 [s](`override_schedule: true` のときのみ) |
| `dock.peer_clearance` | 0.05 | dock姿勢からこの距離以内に他機が居る(または位置不明の機がある)ならフェーズ2をスキップする [m] |
| `robots.<名前>.base_frame` | `<namespace>/center` | TFフォールバック時に参照するフレーム |
| `actions.<カテゴリ>.duration` | 3.0 | タイムドアクションの保持時間 [s] |
| `actions.<カテゴリ>.color` | 緑 | 保持中に点灯するLED色(r/g/b 各0.0-1.0) |
| `actions.<カテゴリ>.sound` | 6 | 保持開始時に鳴らす効果音ID(toio_ros2参照) |
| `wait_for_action_notice` | `false` | 未知のアクションを即完了せず、`action_execution_notice` での完了通知を待つ |
| `escape.after_failures` | 2 | 後退脱出を始めるNav2連続失敗回数 |
| `escape.speed` | 0.05 | 後退速度 [m/s] |
| `escape.duration` | 2.0 | 後退時間 [s](実機実測で約0.058 m) |
| `escape.max_attempts` | 3 | ロボット毎の脱出回数上限(ゴール成功でリセット) |
| `escape.bounds` | なし | 後退後の位置がこの範囲 `[x_min, y_min, x_max, y_max]` を出るなら脱出しない(マット外逸走防止。マット毎に設定) |

`toio.robots:` のキーは `rmf_fleet.robots:` と同じロボット名にする(RMFが認識した名前で引くため)。
ロボットを増やすときは両方のセクションに追記する。

なお現状A3用とA4用で異なるのは、冒頭コメントの対象マット記述、`dock.enabled`
(A4のみ`true`)、`escape.bounds`(マット寸法依存)の3点のみ。マットの切り替えは
実質的に `-n` で渡すnavグラフで行う。

### ドック(A4のみ)

Open-RMFに独立したdockコールバックは無い。navグラフのレーンにDockイベントがあると、
**同じnavigateコールバック**が `destination.dock` 付きで呼ばれ、そのレーンの走行全体が
アダプタの担当になる。本アダプタはこれを2フェーズに分ける。

1. Nav2 の `NavigateToPose` で目的地(=dockレーンの終点waypoint、姿勢はレーンの向き)まで走る
2. 到着後、`/toioN/dock_to_pose` でキューブ内蔵のPosition IDターゲット走行に精密停車させる

`/toioN/dock_to_pose` が居ない環境(Gazebo、または旧いtoio_ros2)ではフェーズ1の到達を
もって完了とする。フェーズ2の失敗も同様で、ロボットは既にwaypointに着いているため
タスクは失敗させない。

**キューブ内蔵の走行はコストマップを見ない**。Nav2 が他機を避けるのに使っている情報が
一切効かず、目標に何か居ればそのまま押し込む。実機で衝突を起こしたのがこの経路なので、
フェーズ2に入る前に `dock.peer_clearance` 以内に他機が居ないかを確認し、居る場合
(および位置が不明な機がある場合)はフェーズ2をスキップする。マップ側でもチャージャーを
通過経路から外してあるが(toio_rmf_maps のスパー構成)、これはその安全弁。

dockが設定されているのは **A4のみ**。A3は双方向レーンのため同じdock名が2本のレーンに
付いてしまい、`add_easy_fleet` がフリートの追加自体を拒否する
([toio_rmf_maps](https://github.com/atinfinity/toio_rmf_maps) の `docs/maps.md` 参照)。

## 起動

通常は [toio_rmf_bringup](https://github.com/atinfinity/toio_rmf_bringup) から一括起動。単体では:

```bash
ros2 run toio_fleet_adapter fleet_adapter \
  -c config/toio_fleet_config_a3.yaml \
  -n <toio_rmf_maps>/maps/toio_a3/nav_graphs/0.yaml -sim
```

## テスト

```bash
colcon test --packages-select toio_fleet_adapter
```

モックのNav2/dockアクションサーバを使った単体テスト56本 + flake8/pep257。
