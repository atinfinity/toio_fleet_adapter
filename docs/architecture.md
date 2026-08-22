# 構成と関連パッケージ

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

## ソース構成

```
toio_fleet_adapter/
├── fleet_adapter.py     # main: FleetConfiguration読込 → add_easy_fleet → 状態更新ループ(10Hz)
├── robot_adapter.py     # EasyFullControlコールバック(navigate/stop/execute_action)
├── nav2_bridge.py       # ロボット毎のNav2接続層(rmf_demosのREST層を置換)+ 後退脱出
└── ros_connections.py   # フリート共通ROSインタフェース(レーン閉鎖・速度制限・action notice)
```

## 動作の要点

- RMF→ロボット: 名前空間付き `NavigateToPose` アクション(`/toioN/navigate_to_pose`)。
  ドック時のみ、到着後に `/toioN/dock_to_pose`(toio_ros2)で精密停車する
  (詳細は [docking.md](docking.md))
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

設定項目の一覧は [configuration.md](configuration.md) を参照。
