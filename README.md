# toio_fleet_adapter

toio Core Cube用のOpen-RMFフリートアダプタ(EasyFullControl API)。
複数のtoioをRMFのタスク割当・交通調停の下で運用する。

## 構成

```
toio_fleet_adapter/
├── fleet_adapter.py   # main: FleetConfiguration読込 → add_easy_fleet → 状態更新ループ(10Hz)
├── robot_adapter.py   # EasyFullControlコールバック(navigate/stop/execute_action)
└── nav2_bridge.py     # ロボット毎のNav2接続層(rmf_demosのREST層を置換)
```

- RMF→ロボット: 名前空間付き `NavigateToPose` アクション(`/toioN/navigate_to_pose`)
- ロボット→RMF: `/toioN/toio/pose`(実機)または TF `map -> toioN/center`(シミュレーション
  フォールバック)、`/toioN/toio/battery_state`(`percentage` 0.0-1.0 をSoCとして使用)
- RMF座標系 = Nav2 map座標系(恒等変換)のため座標変換なし
  ([toio_rmf_maps](https://github.com/atinfinity/toio_rmf_maps) 参照)
- BLE切断中(pose途絶)は状態報告を停止し、復帰後に再開
- Nav2ゴール失敗時は新しいcmd_idで自動リトライ(古い結果の誤完了を世代IDで防止)

## 設定

`config/toio_fleet_config_a3.yaml` / `_a4.yaml`:
`rmf_fleet:` セクションはEasyFullControlの標準スキーマ(footprint 0.023 m、
linear 0.1 m/s など1/10スケール調整済み)。`toio:` セクションは本アダプタ固有
(ロボット毎のnamespace、バッテリー満充電値、pose_timeout)。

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

モックNav2アクションサーバを使った単体テスト13本 + flake8/pep257。
