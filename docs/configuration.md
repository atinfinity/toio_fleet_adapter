# 設定ファイル

設定ファイルは `config/toio_fleet_config_a3.yaml`(A3マット用)と `_a4.yaml`(A4マット用)。
起動時に `-c` で指定する。1つのYAMLに読み手の異なる2つのセクションが入っている。

| セクション | 読み手 | 内容 |
|---|---|---|
| `rmf_fleet:` | Open-RMF(`FleetConfiguration.from_config_files()`) | EasyFullControlの標準スキーマ |
| `toio:` | 本アダプタ(`fleet_adapter.py`) | RMF側からは無視される。toio固有の設定 |

## `rmf_fleet:` — 1/10スケールへの調整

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

## `toio:` — 本アダプタ固有

| キー | 既定値 | 意味 |
|---|---|---|
| `robot_state_update_frequency` | 10.0 | RMFへ状態を報告する周期 [Hz] |
| `pose_timeout` | 5.0 | poseがこの秒数途絶したら状態報告を停止する(BLE切断対策)[s] |
| `robots.<名前>.namespace` | ロボット名 | トピック/アクションの接頭辞(`/toio1/navigate_to_pose` など) |
| `robots.<名前>.map` | `"L1"` | RMF側のマップ(階)名 |
| `robots.<名前>.base_frame` | `<namespace>/center` | TFフォールバック時に参照するフレーム |
| `dock.enabled` | `true` | dock付きdestinationを2フェーズで処理する。`false` なら通常のNav2ゴール扱い |
| `dock.server_timeout` | 1.0 | `/toioN/dock_to_pose` を待つ上限 [s]。不在の判定は30秒キャッシュされる |
| `dock.override_schedule` | `false` | ドック中の姿勢をRMFスケジュールに予約する。他機の割り込みは防げるが、コマンド完了ごとにreplanを誘発する |
| `dock.hold` | 10.0 | その予約の保持時間 [s](`override_schedule: true` のときのみ) |
| `dock.peer_clearance` | 0.05 | dock姿勢からこの距離以内に他機が居る(または一度報告したあと位置を見失った機がある)ならフェーズ2をスキップする [m]。起動以来一度も位置を報告していない機は無視する |
| `actions.<カテゴリ>.duration` | 3.0 | タイムドアクションの保持時間 [s] |
| `actions.<カテゴリ>.color` | 緑 | 保持中に点灯するLED色(r/g/b 各0.0-1.0) |
| `actions.<カテゴリ>.sound` | 6 | 保持開始時に鳴らす効果音ID(toio_ros2参照) |
| `wait_for_action_notice` | `false` | 未知のアクションを即完了せず、`action_execution_notice` での完了通知を待つ |
| `escape.after_failures` | 2 | 後退脱出を始めるNav2連続失敗回数 |
| `escape.speed` | 0.05 | 後退速度 [m/s] |
| `escape.duration` | 2.0 | 後退時間 [s](実機実測で約0.058 m) |
| `escape.max_attempts` | 3 | ロボット毎の脱出回数上限(ゴール成功でリセット) |
| `escape.bounds` | なし | 後退後の位置がこの範囲 `[x_min, y_min, x_max, y_max]` を出るなら脱出しない(マット外逸走防止。マット毎に設定) |
| `navigate_retry.initial_delay` | 1.0 | Nav2ゴールが続けて失敗したときの再発行待ち [s]。最初の1回は待たずに再発行する(一時的な失敗でタスクを止めないため) |
| `navigate_retry.max_delay` | 5.0 | 待ち時間の上限 [s] |
| `navigate_retry.backoff` | 2.0 | 連続失敗ごとの待ち時間の倍率。ゴール成功または新しいコマンドでリセット |

`dock.*` の動作については [docking.md](docking.md) を参照。

## ロボットを増やすとき

`toio.robots:` のキーは `rmf_fleet.robots:` と同じロボット名にする(RMFが認識した名前で引くため)。
ロボットを増やすときは両方のセクションに追記する。

## A3用とA4用の違い

現状A3用とA4用で異なるのは、冒頭コメントの対象マット記述、`dock.enabled`
(A4のみ`true`)、`escape.bounds`(マット寸法依存)の3点のみ。マットの切り替えは
実質的に `-n` で渡すnavグラフで行う。
