# ドック(A4のみ)

Open-RMFに独立したdockコールバックは無い。navグラフのレーンにDockイベントがあると、
**同じnavigateコールバック**が `destination.dock` 付きで呼ばれ、そのレーンの走行全体が
アダプタの担当になる。本アダプタはこれを2フェーズに分ける。

1. Nav2 の `NavigateToPose` で目的地(=dockレーンの終点waypoint、姿勢はレーンの向き)まで走る
2. 到着後、`/toioN/dock_to_pose` でキューブ内蔵のPosition IDターゲット走行に精密停車させる

`/toioN/dock_to_pose` が居ない環境(Gazebo、または旧いtoio_ros2)ではフェーズ1の到達を
もって完了とする。フェーズ2の失敗も同様で、ロボットは既にwaypointに着いているため
タスクは失敗させない。

## 他機との衝突防止

**キューブ内蔵の走行はコストマップを見ない**。Nav2 が他機を避けるのに使っている情報が
一切効かず、目標に何か居ればそのまま押し込む。実機で衝突を起こしたのがこの経路なので、
フェーズ2に入る前に `dock.peer_clearance` 以内に他機が居ないかを確認し、居る場合
(および位置が不明な機がある場合)はフェーズ2をスキップする。マップ側でもチャージャーを
通過経路から外してあるが(toio_rmf_maps のスパー構成)、これはその安全弁。

「位置が不明」は**一度は位置を報告したあとで見失った機**(持ち上げ・BLE 切断など。
どこに居るか分からないので安全側に倒す)に限る。設定には居るが起動以来一度も位置を
報告していない機(電源が入っていない、マットに乗っていない)は居ないものとして扱う。
そうしないと、キューブ1台だけで動かすたびに dock がスキップされて停止精度が
Nav2 だけの 11〜12 mm に落ちる([#22](https://github.com/atinfinity/toio_fleet_adapter/issues/22))。

## A3でdockを使わない理由

dockが設定されているのは **A4のみ**。A3は双方向レーンのため同じdock名が2本のレーンに
付いてしまい、`add_easy_fleet` がフリートの追加自体を拒否する
([toio_rmf_maps](https://github.com/atinfinity/toio_rmf_maps) の `docs/maps.md` 参照)。

関連する設定項目(`dock.*`)は [configuration.md](configuration.md) を参照。
