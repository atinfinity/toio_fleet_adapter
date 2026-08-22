# toio_fleet_adapter

[![colcon-test](https://github.com/atinfinity/toio_fleet_adapter/actions/workflows/colcon-test.yml/badge.svg)](https://github.com/atinfinity/toio_fleet_adapter/actions/workflows/colcon-test.yml)

toio Core Cube用のOpen-RMFフリートアダプタ(EasyFullControl API)。
複数のtoioをRMFのタスク割当・交通調停の下で運用する。

RMFとNav2の間に立つ「フリートアダプタ」であり、地図資材・Nav2設定・ロボット本体は持たない。
通常は [toio_rmf_bringup](https://github.com/atinfinity/toio_rmf_bringup) から一括起動される。

## 対応環境

- Ubuntu 24.04
- ROS 2 Jazzy(対応ディストリはJazzyのみ)
- Open-RMF(`rmf_fleet_adapter_python` のEasyFullControl APIを使用)
- Nav2(`NavigateToPose` アクション)

## 起動

通常は [toio_rmf_bringup](https://github.com/atinfinity/toio_rmf_bringup) から一括起動。単体では:

```bash
ros2 run toio_fleet_adapter fleet_adapter \
  -c config/toio_fleet_config_a3.yaml \
  -n <toio_rmf_maps>/maps/toio_a3/nav_graphs/0.yaml -sim
```

設定ファイルは `config/toio_fleet_config_a3.yaml`(A3マット用)と `_a4.yaml`(A4マット用)。

## テスト

```bash
colcon test --packages-select toio_fleet_adapter
```

モックのNav2/dockアクションサーバを使った単体テスト56本 + flake8/pep257。

## ドキュメント

| ドキュメント | 内容 |
|---|---|
| [docs/architecture.md](docs/architecture.md) | 関連パッケージとの関係、ソース構成、動作の要点 |
| [docs/configuration.md](docs/configuration.md) | 設定ファイル(`rmf_fleet:` / `toio:`)の全項目 |
| [docs/docking.md](docs/docking.md) | ドック(精密停車)の仕組みと注意点 |
