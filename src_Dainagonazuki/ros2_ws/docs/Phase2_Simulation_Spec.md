# ROS 2 Architecture Specification (Phase 2: Flatland Simulation Integration)

## Executive Summary
This document defines the architecture and communication routing for integrating the Phase 1 ROS 2 nodes with the **Flatland 2D Simulator**. The primary goal is to validate the movement and behavior logic of a single RoboCup MSL robot in a simulated environment, strictly adhering to the "Sim-to-Real" principle. The core AI (`behavior_node`) and Perception (`vision_node`) will remain completely unaware that they are running in a simulator.

## 1. Directory Structure (Flatland Models & World)
We will create a new package `musashi_simulation` dedicated to holding the simulator configuration files and launch scripts.

```text
ros2_ws/src/musashi_simulation/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── simulation.launch.py       # シミュレータとプレイヤノードを統合するLaunchファイル
├── world/
│   └── msl_field.yaml             # RoboCup MSL公式ルールのフィールド定義（壁、ライン等）
└── models/
    └── omni_robot.yaml            # 3輪/4輪オムニホイールロボットの物理モデル、フットプリント、プラグイン定義
```

## 2. Node Communication Routing (Sim-to-Real)
実機環境では `hardware_node` (HAL) が `/cmd_vel` を受け取り、モータへ指令を出し、エンコーダから得た `/odom` を公開します。
シミュレーション環境において「コアノードを無変更のまま動作させる」ためには、以下のルーティング戦略を採用します。

### ルーティング戦略：Simulator as HAL
Flatlandシミュレータ（`flatland_server`）自体が、仮想的な `hardware_node` として振る舞います。

| Topic | Publisher in Sim | Subscriber in Sim | Description |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `/behavior_node` | `/flatland_server` | Behaviorが出力する目標速度をFlatlandのオムニプラグインが直接受信し、ロボットモデルを動かします。 |
| `/odom` | `/flatland_server` | `/vision_node`, `/behavior_node` | Flatlandが計算した仮想ロボットのオドメトリを配信します。 |
| `/tf` (map -> odom) | `/vision_node` | `rviz2` 等 | 自己位置推定の結果は実機同様Visionノードが出力します。 |
| `/tf` (odom -> base_link)| `/flatland_server` | `rviz2`, Vision等 | Flatlandがシミュレートしたロボットの物理位置に基づくTFを出力します。 |

> [!TIP]
> **hardware_node の取り扱い**
> シミュレーション起動時は、実機のシリアルポートやハードウェアAPIを叩く `hardware_node` は起動から**除外**します（または `use_sim_time=true` のパラメータ判定でモータ通信処理をバイパスする `sim_mode` に移行させます）。これにより、Behavior等は「実機かシミュレータか」を一切意識することなく `/cmd_vel` をPublishし続けることが可能です。

## 3. Unified Launch File 構成案
`simulation.launch.py` は、以下のプロセスを順に起動します。

1. **Flatland Server**: `world/msl_field.yaml` を読み込んでシミュレータを起動。
2. **Robot Spawner**: Flatlandのサービスを呼び出し、`models/omni_robot.yaml` を指定位置（例：キックオフ位置）にスポーンさせる。
3. **Player Nodes**: `musashi_vision` と `musashi_behavior` を起動。(`use_sim_time:=True` パラメータを付与し、ROS 2のシミュレーション時間に同期させます)
4. **RViz2 (Optional)**: デバッグ用にTFやロボットモデルを可視化。

---
> [!IMPORTANT]
> **Approval Required**
> Robotics Systems Architect (@architect) として、Flatlandシミュレータ統合のためのアーキテクチャ設計を完了し、待機しています。
> 上記の「Simulator as HAL（Flatlandを仮想ハードウェアノードとして扱う）」ルーティング方針およびディレクトリ構成について、承認（Approve）いただけますでしょうか？
