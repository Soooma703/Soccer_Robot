# Soccer_Robot（Hibikino-Musashi サッカーロボット）

RoboCup 中型ロボットリーグ（MSL）向けのサッカーロボット「Hibikino-Musashi」のソフトウェアです。
もともと Windows 用に書かれていたプログラムを ROS 2 に移し、Isaac Sim の 3D シミュレーションで
5 対 5 の試合を動かせるようにしています。さらに、5 対 5 の戦術を強化した Ver2 を作っています。

最終的な目標は、シミュレーションで作った戦術を実機でもそのまま使えるようにすること（sim to real）です。

## ブランチとタグ

| 名前 | 種類 | 中身 |
|---|---|---|
| `main` | ブランチ | 移行前の元のコード（Windows 版、2026-06-10 時点）と、この説明。ROS 2 のコードは入っていません。 |
| `ros2-migration` | ブランチ | ROS 2 への移行と、Isaac Sim での 5 対 5（CAD の見た目のロボット 10 台、約 38 FPS）。 |
| `ros2-legacy-v1` | タグ | **Ver1**。元の戦術をそのまま ROS 2 に移した版。Ver2 と比べるときの基準です。 |
| `ver2-tactics` | ブランチ | **Ver2**。5 対 5 の戦術の強化版（タイムマージン理論、Isaac の実測値に合わせたパス、色分けの印、黒い板、観客席）。開発記録は `docs/開発記録.md`。 |
| `claude/project-thread-5lkpya` | ブランチ（作業中） | `ver2-tactics` に、**クラウドで動く簡易 3D シミュ（MuJoCo、GPU 不要）**を足したもの。Ver1/Ver2 の本物の戦術コードで 5 分の試合が約 4 秒。Isaac と同じ場面を比べるシナリオ、改善中の Ver2 も入ります。 |
| `claude/project-thread-g7qvyt` | ブランチ（取り込み済み） | Isaac Sim の観客席（見た目だけ、`--venue full|stands|off`）。`ver2-tactics` に取り込み済みです。 |

`claude/` で始まるブランチは作業中のもので、確認が済んだら `ver2-tactics` に取り込みます。
コードを見るときや動かすときは、`ver2-tactics`（最新の安定版）か `ros2-legacy-v1`（Ver1）に切り替えてください。

```bash
git clone https://github.com/Soooma703/Soccer_Robot.git
cd Soccer_Robot
git checkout ver2-tactics   # Ver1 を見るときは git checkout ros2-legacy-v1
```

## フォルダ構成

```
src_Dainagonazuki/
├── behavior/ vision/ hardware/ ...   元の Windows 版のコード（触らずに残しています）
├── 3rdparty/                          元の Windows 版が使うライブラリ（opencv 2.4 など）
└── ros2_ws/                           ROS 2 版
    ├── src/player/musashi_behavior    戦術（Ver1 と Ver2。strategy パラメータで切り替え）
    ├── src/player/musashi_bringup     起動ファイル（sim_two_teams.launch.py で 5 対 5）
    ├── src/player/musashi_sim_support シミュレーション用の補助ノード（mock_sim など）
    ├── src/shared/                    メッセージ定義など、共通のパッケージ
    ├── sim/isaac/                     Isaac Sim 側のスクリプト（Windows で動かす）
    ├── tools/                         ビルド・試合・評価用のスクリプト
    └── docs/                          設計資料
```

## 必要な環境

- Windows 11 と WSL2 の Ubuntu 22.04
- ROS 2 Humble（WSL 側）
- Isaac Sim 6.2.0（Windows 側、`C:\isaacsim` に置く想定）。3D で動かすときだけ必要です
- 動作確認した PC: RTX 4060 Laptop 8 GB、Ryzen 9 7940HS、メモリ 16 GB

## 動かし方

以下は `ros2_ws/tools/` で実行します。

### 1. ROS 2 Humble を入れる（最初の 1 回だけ）

```bash
sudo bash setup_wsl_humble.sh
```

### 2. ビルドする

```bash
bash build_wsl.sh
```

ソースは Windows 側のこのリポジトリに置いたまま、ビルド結果は WSL の `~/musashi_ws` に作られます。

### 3. Isaac Sim なしで 5 対 5 を試す

簡易シミュレーター（mock_sim）で 2 チーム × 5 台を動かし、キックオフから試合を始めて結果を表示します。

```bash
bash sim_smoke_test.sh 5 30        # 1 チーム 5 台、30 秒
```

### 4. Isaac Sim で 5 対 5 を動かす

1. Windows 側で Isaac Sim を起動します（`ros2_ws/sim/isaac` で実行）。

   ```bat
   isaac_python_humble.bat isaac_5v5.py --robots-per-team 5
   ```

2. WSL 側でロボットのプログラムを起動します。

   ```bash
   bash sim_smoke_test.sh 5 120 false
   ```

   直接起動する場合は `ros2 launch musashi_bringup sim_two_teams.launch.py` です。
   `blue_strategy:=v2` のように指定すると、チームごとに Ver1（`v1`）と Ver2（`v2`）を切り替えられます。

ロボットの 3D モデル（URDF と STL）はこのリポジトリには入っていません。
準備の手順は `ros2_ws/sim/isaac/README.md` を見てください。

### 5. Ver2 と Ver1 を大量に対戦させて比べる

画面を出さない高速な試合（arena）で、色を入れ替えながら何試合も行い、勝敗をまとめます。

```bash
bash arena_eval.sh v2 v1 10 600 /tmp/v2_vs_v1.jsonl 6
```

センサーのノイズや通信の遅れ、相手の戦い方を変えたときの強さは `arena_robust.py` で調べられます。

### 6. クラウドや PC で簡易 3D の試合を回す（`claude/project-thread-5lkpya` ブランチ）

GPU も ROS も不要です。`pip install mujoco` のあと、`ros2_ws` で実行します。

```bash
bash tools/build_arena3d.sh                                   # build_arena/ にビルド
python3 tools/arena3d_eval.py --seeds 16 --conds clean,real   # Ver2 対 Ver1 を色を入れ替えて 32 試合
python3 tools/arena3d_scenarios.py                            # Isaac との比較用シナリオ
```

コート、ロボットの当たり形状、ボールの持ち方とキックは Isaac の 5 対 5 と同じ式です。
場外はスローイン・ゴールキック・コーナーで再開します。見た目は簡易描画です（`sim/mujoco/render_trace.py` で動画にできます）。

## Ver2 で目指していること

勝つことだけが目的ではありません。次のような、実機でも通用して人と一緒に楽しめる戦術を目指しています。

- センサーのノイズや遅れ、いろいろな相手に対しても崩れにくい
- パスがつながる
- 激しい接触が少ない
- シミュレーターの穴を突くプレー（遠くからのシュートでゴールキーパーを抜くなど）に頼らない
