# Soccer_Robot（Hibikino-Musashi サッカーロボット）

RoboCup 中型ロボットリーグ（MSL）向けのサッカーロボット「Hibikino-Musashi」のソフトウェアです。
もともと Windows 用に書かれていたプログラムを ROS 2 に移し、Isaac Sim の 3D シミュレーションで
5 対 5 の試合を動かせるようにしています。さらに、5 対 5 の戦術を強化した Ver2 を作っています。

最終的な目標は、シミュレーションで作った戦術を実機でもそのまま使えるようにすること（sim to real）です。

## ブランチとタグ

ブランチは 4 つ、タグは 1 つです（2026-12-15 時点）。下ほど新しい内容です。

| 名前 | 種類 | 中身 | 最終更新 |
|---|---|---|---|
| `main` | ブランチ | 移行前の元のコード（Windows 版、2026-06-10 時点）と、この説明だけ。ROS 2 のコードは入っていません。 | 12/15（説明の更新） |
| `ros2-migration` | ブランチ | ROS 2 への移行と、Isaac Sim での 5 対 5（CAD の見た目のロボット 10 台、約 38 FPS）。中身は Ver1 のタグと同じです。 | 12/9 |
| `ros2-legacy-v1` | タグ | **Ver1**。元の戦術をそのまま ROS 2 に移した版。`ros2-migration` の最後と同じ場所に付いています。Ver2 と比べるときの基準です。 | 12/9 |
| `ver2-tactics` | ブランチ | **Ver2（Isaac で動かしてきた版）**。`ros2-migration` にタイムマージン理論の戦術、Isaac の実測値に合わせたパス、色分けの印、黒い板、観客席を足したもの。Isaac Sim で見るときはこれ。 | 12/10 |
| `claude/project-thread-5lkpya` | ブランチ（作業中・一番新しい） | `ver2-tactics` に、**クラウドや PC で動く簡易 3D シミュ（MuJoCo、GPU 不要）**と、そこで改善を重ねた **最新の Ver2** を足したもの（`ver2-tactics` より 23 コミット先）。5 分の試合が約 4 秒で、400 試合を PC で約 7 分で評価できます。開発記録は `docs/開発記録.md`。 | 12/11 |

### いまの実力（最新の Ver2 対 Ver1、簡易 3D シミュで 400 試合）

| 条件 | 結果 | 平均得点 |
|---|---|---|
| 実機に近い乱れあり（ノイズ・見失い・遅れ・キックのぶれ） | 約 351〜362 勝 / 400 | 約 2.4〜2.65 点（失点 約 0.4） |
| 乱れなし | 約 260 勝 / 400（引き分けが多い） | 約 1.1 点（失点 約 0.15） |

- 相手のリスタートで先にボールに触る反則を直したので、以前より点差は小さくなっています（以前の大勝の多くは反則によるものでした）。
- 96 試合では偶然の差が大きいので、採用するかどうかは 400 試合で決めています。
- 次の課題は、パスを減らさずに強くすること（相手を速めに見積もるようにしてから、保持 1 回あたりのパスが 0.43 → 0.34 本に減りました）。

`claude/` で始まるブランチは作業中のもので、Isaac での確認が済んだら `ver2-tactics` に取り込みます（まだ取り込んでいません）。
コードを見るときや動かすときは、目的に合わせて切り替えてください。

- 最新の Ver2 と簡易 3D シミュ：`claude/project-thread-5lkpya`
- Isaac で動かしてきた Ver2：`ver2-tactics`
- Ver1：`ros2-legacy-v1`

```bash
git clone https://github.com/Soooma703/Soccer_Robot.git
cd Soccer_Robot
git checkout claude/project-thread-5lkpya   # 最新の Ver2 と簡易 3D シミュ
# git checkout ver2-tactics               # Isaac で動かしてきた Ver2
# git checkout ros2-legacy-v1             # Ver1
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
    ├── sim/mujoco/                    簡易 3D シミュ（MuJoCo）のモデルと、動画・図を作るスクリプト
    ├── tools/                         ビルド・試合・評価用のスクリプト
    └── docs/                          設計資料
（リポジトリ直下の docs/開発記録.md は Ver2 の改善の記録です。新しい順）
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
bash tools/build_arena3d.sh                                     # build_arena/ にビルド
python3 tools/arena3d_eval.py --seeds 16 --conds clean,real     # Ver2 対 Ver1 を色を入れ替えて試合し、まとめる
python3 tools/arena3d_eval.py --seeds 400 --conds real --a-env "V2_X=1"   # 新しい工夫を 400 試合で確かめる
python3 tools/arena3d_scenarios.py                              # Isaac との比較用シナリオ
```

- コート、ロボットの当たり形状、ボールの持ち方とキックは Isaac の 5 対 5 と同じ式です。場外はスローイン・ゴールキック・コーナーで再開します。
- 結果には勝敗のほか、保持 1 回ごとの結果（奪われた・場外・得点）、保持あたりのパス数、Ver1 がボールに触った回数、リスタートの反則の数が出ます。
- Ver2 の工夫の多くは `V2_` で始まる環境変数で入り切りできます（例：`V2_OPP_SPEED` は相手の速さの見積もり、既定 3.6 m/s）。
- 速い PC で評価を回すときは `tools/arena3d_worker.py` を使います。別の場所から置いた評価の依頼を順に実行し、結果を書き出します。
- 見た目は簡易描画です。`sim/mujoco/render_trace.py` で 3D の動画、`sim/mujoco/top2d_trace.py` で上から見た 2D の動画にできます。

## Ver2 で目指していること

当面の目標は、3D で Ver1 に一度もボールを触らせずに Ver2 が勝つことです（Ver1 自身のキックオフは除く）。
ただし勝つことだけが目的ではありません。次のような、実機でも通用して人と一緒に楽しめる戦術を目指しています。

- センサーのノイズや遅れ、いろいろな相手に対しても崩れにくい
- パスがつながる
- 激しい接触が少ない
- シミュレーターの穴を突くプレー（遠くからのシュートでゴールキーパーを抜くなど）や、ルール違反に頼らない
- 強化学習のような中身の分からない方法は使わず、人が説明できる戦術を工夫して改善する
