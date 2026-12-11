# 比較用シナリオ（MuJoCo の簡易3D と Isaac Sim で同じ場面を再生する）

同じ指令を両方のシミュに入れて、ボールとロボットの動きの差を測り、MuJoCo 側を Isaac（さらに実機）に合わせ込むためのものです。

形式（1行1命令、`#` はコメント）:

- `init <robot> <x> <y> <yaw>` … 初期位置（robot は 0〜4 が blue1〜5、5〜9 が magenta1〜5。書かないロボットは場外に置く）
- `ball <x> <y> <z> <vx> <vy> <vz>` … ボールの初期状態
- `cmd <t> <robot> <vx> <vy> <wz> <kick_power> <kick_height>` … 時刻 t からの指令（ロボット座標系、kick は 0 で蹴らない）
- `end <t>` … 終了時刻

実行:

- MuJoCo（クラウドでもPCでも）: `python3 tools/arena3d_scenarios.py` → 各シナリオの要約と `logs/scenarios/<名前>_mujoco.csv`
- Isaac（PC、見えるウィンドウで）: `isaac_python_humble.bat sim/isaac/run_scenario.py --scenario sim/scenarios/kick_p3.txt` → `logs/scenarios/kick_p3_isaac.csv`
- 比較: `python3 tools/arena3d_scenarios.py --compare logs/scenarios` で、同じ名前の2つの CSV を並べて差を出す

| 名前 | 見るもの |
|---|---|
| kick_p1〜p5 | キックの強さごとの初速、転がりの速さ（0.5秒後）、減速 |
| lob_p3_h8 | 浮き球の高さ、弾み（はね返り係数） |
| drive_3ms | 最高速 3.0 m/s までの加速と停止 |
| spin_dribble | ボールを持ったまま最大角速度で回るとボールが外れるか |
| pass_receive | 3 m 先の味方へ強さ2で蹴り、受け手が止められるか |
| ball_hits_robot | 4 m/s で転がるボールがロボットの横に当たったときの跳ね返り |
| collide | 2台が 2 m/s で正面衝突したときの押し合い |
