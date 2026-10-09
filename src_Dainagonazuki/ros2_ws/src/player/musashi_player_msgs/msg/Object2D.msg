# Visionシステムから出力され、Behaviorで処理されるオブジェクト情報
# レガシーな data.h の Object クラスをベースに構築

geometry_msgs/Pose position      # 位置(x, y, z) と 姿勢(Orientation)
geometry_msgs/Twist velocity     # 速度情報
float64 confidence               # 尤度（自己位置や認識の信頼度）
float64 time                     # タイマー（最後に観測された時間など）
