#ifndef __HEADER_INPLAY__
#define __HEADER_INPLAY__

// Offence
#define ILLEGAL_TIME            (10000)     // この時間以上入っていたら脱出
#define SHOOT_DISTANCE_NEAR     (2.0)//2.0       // シュートする距離(近距離)
#define SHOOT_DISTANCE_MID      (7.0)//6.0       // シュートする距離(中距離)
#define SHOOT_DISTANCE_FAR      (9.0)       // シュートする距離(遠距離)
#define PASS_DISTANCE_NEAR      (2.0)       // パスする距離(近距離)
#define PASS_DISTANCE_MID       (4.0)       // パスする距離(中距離)
#define PASS_DISTANCE_FAR       (6.0)       // パスする距離(遠距離)

// 
#define INPLAY_PASS             0
#define REMOVE_KUWANGO             1		// レシーバマップを使わず固定座標
#define PASS_OFFSET             (10.0)       // パスのデバッグ用 ゴールまでの距離
#define PASS_POWER_THRESHOLD    6.0         // パスのキック力を変更する閾値
#define CAN_DRIBBLE_DISTANCE	10.0//2.0			// ドリブル可能距離

// Defence
#define ALPHA_DEFENCE_X         (-1.0)      // αディフェンスラインX座標
#define ALPHA_DEFENCE_Y         ( 0.0)      // αディフェンスラインY座標
#define BETA_DEFENCE_X          (-2.0)      // βディフェンスラインX座標
#define BETA_DEFENCE_Y          ( 0.0)      // βディフェンスラインY座標
#define GAMMA_DEFENCE_X         (-5.0)      // γディフェンスラインX座標
#define GAMMA_DEFENCE_Y         (-0.5)      // γディフェンスラインY座標
#define DELTA_DEFENCE_X         (-5.0)      // δディフェンスラインX座標
#define DELTA_DEFENCE_Y         ( 0.5)      // δディフェンスラインY座標

#endif