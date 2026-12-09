#include "./behavior.h"
namespace musashi_behavior{

// ROLE / ROLE_TEST were compile-time switches (legacy: 1 = everyone Alpha).
// They are now the runtime parameter fixed_role (0 = dynamic role assignment).
#define ROLE (::musashi_behavior::fixed_role())
#define ROLE_TEST (::musashi_behavior::fixed_role())

// --------------------------------------------------------------------------
// Behavior::getInPlayRole(データ)
// インプレイ用のロール
// 戻り値 ロール
// --------------------------------------------------------------------------
int Behavior::getInPlayRole(Data &data)

{
	if (ROLE >= 1) return ROLE;


	{  // ROLE == 0: dynamic assignment
    Teammate team[MAX_ROBOT_NUM];

    // ゴーリーは固定
    if (data.role == Role::Goalie) return Role::Goalie;
	
    // リーダーを決める
    int commander = data.id;
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 生きているプレイヤーの中で番号が1番小さい人
        if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
            if (commander > data.teammates[i].id) commander = data.teammates[i].id;
        }
    }

    // ボールが見える
	vector<int> distance_ball_all;
	int flagBall = 0;

	// Fix (ROS 2 port): the legacy test was teammates[i].distance < 0.0, i.e. the
	// distance to the teammate itself, which is -1 for every empty slot (including
	// our own), so this branch never ran and roles stayed fixed by robot id. The
	// intent is "everyone can see the ball": check the ball distance of the players.
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie &&
		    data.teammates[i].ball.distance < 0.0){
			flagBall++;
		}
	}
	if (data.ball.distance < 0.0) flagBall++;

    if (flagBall == 0) {
        // データを作る
        for (int i = 0; i < MAX_ROBOT_NUM; i++) {
            // 初期化
            team[i].id = i + 1;
            team[i].ball.distance = 100.0;

            // 味方
            if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) team[i].ball.distance = data.teammates[i].ball.distance;

            // 自分
            if (i == data.id - 1) team[i].ball.distance = data.ball.distance;
        }

        // ボール近い順にソート
        for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
            for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
                if (team[j-1].ball.distance > team[j].ball.distance) swap(team[j], team[j-1]);
            }
        }

        // ロールを設定
        team[0].role = Role::Alpha;
        team[1].role = Role::Beta;
        team[2].role = Role::Gamma;
        team[3].role = Role::Delta;

        // 番号順にソート
        for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
            for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
                if (team[j-1].id > team[j].id) swap(team[j], team[j-1]);
            }
        }

        // オーダーを更新
        for (int i = 0; i < MAX_ROBOT_NUM; i++) data.orders[i] = team[i].role;
    }
    // ボールが見えない
    else getDefaultRole(data);

    // ロールを出力
    if (commander == data.id) return data.orders[data.id - 1];
    else                      return data.teammates[commander -1 ].orders[data.id - 1];
	}
#if 0  // legacy branch for other ROLE values (unreachable)
    int num = 0;
    int roles[4] = {Role::Init};
    Teammate team[MAX_ROBOT_NUM];

    // ゴーリーは固定
    if (data.role == Role::Goalie) return Role::Goalie;

#if ROLE
	return ROLE;
#endif

    // ボール持ってる
    if (data.haveBall) {
   //     for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			//// NBUのIDは除く
   //         if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6) {
   //             if (data.teammates[i].haveBall) {
   //                 if (fabs(data.goal.angle) > fabs(data.teammates[i].goal.angle)) return Role::Beta;
   //             }
   //         }
   //     }
        return Role::Alpha;
    }

    // データを作る
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 初期化
        team[i].id = i + 1;
        team[i].myGoal.distance = 100.0;

        // 味方
		// NBUのIDは除く
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6) {
            if (!data.teammates[i].haveBall) team[i].myGoal.distance = data.teammates[i].myGoal.distance;
            num++;
        }

        // 自分
        if (i == data.id - 1) team[i].myGoal.distance = data.myGoal.distance;
    }

    // ゴール近い順にソート
    for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
        for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
            if (team[j-1].myGoal.distance > team[j].myGoal.distance) swap(team[j], team[j-1]);
        }
    }

    // ディフェンスの数に応じたロール決定
    switch (num) {
            case 2:
                team[0].role = Role::Gamma;
                break;
            case 3:
                //team[0].role = Role::Delta;
                //team[1].role = Role::Gamma;

				/* ロール切り替え時にDFがぶつかる問題対策 */

				if (team[0].id == data.id || team[1].id == data.id) {
					data.teammates[data.id - 1].role = data.role;
				}

				// ゴールに近い2台がδ、γでなかった場合
				if ((data.teammates[team[0].id - 1].role + data.teammates[team[1].id - 1].role) != (Role::Delta + Role::Gamma)) {
					team[0].role = Role::Delta;
					team[1].role = Role::Gamma;
				}
				// δ、γだった場合2台のロールは変わらない
				else {
					team[0].role = data.teammates[team[0].id - 1].role;
					team[1].role = data.teammates[team[1].id - 1].role;
				}

				if (team[0].id == data.id || team[1].id == data.id) {
					data.teammates[data.id - 1].role = 0;
				}
                break;
            default:
                break;
    }

    // 割り当てが無い人はBeta
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        if (team[i].role == Role::Init) team[i].role = Role::Beta;
    }

    // 番号順にソート
    for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
        for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
            if (team[j-1].id > team[j].id) swap(team[j], team[j-1]);
        }
    }

    // ロールを出力
    return team[data.id - 1].role;
    #endif
}

// --------------------------------------------------------------------------
// Behavior::getSetPlayRole(データ)
// インプレイ用のロール
// 戻り値 ロール
// --------------------------------------------------------------------------
int Behavior::getSetPlayRole(Data &data)
{
    Teammate team[MAX_ROBOT_NUM];

    // ゴーリーは固定
    if (data.role == Role::Goalie) return Role::Goalie;

	if (ROLE != 0) return ROLE;



    // ボールが見える
    if (data.ball.distance > 0.0) {
        // データを作る
        for (int i = 0; i < MAX_ROBOT_NUM; i++) {
            // 初期化
            team[i].id = i + 1;
            team[i].ball.distance = 100.0;

            // 味方
			// NBUのIDは除く
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6){
				team[i].ball.distance = data.teammates[i].ball.distance;
			}

            // 自分
            if (i == data.id - 1) team[i].ball.distance = data.ball.distance;
        }

        // ボール近い順にソート
        for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
            for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
                if (team[j-1].ball.distance > team[j].ball.distance) swap(team[j], team[j-1]);
            }
        }

        // ロールを設定
        team[0].role = Role::Alpha;
        team[1].role = Role::Beta;
        team[2].role = Role::Gamma;
        team[3].role = Role::Delta;

        // 番号順にソート
        for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
            for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
                if (team[j-1].id > team[j].id) swap(team[j], team[j-1]);
            }
        }

        // オーダーを更新
        for (int i = 0; i < MAX_ROBOT_NUM; i++) data.orders[i] = team[i].role;

        // ロールを出力
        return data.orders[data.id - 1];
    }

    // ボールが見えない
    return getDefaultRole(data);


}


// --------------------------------------------------------------------------
// Behavior::getDefaultRole(データ)
// デフォルトのロール
// 戻り値 ロール
// --------------------------------------------------------------------------
int Behavior::getDefaultRole(Data &data)
{
    Teammate team[MAX_ROBOT_NUM];

    // ゴーリーは固定
    if (data.role == Role::Goalie) return Role::Goalie;

	if (ROLE) return ROLE;



	if (ROLE_TEST) return ROLE_TEST;



    // データを作る
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 初期化
        team[i].id = i + 1;
        team[i].role = 50;

        // 味方
		// NBUのIDは除く
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6)
			team[i].role = data.teammates[i].id;
        // 自分
        if (i == data.id - 1) team[i].role = data.id;
    }

    // ソート
    for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
        for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
            if (team[j-1].role > team[j].role) swap(team[j], team[j-1]);
        }
    }

    // ロールを設定
    team[0].role = Role::Alpha;
    team[1].role = Role::Beta;
    team[2].role = Role::Gamma;
    team[3].role = Role::Delta;

    // 番号順にソート
    for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
        for (int j = MAX_ROBOT_NUM - 1; j > i; j--) {
            if (team[j-1].id > team[j].id) swap(team[j], team[j-1]);
        }
    }

    // オーダーを更新
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].id != 6){
			data.orders[i] = team[i].role;
		}
		else{
			data.orders[i] = 4;
		}
	}

    // ロールを出力
    return data.orders[data.id - 1];
}

}  // namespace musashi_behavior
