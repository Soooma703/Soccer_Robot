#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::myGoal(データ)
// ゴール
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::myGoal(Data &data)
{
	stop();
	data.state = State::SetPlay::Ready;

    //// 初期化
    //if (data.state == State::Init) {
    //    posStart = muGetTickCount();
    //    data.state = State::SetPlay::NotReady;
    //}
    //// ポジショニング中
    //else {
    //    // 時間経過を測る
    //    double now = muGetTickCount() - posStart;
    //    
    //    // 制限時間内
    //    if (now < SETPLAY_TIME_INFINITE) {
    //        // ポジショニングできていない
    //        if (data.state == State::SetPlay::NotReady) {
    //            // ホームポジションに戻る
    //            if (home(data)) data.state = State::SetPlay::Ready;
    //        }
    //        // ポジショニング完了
    //        else stop();
    //    }
    //    // 時間切れ
    //    else stop();
    //}
}

// --------------------------------------------------------------------------
// Behavior::oppGoal(データ)
// 相手ゴール
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::oppGoal(Data &data)
{
	stop();
	data.state = State::SetPlay::Ready;
    //// カウント開始
    //if (data.state == State::Init) {
    //    posStart = muGetTickCount();
    //    data.state = State::SetPlay::NotReady;
    //}
    //// ポジショニング中
    //else {
    //    // 時間経過を測る
    //    double now = muGetTickCount() - posStart;
    //    
    //    // 制限時間内
    //    if (now < SETPLAY_TIME_INFINITE) {
    //        // ポジショニングできていない
    //        if (data.state == State::SetPlay::NotReady) {
    //            // ホームポジションに戻る
    //            if (home(data)) data.state = State::SetPlay::Ready;
    //        }
    //        // ポジショニング完了
    //        else stop();
    //    }
    //    // 時間切れ
    //    else stop();
    //}
}