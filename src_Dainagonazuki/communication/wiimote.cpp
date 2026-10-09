#include "../behavior/behavior.h"
#include "./communication.h"

// --------------------------------------------------------------------------
// Communication::wiimote(Data &data)
// WiiリモコンによるCoachBoxエミュレーション
// 戻り値 1:デフォルト 0:終了
// --------------------------------------------------------------------------
int Communication::wiimote(Data &data)
{
    static int buttonA = 0, buttonB = 0;

    // 方向キーを押すとリモートに移行
    if (GetWiiState(Wii_UP) || GetWiiState(Wii_DOWN) || GetWiiState(Wii_LEFT) || GetWiiState(Wii_RIGHT)) data.action = Action::Stop;

	///////////////////////Demoモード///////////////////////////////   
	//// Aボタン押す
	//if ((GetWiiState(Wii_BUTTON_A) || muKeyPush(VK_F8)) && data.action != Action::Start) {
	//	data.state = State::Init;
	//	data.action = Action::Start;
	//    buttonA = 1;
	//   }

	//// Aボタン離す
	//if (buttonA && !GetWiiState(Wii_BUTTON_A)) buttonA = 0;

	//// プラスボタン押す
	//if (GetWiiState(Wii_PLUS)) {
	//	data.state = State::Init;
	//	data.action = Action::Position::GameFuroOffence;
	//}

	//// マイナスボタン押す
	//if (GetWiiState(Wii_MINUS)) {
	//	data.state = State::Init;
	//	data.action = Action::Position::GameFuroDefence;
	//}

	//// Bボタン押す
	//if (!buttonB && GetWiiState(Wii_BUTTON_B) || muKeyPush(VK_F9)) {
	//       data.state = State::Init;
	//       data.action = Action::Stop;
	//       buttonB = 1;
	//   }

	//// Bボタン離す
	//if (buttonB && !GetWiiState(Wii_BUTTON_B)) buttonB = 0;
	//   
	//// ①ボタン
	//if (GetWiiState(Wii_BUTTON_1)) {
	//	data.state = State::Init;
	//	data.action = Action::Position::Demo;
	//}
	//   
	//// ②ボタン
	//if (GetWiiState(Wii_BUTTON_2)) {
	//	data.state = State::Init;
	//    data.action = Action::Position::PassPractice;
	//}
	///////////////////////Demoモード///////////////////////////////   

 ///////////////////通常モード///////////////////////////////   
	// Aボタン押す
	if ((GetWiiState(Wii_BUTTON_A) || muKeyPush(VK_F8)) && data.action != Action::Start) {
			data.state = State::Init;
			data.action = Action::Start;
		    buttonA = 1;
		   }

	// Aボタン離す
	if (buttonA && !GetWiiState(Wii_BUTTON_A)) buttonA = 0;

	// Bボタン押す
	if (!buttonB && GetWiiState(Wii_BUTTON_B) || muKeyPush(VK_F9)) {
	       data.state = State::Init;
	       data.action = Action::Stop;
	       buttonB = 1;
	 }

    // Bボタン離す
	if (buttonB && !GetWiiState(Wii_BUTTON_B)) buttonB = 0;
    
    // ①ボタン
	if (GetWiiState(Wii_BUTTON_1)) {
        data.state = State::Init;
		data.action = Action::Run::MyPenaltyKick;
    }
    
    // ②ボタン
    if (GetWiiState(Wii_BUTTON_2)) {
        data.state = State::Init;
        data.action = Action::Position::MyPenaltyKick;
    }
 ///////////////////通常モード///////////////////////////////   

    // Homeボタンで終了
    //if (GetWiiState(Wii_HOME)) {
    //    if (GetWiiState(Wii_BUTTON_B)) return 0;
    //    else data.action = Action::MyGoal;
    //}

    return 1;
}