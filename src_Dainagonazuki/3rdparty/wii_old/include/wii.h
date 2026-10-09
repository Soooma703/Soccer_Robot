#ifndef __HEADER_WII_LIB__
#define __HEADER_WII_LIB__

#ifdef DLL_EXPORT
#define WII_API __declspec(dllexport)
#else 
#define WII_API __declspec(dllimport)
#endif

// Wiiリモコン番号
#define Wii_1P	0
#define Wii_2P	1
#define Wii_3P	2
#define Wii_4P	3

// GetWiiState関数で使う引数
#define Wii_AVAILABLE		 0  // 利用可能か？
#define Wii_UP				 1	// 十字キー 上
#define Wii_DOWN			 2	// 十字キー 下
#define Wii_LEFT			 3	// 十字キー 左
#define Wii_RIGHT			 4	// 十字キー 右
#define Wii_HOME			 5	// Homeボタン
#define Wii_PLUS			 6	// +ボタン
#define Wii_MINUS			 7	// -ボタン
#define Wii_BUTTON_A		 8	// Aボタン
#define Wii_BUTTON_B		 9	// Bボタン
#define Wii_BUTTON_1		10	// ①ボタン
#define Wii_BUTTON_2		11	// ②ボタン
#define Wii_SHAKE			12	// Wiiリモコンを振っているか
#define Wii_BATTERY			13  // バッテリーの残量(%)
#define Wii_X_AXIS			14	// Wiiリモコン加速度X軸
#define Wii_Y_AXIS			15	// Wiiリモコン加速度Y軸
#define Wii_Z_AXIS			16	// Wiiリモコン加速度Z軸
#define Wii_BUTTON_Z		17	// Zボタン
#define Wii_BUTTON_C		18	// Cボタン
#define Wii_NUNCHUCK_X_AXIS 19  // ヌンチャク 加速度X軸
#define Wii_NUNCHUCK_Y_AXIS 20  // ヌンチャク 加速度Y軸
#define Wii_NUNCHUCK_Z_AXIS	21  // ヌンチャク 加速度Z軸
#define Wii_NUNCHUCK_X		22	// ヌンチャク スティックX軸
#define Wii_NUNCHUCK_Y		23	// ヌンチャク スティックY軸
#define Wii_NUNCHUCK_ANGLE	24	// ヌンチャク スティック角度

// WiiリモコンのLED関連
#define Wii_LED_NONE    0x00
#define Wii_LED_1       0x10
#define Wii_LED_2       0x20
#define Wii_LED_3       0x40
#define Wii_LED_4       0x80
#define Wii_LED_ALL     (Wii_LED_1|Wii_LED_2|Wii_LED_3|Wii_LED_4)

// DLL内の関数
#ifdef __cplusplus
extern "C" {
#endif

//-----------------------------------------------------------------------------
// InitWii(void);
// Wiiリモコンを初期化します
// 戻り値 なし
//-----------------------------------------------------------------------------
void WII_API InitWii(void);


//-----------------------------------------------------------------------------
// GetWiiState(ボタン, Wiiリモコン番号)
// 指定されたWiiリモコンの情報を返します
// 戻り値 成功:1 失敗:0
//-----------------------------------------------------------------------------
int WII_API GetWiiState(int state, int wii_id = Wii_1P);


//-----------------------------------------------------------------------------
// Wii_LED(LEDビット, Wiiリモコン番号)
// 指定されたWiiリモコンのLEDが光るよ
// 戻り値 なし
//-----------------------------------------------------------------------------
void WII_API WiiLED(unsigned char led, int wii_id = Wii_1P);


//-----------------------------------------------------------------------------
// Wii_Rumble(振動させる時間[ms], Wiiリモコン番号)
// 指定されたWiiリモコンを振動させる
//-----------------------------------------------------------------------------
void WII_API WiiRumble(unsigned int Milliseconds, int wii_id = Wii_1P);


//-----------------------------------------------------------------------------
// CloseWiimote(void)
// Wiiリモコンを閉じます
// 戻り値 なし
//-----------------------------------------------------------------------------
void WII_API CloseWii(void);


#ifdef __cplusplus
}
#endif

#endif