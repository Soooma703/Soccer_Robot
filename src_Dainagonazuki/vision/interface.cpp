#include "./vision.h"


// --------------------------------------------------------------------------
// Vision::createUI(データ)
// インターフェース生成
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::createUI(Data &data)
{
	// 赤
	if (data.ball_color == RED) {
		if (!wndRed.create("Red Ball")) return 0;
		wndRed.trackbar("U Max", &thresholds->maxRedU);
		wndRed.trackbar("V Min", &thresholds->minRedV);
		wndRed.move(0, 0);
		wndRed.full = 0;
	}

	// 黄
	if (data.ball_color == YELLOW) {
		if (!wndYellow.create("Yellow Ball")) return 0;
		wndYellow.trackbar("U Max", &thresholds->maxYellowU);
		wndYellow.trackbar("V Min", &thresholds->minYellowV);
		wndYellow.move(0, 0);
		wndYellow.full = 0;
	}

	// 緑
	if (!wndGreen.create("Field")) return 0;
	wndGreen.trackbar("U Max", &thresholds->maxGreenU);
	wndGreen.trackbar("V Max", &thresholds->maxGreenV);
	wndGreen.move(253, 0);
	wndGreen.full = 0;

	// 白
	if (!wndWhite.create("Line")) return 0;
	wndWhite.trackbar("Y Min", &thresholds->minWhiteY);
	wndWhite.move(506, 0);
	wndWhite.full = 0;

	// 黒
	if (!wndBlack.create("Obstacles")) return 0;
	wndBlack.trackbar("Y Max", &thresholds->maxBlackY);
	wndBlack.move(759, 0);
	wndBlack.full = 0;

	// マゼンタ
	if (data.color == MAGENTA) {
		if (!wndpass.create("Magenta_pass")) return 0;
		wndpass.trackbar("Y Max", &thresholds->maxMagentaY);
		wndpass.move(950, 0);
		wndpass.full = 0;
	}
	//サイアン
	if (data.color == CYAN) {
		if (!wndpass.create("Cyan_pass")) return 0;
		wndpass.trackbar("Y Max", &thresholds->maxCyanY);
		wndpass.move(950, 0);
		wndpass.full = 0;
	}

	// 自己位置
	if (!wndPos.create("Position")) return 0;
	wndPos.move(253, 362);

	// カメラ
	if (!wndCamera.create("Camera")) return 0;
	wndCamera.move(0, 362);

	//minami20170720_whiteblance
	if (!wndwhitebalance.create("whitebalance")) return 0;
	wndwhitebalance.trackbar_whitebalance("wb_red", &thresholds->whitebalance_red);
	wndwhitebalance.trackbar_whitebalance("wb_green", &thresholds->whitebalance_green);
	wndwhitebalance.trackbar_whitebalance("wb_blue", &thresholds->whitebalance_blue);
	wndwhitebalance.move(0, 0);
	wndwhitebalance.resize(240, 300);
	wndwhitebalance.full = 0;

	return 1;
}

// --------------------------------------------------------------------------
// Vision::showUI(Data &data)
// インターフェース表示
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::showUI(Data &data)
{
	// スポイト
	spoit(data);

	// 赤
	if (data.ball_color == RED) {
		if (wndRed.mouse.click == MOUSE_LBUTTONDBLCLK) {
			wndRed.full ^= 1;
			wndRed.create("Red Ball");
			
			if (wndRed.full) {	//フルサイズのとき
				//トラックバーの追加
				wndRed.trackbar("Y Max", &thresholds->maxRedY);
				wndRed.trackbar("Y Min", &thresholds->minRedY);
				wndRed.trackbar("U Max", &thresholds->maxRedU);
				wndRed.trackbar("U Min", &thresholds->minRedU);
				wndRed.trackbar("V Max", &thresholds->maxRedV);
				wndRed.trackbar("V Min", &thresholds->minRedV);
/*				wndRed.trackbar("H Max", &thresholds->maxRedH); //使ってない
				wndRed.trackbar("H Min", &thresholds->minRedH);
*/				wndRed.resize(240, 400);
			}
			else {
				wndRed.trackbar("U Max", &thresholds->maxRedU);
				wndRed.trackbar("V Min", &thresholds->minRedV);
			}

			// 邪魔にならないようにウィンドウ移動
			SetForegroundWindow(wndCamera);	//最前面に出す
			SetForegroundWindow(wndPos);	//最前面に出す

			wndCamera.move(wndRed.full ? (wndGreen.full ? 506 : 253) : 0, 362);
			wndPos.move(wndRed.full ? (wndGreen.full ? 759 : 506) : (wndGreen.full ? 506 : 253), 362);
			SetForegroundWindow(wndRed);
		}
		wndRed.show(images.red);
	}

	if (data.ball_color == YELLOW) {
		// 黄
		if (wndYellow.mouse.click == MOUSE_LBUTTONDBLCLK) {
			wndYellow.full ^= 1;
			wndYellow.create("Yellow Ball");
			if (wndYellow.full) {
				wndYellow.trackbar("Y Max", &thresholds->maxYellowY);
				wndYellow.trackbar("Y Min", &thresholds->minYellowY);
				wndYellow.trackbar("U Max", &thresholds->maxYellowU);
				wndYellow.trackbar("U Min", &thresholds->minYellowU);
				wndYellow.trackbar("V Max", &thresholds->maxYellowV);
				wndYellow.trackbar("V Min", &thresholds->minYellowV);
				wndYellow.trackbar("H Max", &thresholds->maxYellowH);
				wndYellow.trackbar("H Min", &thresholds->minYellowH);
				wndYellow.resize(240, 600);
			}
			else {
				wndYellow.trackbar("U Max", &thresholds->maxYellowU);
				wndYellow.trackbar("V Min", &thresholds->minYellowV);
			}

			// ウィンドウ移動
			SetForegroundWindow(wndCamera);
			SetForegroundWindow(wndPos);
			wndCamera.move(wndYellow.full ? (wndGreen.full ? 506 : 253) : 0, 362);
			wndPos.move(wndYellow.full ? (wndGreen.full ? 759 : 506) : (wndGreen.full ? 506 : 253), 362);
			SetForegroundWindow(wndYellow);
		}
		wndYellow.show(images.yellow);
	}
	

	// 緑
	if (wndGreen.mouse.click == MOUSE_LBUTTONDBLCLK) {
		wndGreen.full ^= 1;
		wndGreen.create("Field");
		if (wndGreen.full) {
			wndGreen.trackbar("Y Max", &thresholds->maxGreenY);
			wndGreen.trackbar("Y Min", &thresholds->minGreenY);
			wndGreen.trackbar("U Max", &thresholds->maxGreenU);
			wndGreen.trackbar("U Min", &thresholds->minGreenU);
			wndGreen.trackbar("V Max", &thresholds->maxGreenV);
			wndGreen.trackbar("V Min", &thresholds->minGreenV);
			wndGreen.resize(240, 600);
		}
		else {
			wndGreen.trackbar("U Max", &thresholds->maxGreenU);
			wndGreen.trackbar("V Max", &thresholds->maxGreenV);
		}

		// ウィンドウ移動
		SetForegroundWindow(wndCamera);
		SetForegroundWindow(wndPos);
		wndCamera.move(wndGreen.full ? (wndYellow.full ? 506 : 0) : (wndYellow.full ? 253 : 0), 362);
		wndPos.move(wndGreen.full ? (wndYellow.full ? 759 : 506) : (wndYellow.full ? 506 : 253), 362);
		SetForegroundWindow(wndGreen);
	}
	wndGreen.show(images.green);

	// 白
	if (wndWhite.mouse.click == MOUSE_LBUTTONDBLCLK) {
		wndWhite.full ^= 1;
		wndWhite.create("Line");
		if (wndWhite.full) {
			wndWhite.trackbar("Y Max", &thresholds->maxWhiteY);
			wndWhite.trackbar("Y Min", &thresholds->minWhiteY);
			wndWhite.trackbar("U Max", &thresholds->maxWhiteU);
			wndWhite.trackbar("U Min", &thresholds->minWhiteU);
			wndWhite.trackbar("V Max", &thresholds->maxWhiteV);
			wndWhite.trackbar("V Min", &thresholds->minWhiteV);
			wndWhite.resize(240, 600);
		}
		else {
			wndWhite.trackbar("Y Min", &thresholds->minWhiteY);
		}
	}
	wndWhite.show(images.white);

	// 黒
	if (wndBlack.mouse.click == MOUSE_LBUTTONDBLCLK) {
		wndBlack.full ^= 1;
		wndBlack.create("Obstacles");
		if (wndBlack.full) {
			wndBlack.trackbar("Y Max", &thresholds->maxBlackY);
			wndBlack.trackbar("Y Min", &thresholds->minBlackY);
			wndBlack.trackbar("U Max", &thresholds->maxBlackU);
			wndBlack.trackbar("U Min", &thresholds->minBlackU);
			wndBlack.trackbar("V Max", &thresholds->maxBlackV);
			wndBlack.trackbar("V Min", &thresholds->minBlackV);
			wndBlack.resize(240, 600);
		}
		else {
			wndBlack.trackbar("Y Max", &thresholds->maxBlackY);
		}
	}
	wndBlack.show(images.black);

	// 自己位置
	wndPos.show(images.position);
	
	// obstacle minami 20170608
	//wndobs.show(images.pass);

	// マゼンタ minamizaki_20170608
	if (data.color == MAGENTA) {
		if (wndpass.mouse.click == MOUSE_LBUTTONDBLCLK) {
			wndpass.full ^= 1;
			wndpass.create("Magenta_pass");
			if (wndpass.full) {
				wndpass.trackbar("Y Max", &thresholds->maxMagentaY);
				wndpass.trackbar("Y Min", &thresholds->minMagentaY);
				wndpass.trackbar("U Max", &thresholds->maxMagentaU);
				wndpass.trackbar("U Min", &thresholds->minMagentaU);
				wndpass.trackbar("V Max", &thresholds->maxMagentaV);
				wndpass.trackbar("V Min", &thresholds->minMagentaV);
				wndpass.trackbar("H Max", &thresholds->maxMagentaH);
				wndpass.trackbar("H Min", &thresholds->minMagentaH);
				wndpass.resize(240, 600);
			}
			else {
				wndpass.trackbar("Y Max", &thresholds->maxMagentaY);
			}
		}
		wndpass.show(images.pass);
	}

	// サイアン_minamizaki_20170712
	if (data.color == CYAN) {
		if (wndpass.mouse.click == MOUSE_LBUTTONDBLCLK) {
			wndpass.full ^= 1;
			wndpass.create("Cyan_pass");
			if (wndpass.full) {
				wndpass.trackbar("Y Max", &thresholds->maxCyanY);
				wndpass.trackbar("Y Min", &thresholds->minCyanY);
				wndpass.trackbar("U Max", &thresholds->maxCyanU);
				wndpass.trackbar("U Min", &thresholds->minCyanU);
				wndpass.trackbar("V Max", &thresholds->maxCyanV);
				wndpass.trackbar("V Min", &thresholds->minCyanV);
				wndpass.trackbar("H Max", &thresholds->maxCyanH);
				wndpass.trackbar("H Min", &thresholds->minCyanH);
				wndpass.resize(240, 600);
			}
			else {
				wndpass.trackbar("Y Max", &thresholds->maxCyanY);
			}
		}
		wndpass.show(images.pass);
	}

	// WHITEBALANCE
	wndwhitebalance.move(0, 0);
	wndwhitebalance.resize(500, 100);

	// 最前面のウィンドウ
	HWND wndForeground = GetForegroundWindow();
	if (wndYellow == wndForeground) cvDrawCross(images.camera, wndYellow.mouse);
	if (wndGreen == wndForeground) cvDrawCross(images.camera, wndGreen.mouse);
	if (wndWhite == wndForeground) cvDrawCross(images.camera, wndWhite.mouse);
	if (wndBlack == wndForeground) cvDrawCross(images.camera, wndBlack.mouse);

	// カメラ
	wndCamera.show(images.camera);

	// これは必要
	cvWaitKey(1);
}

// --------------------------------------------------------------------------
// Vision::spoit(引数なし)
// スポイト
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::spoit(Data &data)
{
	//static uchar y, u, v;
	static double last = muGetTickCount();

	// 右クリックでスポイト
	int color = 0;
	if (data.ball_color == RED) {
		if (wndRed.mouse.click == MOUSE_RBUTTONDOWN) color = 1;
	}
	if (data.ball_color == YELLOW) {
		if (wndYellow.mouse.click == MOUSE_RBUTTONDOWN) color = 1;
	}
	if (wndGreen.mouse.click == MOUSE_RBUTTONDOWN) color = 2;
	if (wndWhite.mouse.click == MOUSE_RBUTTONDOWN) color = 3;
	if (wndBlack.mouse.click == MOUSE_RBUTTONDOWN) color = 4;
	if (wndCamera.mouse.click == MOUSE_RBUTTONDOWN) color = 5;
	if (wndpass.mouse.click == MOUSE_RBUTTONDOWN) color = 6;

	// クリックされた
	if (color) {
		switch (color) {
		case 1:
			if (data.ball_color == RED) data.click_pos = wndRed.mouse;
			if (data.ball_color == YELLOW) data.click_pos = wndYellow.mouse;
			break;
		case 2:
			data.click_pos = wndGreen.mouse;
			break;
		case 3:
			data.click_pos = wndWhite.mouse;
			break;
		case 4:
			data.click_pos = wndBlack.mouse;
			break;
		case 5:
			data.click_pos = wndCamera.mouse;
			break;
		case 6:
			data.click_pos = wndpass.mouse;
			break;
		default:
			break;
		}

		// 値を求める
		data.spoit.y = CV_IMAGE_ELEM(images.Y, uchar, data.click_pos.y, data.click_pos.x);
		data.spoit.u = CV_IMAGE_ELEM(images.U, uchar, data.click_pos.y, data.click_pos.x);
		data.spoit.v = CV_IMAGE_ELEM(images.V, uchar, data.click_pos.y, data.click_pos.x);
		last = muGetTickCount();
	}

	// 何か色が入ってたら表示
	if (muGetTickCount() - last < 30000) {
		if (data.spoit.y > 0 || data.spoit.u > 0 || data.spoit.v > 0)
			cvDrawText(images.camera, cvPoint(5, IMAGE_HEIGHT - 5), "Y:%d U:%d V:%d", data.spoit.y, data.spoit.u, data.spoit.v);
	}
}

// --------------------------------------------------------------------------
// Vision::destroyUI(引数なし)
// インターフェースの破棄
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::destroyUI(void)
{
	// ウィンドウを破棄
	cvDestroyAllWindows();
}