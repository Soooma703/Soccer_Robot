#include "./window.h"

// --------------------------------------------------------------------------
// Window::Window()
// コンストラクタです。Windowクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Window::Window()
{
	state = 0;
	full = 0;
	hwnd = NULL;
	pos = cvRect(0, 0, 0, 0);
	name.clear();
}

// --------------------------------------------------------------------------
// Window::~Window()
// デストラクタです。Windowクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Window::~Window()
{
}

// --------------------------------------------------------------------------
// Window::create(ウィンドウ名)
// ウィンドウの生成
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Window::create(const char *window_name)
{
	// ウィンドウを作成(既にある場合は削除)
	name.assign(window_name);
	if (hwnd) destroy();
	if (!cvNamedWindow(name.c_str())) return 0;

	// ウィンドウハンドル取得
	hwnd = FindWindow(NULL, name.c_str());

	// マウスコールバックを設定
	mouse.x = mouse.y = mouse.click = 0;
	cvSetMouseCallback(name.c_str(), onMouse, &mouse);
	return 1;
}

// --------------------------------------------------------------------------
// Window::move(X座標, Y座標)
// ウィンドウの移動
// 戻り値 なし
// --------------------------------------------------------------------------
void Window::move(int x, int y)
{
	if (hwnd) {
		state = 1;
		pos.x = x;
		pos.y = y;
	}
}

// --------------------------------------------------------------------------
// Window::resize(幅, 高さ)
// ウィンドウのサイズ変更
// 戻り値 なし
// --------------------------------------------------------------------------
void Window::resize(int width, int height)
{
	if (hwnd) cvResizeWindow(name.c_str(), width, height);
}

// --------------------------------------------------------------------------
// Window::trackbar(トラックバー名, 値)
// トラックバーの追加
// 戻り値 なし
// --------------------------------------------------------------------------
void Window::trackbar(const char *trackbar_name, int *value)
{
	if (hwnd) cvCreateTrackbar(trackbar_name, name.c_str(), value, 255, NULL);
}

void Window::trackbar_whitebalance(const char *trackbar_name, int *value)
{
	if (hwnd) cvCreateTrackbar(trackbar_name, name.c_str(), value, 800, NULL);
}
// --------------------------------------------------------------------------
// Window::show(画像)
// 表示
// 戻り値 なし
// --------------------------------------------------------------------------
void Window::show(IplImage *image)
{

	if (hwnd) {
		if (state) {
			RECT rect;

			if (GetWindowRect(hwnd, &rect)){ //hwndをもとにwindowサイズを取得

				const double k = 0.3;
				double errX = pos.x - rect.left;
				double errY = pos.y - rect.top;
				int X = rect.left + (int)(k * errX);
				int Y = rect.top + (int)(k * errY);
				if (k * errX > 0.0 && k * errX < 1.0) X = pos.x;
				if (k * errY > 0.0 && k * errY < 1.0) Y = pos.y;

				cvMoveWindow(name.c_str(), X, Y);

				if (muDistance((double)pos.x, (double)pos.y, (double)X, (double)Y) < 1.0){
					state = 0;
				}
			}
			else{
				//Windowのサイズ取得に失敗しました
				//printf("[%s/%d] Error Window Handle\n", __FUNCTION__, __LINE__);
				//printf("hwnd = %d\n\n", hwnd);
				return;	//強制スキップ
			}

		}
		
		cvShowImage(name.c_str(), image); //ウィンドウに表示
	}
}

// --------------------------------------------------------------------------
// Window::destroy(引数なし)
// ウインドウの破棄
// 戻り値 なし
// --------------------------------------------------------------------------
void Window::destroy(void)
{
	if (hwnd) {
		cvDestroyWindow(name.c_str());
		hwnd = NULL;
	}
}