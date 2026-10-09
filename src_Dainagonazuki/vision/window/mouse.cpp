#include "./window.h"

// --------------------------------------------------------------------------
// Mouse::Mouse()
// コンストラクタです。Mouseクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Mouse::Mouse()
{
    x = y = 0;
    click = 0;
}

// --------------------------------------------------------------------------
// Mouse::~Mouse()
// デストラクタです。Mouseクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Mouse::~Mouse()
{
}

// --------------------------------------------------------------------------
// onMouse(イベント, X座標, X座標, フラグ, 引数)
// マウスコールバック
// 戻り値 なし
// --------------------------------------------------------------------------
void onMouse(int cmd, int x, int y, int flag, void *param)
{
    Mouse *mouse = (Mouse*)param;

    switch (cmd) {
        // マウスを動かした
        case CV_EVENT_MOUSEMOVE:
            mouse->x = x;
            mouse->y = y;
            break;

        // 左クリック押す
        case CV_EVENT_LBUTTONDOWN:
            mouse->x = x;
            mouse->y = y;
            mouse->click |= MOUSE_LBUTTONDOWN;
            break;

        // 左クリック離す
        case CV_EVENT_LBUTTONUP:
            mouse->click &= ~MOUSE_LBUTTONDOWN;
            break;

        // 左ダブルクリック
        case CV_EVENT_LBUTTONDBLCLK:
            mouse->click = MOUSE_LBUTTONDBLCLK;
            break;

        // 右クリック押す
        case CV_EVENT_RBUTTONDOWN:
            mouse->x = x;
            mouse->y = y;
            mouse->click |= MOUSE_RBUTTONDOWN;
            break;

        // 右クリック離す
        case CV_EVENT_RBUTTONUP:
            mouse->click &= ~MOUSE_RBUTTONDOWN;
            break;

        // 中央クリック(右+左クリック)押す
        case CV_EVENT_MBUTTONDOWN:
            mouse->x = x;
            mouse->y = y;
            mouse->click |= MOUSE_MBUTTONDOWN;
            break;

        // 中央クリック離す
        case CV_EVENT_MBUTTONUP:
            mouse->click &= ~MOUSE_MBUTTONDOWN;
            break;

        // その他
        default:
            break;
    }
}