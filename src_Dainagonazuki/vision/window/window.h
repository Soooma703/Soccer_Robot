#ifndef __HEADER_WINDOW__
#define __HEADER_WINDOW__

#include <musashi.h>
#include "opencv2/opencv.hpp"

#define MOUSE_LBUTTONDOWN       (0x0001)
#define MOUSE_RBUTTONDOWN       (0x0002)
#define MOUSE_MBUTTONDOWN       (MOUSE_LBUTTONDOWN|MOUSE_RBUTTONDOWN)
#define MOUSE_LBUTTONUP         (0x0010)
#define MOUSE_RBUTTONUP         (0x0020)
#define MOUSE_MBUTTONUP         (MOUSE_LBUTTONUP|MOUSE_RBUTTONUP)
#define MOUSE_LBUTTONDBLCLK     (0x0100)
#define MOUSE_RBUTTONDBLCLK     (0x0200)
#define MOUSE_MBUTTONDBLCLK     (MOUSE_LBUTTONDBLCLK|MOUSE_RBUTTONDBLCLK)

// Mouseクラス
class Mouse : public CvPoint {
public:
    // コンストラクタとデストラクタ
    Mouse();
    ~Mouse();

    // 外部からアクセスできるメンバ
    int click;
};

// マウスコールバック
void onMouse(int cmd, int x, int y, int flag, void *param);

// Windowクラス
class Window {
public:
    // コンストラクタとデストラクタ
    Window();
    ~Window();

    // 外部からアクセスできるメンバ
    int full;
    Mouse mouse;
    int  create(const char *window_name);
    void move(int x, int y);
    void resize(int width, int height);
    void trackbar(const char *trackbar_name, int *value);
	void trackbar_whitebalance(const char *trackbar_name, int *value);

    void show(IplImage *image);
    void destroy(void);
    operator HWND() const {return hwnd;}

private:
    // 外部からアクセスできないメンバ
    int state;
    CvRect pos;
    HWND hwnd;
    string name;
};

#endif