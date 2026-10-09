#ifndef __HEADER_IMAGES__
#define __HEADER_IMAGES__

//
// OpenCVでの画像座標
// (0,0)
//      －－－－→ +X
//    ｜↑
//    ｜height
//    ｜↓
//    ↓ ←width→
//    +Y
//

#include "opencv/cv.h"
#include "opencv/highgui.h"
#include "../../parameter.h"
#include <musashi.h>

// 画像大きさ
#if CAMERA_SIZE
const double IMAGE_WIDTH = 480;
const double IMAGE_HEIGHT = 480;
#else
const double IMAGE_WIDTH = 240;
const double IMAGE_HEIGHT = 240;
#endif

const double IMAGE_HALF_WIDTH = (IMAGE_WIDTH / 2.0);
const double IMAGE_HALF_HEIGHT = (IMAGE_HEIGHT / 2.0);

// Imagesクラス
class Images {
public:
	// コンストラクタとデストラクタ
	Images();
	~Images();

	// サイズ・座標
	CvPoint center;
	CvSize  size;

	// 画像
	IplImage *camera;
	IplImage *YUV;
	IplImage *HLS;
	IplImage *Y;
	IplImage *U;
	IplImage *V;
	IplImage *H;
	IplImage *L;
	IplImage *S;
	IplImage *red;
	IplImage *yellow;
	IplImage *green;
	IplImage *white;
	IplImage *black;
	IplImage *edges;
	IplImage *ball;
	IplImage *field;
	IplImage *lines;
	IplImage *obstacles;
	
	IplImage *position;
	IplImage *buf;
	IplImage *obstaclestest;
	//minamizaki20170608
	//IplImage *obs_test;
	IplImage *pass;
	//IplImage *pass_clone;
	IplImage *passdeg;
	IplImage *R;
	IplImage *G;
	IplImage *B;
	// ジオメトリ
	IplImage *distance;
	IplImage *angle;
	IplImage *balldistance;
	IplImage *ballangle;

	// マスク
	IplImage *mask;
	IplImage *mask2;

	// フィールドマップ
	IplImage *map;

	// 尤度場マップ
	IplImage *Likelihoodmap;
	// 誤差マップ
	IplImage *Errmap;
};

// --------------------------------------------------------------------------
// cvMSV(画像, マスク)
// MSV(Mean Sample Value)の計算
// 戻り値 MSV
// --------------------------------------------------------------------------
inline CvScalar cvMSV(const CvArr* arr, const CvArr* mask CV_DEFAULT(NULL))
{
	CvScalar val;

	return val;
}

// --------------------------------------------------------------------------
// cvDrawCross(画像, 座標)
// 十字の描画
// 戻り値 なし    
// --------------------------------------------------------------------------
inline void cvDrawCross(IplImage *image, const CvPoint &point)
{
	const int len = 5;
	CvPoint point1, point2;

	// 水平線
	point1.x = point.x - len;
	point2.x = point.x + len;
	point1.y = point2.y = point.y;
	cvLine(image, point1, point2, cvScalarAll(255), 1, 4, 0);

	// 垂直線
	point1.y = point.y - len;
	point2.y = point.y + len;
	point1.x = point2.x = point.x;
	cvLine(image, point1, point2, cvScalarAll(255), 1, 4, 0);
}

// --------------------------------------------------------------------------
// cvDrawText(画像, 座標, 文字列)
// 文字列の描画
// 戻り値 なし    
// --------------------------------------------------------------------------
inline void cvDrawText(IplImage *image, CvPoint point, const char *fmt, ...)
{
	// フォント
	static CvFont font = cvFont(0.7);

	// 書式を設定
	char text[256];
	va_list ap;
	va_start(ap, fmt);
	if (vsprintf(text, fmt, ap) < 0){
		return;
	}
	va_end(ap);

	// 描画
	cvPutText(image, text, point, &font, cvScalarAll(255));
}

#endif