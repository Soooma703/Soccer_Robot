#include "./images.h"

// --------------------------------------------------------------------------
// Image::Images()
// コンストラクタです。Imagesクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Images::Images()
{
    // 中心座標
    center = cvPoint((int)IMAGE_HALF_WIDTH, (int)IMAGE_HALF_HEIGHT);

    // 画像サイズ
    size = cvSize((int)IMAGE_WIDTH, (int)IMAGE_HEIGHT);

    // メモリの確保
    camera    = cvCreateImage(size, IPL_DEPTH_8U, 3);
    YUV       = cvCreateImage(size, IPL_DEPTH_8U, 3);
    HLS       = cvCreateImage(size, IPL_DEPTH_8U, 3);
    Y         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    U         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    V         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    H         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    L         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    S         = cvCreateImage(size, IPL_DEPTH_8U, 1);
    red       = cvCreateImage(size, IPL_DEPTH_8U, 1);
    yellow    = cvCreateImage(size, IPL_DEPTH_8U, 1);
    green     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    white     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    black     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    edges     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    field     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    ball      = cvCreateImage(size, IPL_DEPTH_8U, 1);
    lines     = cvCreateImage(size, IPL_DEPTH_8U, 1);
    obstacles = cvCreateImage(size, IPL_DEPTH_8U, 1);
	position = cvCreateImage(size, IPL_DEPTH_8U, 3);//cvCreateImage(cvSize(640,480), IPL_DEPTH_8U, 3);//cvCreateImage(size, IPL_DEPTH_8U, 3);
    buf       = cvCreateImage(size, IPL_DEPTH_8U, 1);
	pass      = cvCreateImage(size, IPL_DEPTH_8U, 1);
	passdeg   = cvCreateImage(size, IPL_DEPTH_8U, 1);
	//pass_clone = cvCreateImage(size, IPL_DEPTH_8U, 1);
	R = cvCreateImage(size, IPL_DEPTH_8U, 1);
	G = cvCreateImage(size, IPL_DEPTH_8U, 1);
	B = cvCreateImage(size, IPL_DEPTH_8U, 1);
	//obs_test  = cvCreateImage(size, IPL_DEPTH_8U, 1);
	obstaclestest = cvCreateImage(size, IPL_DEPTH_8U, 1);

    // ジオメトリ
    distance = cvCreateImage(size, IPL_DEPTH_32F, 1);
    angle = cvCreateImage(size, IPL_DEPTH_32F, 1);
	balldistance = cvCreateImage(size, IPL_DEPTH_32F, 1);
	ballangle = cvCreateImage(size, IPL_DEPTH_32F, 1);

    // マスク
    mask = NULL;

    // フィールドマップ
    map = NULL;
}

// --------------------------------------------------------------------------
// Images::~Images()
// デストラクタです。Imageクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Images::~Images()
{
    // メモリの開放
    cvReleaseImage(&camera);
    cvReleaseImage(&YUV);
    cvReleaseImage(&HLS);
    cvReleaseImage(&Y);
    cvReleaseImage(&U);
    cvReleaseImage(&V);
    cvReleaseImage(&H);
    cvReleaseImage(&L);
    cvReleaseImage(&S);
    cvReleaseImage(&red);
    cvReleaseImage(&yellow);
    cvReleaseImage(&green);
    cvReleaseImage(&white);
    cvReleaseImage(&black);
    cvReleaseImage(&field);
    cvReleaseImage(&edges);
    cvReleaseImage(&ball);
    cvReleaseImage(&lines);
    cvReleaseImage(&obstacles);
    cvReleaseImage(&position);
    cvReleaseImage(&buf);
	//cvReleaseImage(&obs_test);
	cvReleaseImage(&obstaclestest);

	cvReleaseImage(&pass);
	//cvReleaseImage(&pass_clone);
	cvReleaseImage(&passdeg);
	cvReleaseImage(&R); 
	cvReleaseImage(&G); 
	cvReleaseImage(&B);
    
	
	// ジオメトリ
    cvReleaseImage(&distance);
    cvReleaseImage(&angle);

    // マスク
    cvReleaseImage(&mask);

    // フィールドマップ
    cvReleaseImage(&map);
}