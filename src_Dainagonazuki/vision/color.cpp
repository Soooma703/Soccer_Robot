#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::bumpy(カーネルサイズ)
// 凹凸係数による輝度補正
// images.Y を補正済み輝度で上書きする
// 戻り値 なし
// hanaoka20260415
// --------------------------------------------------------------------------
void Vision::bumpy(int kernel)
{
	assert(kernel % 2 == 1);

	IplImage* Y_float = cvCreateImage(images.size, IPL_DEPTH_32F, 1);
	IplImage* Y_mean = cvCreateImage(images.size, IPL_DEPTH_32F, 1);
	IplImage* Y_corr = cvCreateImage(images.size, IPL_DEPTH_32F, 1);

	// 8bit → float に変換
	cvConvertScale(images.Y, Y_float, 1.0, 0.0);

	// 局所平均
	cvSmooth(Y_float, Y_mean, CV_BLUR, kernel, kernel);

	// 凹凸係数 = Y / Y_mean
	cvDiv(Y_float, Y_mean, Y_corr, 1.0);

	// 閾値で2値化して images.Y に上書き
	const float rij = 1.005f;
	for (int h = 0; h < images.size.height; h++) {
		for (int w = 0; w < images.size.width; w++) {
			float val = *((float*)Y_corr->imageData + h * images.size.width + w);
			CV_IMAGE_ELEM(images.Y, uchar, h, w) = (val > rij) ? 30 : 245;
		}
	}

	cvReleaseImage(&Y_float);
	cvReleaseImage(&Y_mean);
	cvReleaseImage(&Y_corr);
}

// --------------------------------------------------------------------------
// Vision::extractRed(引数なし) 
// 入力画像のヒストグラムを表示し、赤色を検出する。
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractRed(void)
{

	//moeko改良2017/06/19
	
	cvThreshold(images.Y, images.red, thresholds->maxRedY, 255, CV_THRESH_BINARY_INV);
	cvThreshold(images.U, images.buf, thresholds->maxRedU, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.red, images.buf, images.red);
	cvThreshold(images.V, images.buf, thresholds->maxRedV, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.red, images.buf, images.red);
	cvAnd(images.red, images.mask, images.red);
	
	/*
	cvThreshold(images.Y, images.red, thresholds->maxRedY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.red, images.red, thresholds->minRedY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxRedU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minRedU, 255, CV_THRESH_BINARY);
	cvAnd(images.red, images.buf, images.red);
	cvThreshold(images.V, images.buf, thresholds->maxRedV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minRedV, 255, CV_THRESH_BINARY);
	cvAnd(images.red, images.buf, images.red);

	cvThreshold(images.H, images.buf, thresholds->maxRedH, 255, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minRedH, 255, CV_THRESH_BINARY);
	cvAnd(images.red, images.buf, images.red);

	//マスクで切り抜き
	cvAnd(images.red, images.mask, images.red);
	*/

}





// --------------------------------------------------------------------------
// Vision::extractYellow(引数なし) 
// 黄色を検出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractYellow(void)
{
	// 色抽出
	cvThreshold(images.Y, images.yellow, thresholds->maxYellowY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.yellow, images.yellow, thresholds->minYellowY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxYellowU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minYellowU, 255, CV_THRESH_BINARY);
	cvAnd(images.yellow, images.buf, images.yellow);
	cvThreshold(images.V, images.buf, thresholds->maxYellowV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minYellowV, 255, CV_THRESH_BINARY);
	cvAnd(images.yellow, images.buf, images.yellow);
	cvThreshold(images.H, images.buf, thresholds->maxYellowH, 255, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minYellowH, 255, CV_THRESH_BINARY);
	cvAnd(images.yellow, images.buf, images.yellow);

	//マスクで切り抜き
	cvAnd(images.yellow, images.mask, images.yellow);
	
}

// --------------------------------------------------------------------------
// Vision::extractGreen(引数なし)
// 緑を抽出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractGreen(void)
{
	// 色抽出
	cvThreshold(images.Y, images.green, thresholds->maxGreenY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.green, images.green, thresholds->minGreenY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxGreenU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minGreenU, 255, CV_THRESH_BINARY);
	cvAnd(images.green, images.buf, images.green);
	cvThreshold(images.V, images.buf, thresholds->maxGreenV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minGreenV, 255, CV_THRESH_BINARY);
	cvAnd(images.green, images.buf, images.green);

	// マスクで切り抜き
	cvAnd(images.green, images.mask, images.green);
}

// --------------------------------------------------------------------------
// Vision::extractWhite(データ)
// 白色を検出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractWhite(void)
{
	// 色抽出
	cvThreshold(images.Y, images.white, thresholds->maxWhiteY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.white, images.white, thresholds->minWhiteY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxWhiteU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minWhiteU, 255, CV_THRESH_BINARY);
	cvAnd(images.white, images.buf, images.white);
	cvThreshold(images.V, images.buf, thresholds->maxWhiteV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minWhiteV, 255, CV_THRESH_BINARY);
	cvAnd(images.white, images.buf, images.white);

	// マスクで切り抜き
	cvAnd(images.white, images.mask, images.white);

}

// --------------------------------------------------------------------------
// Vision::extractBlack(引数なし)
// 黒色を抽出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractBlack(void)
{
	//   // 色抽出
	//   cvThreshold(images.Y,     images.black, thresholds->maxBlackY, 0,   CV_THRESH_TOZERO_INV);
	//   cvThreshold(images.black, images.black, thresholds->minBlackY, 255, CV_THRESH_BINARY);
	//   cvThreshold(images.U,     images.buf,   thresholds->maxBlackU, 0,   CV_THRESH_TOZERO_INV);
	//   cvThreshold(images.buf,   images.buf,   thresholds->minBlackU, 255, CV_THRESH_BINARY);
	//   cvAnd(images.black, images.buf, images.black);
	//   cvThreshold(images.V,     images.buf,   thresholds->maxBlackV, 0,   CV_THRESH_TOZERO_INV);
	//   cvThreshold(images.buf,   images.buf,   thresholds->minBlackV, 255, CV_THRESH_BINARY);
	//   cvAnd(images.black, images.buf, images.black);

	//   // マスクで切り抜き
	//images.obstaclestest = cvCloneImage(images.black);
	//   cvAnd(images.black, images.mask, images.black);

	//moeko改良2017/06/19
	cvThreshold(images.Y, images.black, thresholds->maxBlackY, 255, CV_THRESH_BINARY_INV);
	cvThreshold(images.U, images.buf, thresholds->maxBlackU, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.black, images.buf, images.black);
	cvThreshold(images.V, images.buf, thresholds->maxBlackV, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.black, images.buf, images.black);
	cvAnd(images.black, images.mask, images.black);


}



// --------------------------------------------------------------------------
// Vision::extractBlack_pass(引数なし)
// パス時に使う
//黒色を抽出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractMagenta(void)
{
	// 色抽出
	cvThreshold(images.Y, images.pass, thresholds->maxMagentaY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.pass, images.pass, thresholds->minMagentaY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxMagentaU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaU, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);
	cvThreshold(images.V, images.buf, thresholds->maxMagentaV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaV, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);

	cvThreshold(images.H, images.buf, thresholds->maxMagentaH, 255, CV_THRESH_TOZERO);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaH, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.pass, images.buf, images.pass);
	// マスクで切り抜き
	cvAnd(images.pass, images.mask, images.pass);

	/*
	cvThreshold(images.R, images.pass, thresholds->maxMagentaY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.pass, images.pass, thresholds->minMagentaY, 255, CV_THRESH_BINARY);
	cvThreshold(images.G, images.buf, thresholds->maxMagentaU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaU, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);
	cvThreshold(images.B, images.buf, thresholds->maxMagentaV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaV, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);

	cvThreshold(images.H, images.buf, thresholds->maxMagentaH, 255, CV_THRESH_TOZERO);
	cvThreshold(images.buf, images.buf, thresholds->minMagentaH, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.pass, images.buf, images.pass);
	// マスクで切り抜き
	cvAnd(images.pass, images.mask, images.pass);
	*/
	
	
}

// --------------------------------------------------------------------------
// Vision::extractCyan(引数なし)
// パス時に使う
//黒色を抽出する
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::extractCyan(void)
{
	// 色抽出
	cvThreshold(images.Y, images.pass, thresholds->maxCyanY, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.pass, images.pass, thresholds->minCyanY, 255, CV_THRESH_BINARY);
	cvThreshold(images.U, images.buf, thresholds->maxCyanU, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minCyanU, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);
	cvThreshold(images.V, images.buf, thresholds->maxCyanV, 0, CV_THRESH_TOZERO_INV);
	cvThreshold(images.buf, images.buf, thresholds->minCyanV, 255, CV_THRESH_BINARY);
	cvAnd(images.pass, images.buf, images.pass);

	cvThreshold(images.H, images.buf, thresholds->maxCyanH, 255, CV_THRESH_TOZERO);
	cvThreshold(images.buf, images.buf, thresholds->minCyanH, 255, CV_THRESH_BINARY_INV);
	cvAnd(images.pass, images.buf, images.pass);
	// マスクで切り抜き
	cvAnd(images.pass, images.mask, images.pass);

}