#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::saveFieldMap(ファイル名)
// フィールドマップ(.bmp)を生成
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::saveFieldMap(const char *filename)
{
	int lineWidth = (int)(LINE_WIDTH*METER_TO_PIXEL);					// ラインの太さ
	int width = (int)(FIELD_WIDTH*METER_TO_PIXEL);						// フィールド幅
	int height = (int)(FIELD_HEIGHT*METER_TO_PIXEL);					// フィールド高さ
	int goalWidth = (int)(GOAL_WIDTH*METER_TO_PIXEL);					// ゴール幅
	int goalHeight = (int)(GOAL_HEIGHT*METER_TO_PIXEL);					// ゴール高さ
	int goalAreaWidth = (int)(GOAL_AREA_WIDTH*METER_TO_PIXEL);			// ゴールエリア幅
	int goalAreaHeight = (int)(GOAL_AREA_HEIGHT*METER_TO_PIXEL);		// ゴールエリア高さ
	int penaltyAreaWidth = (int)(PENALTY_AREA_WIDTH*METER_TO_PIXEL);	// ペナルティエリア幅
	int penaltyAreaHeight = (int)(PENALTY_AREA_HEIGHT*METER_TO_PIXEL);	// ペナルティエリア高さ
	int centerRad = (int)(CENTER_RADIUS*METER_TO_PIXEL);				// センターサークル半径
	int cornerRad = (int)(CORNER_RADIUS*METER_TO_PIXEL);				// コーナー半径

	// 描画点
	CvPoint ptField[6], ptGoal[8], ptGoalArea[8], ptPenaltyArea[8], ptCorner[8];

	// フィールドの4隅とセンターラインの両側の点
	ptField[0] = cvPoint(images.center.x - width / 2, images.center.y - height / 2);
	ptField[1] = cvPoint(images.center.x + width / 2, images.center.y - height / 2);
	ptField[2] = cvPoint(images.center.x - width / 2, images.center.y + height / 2);
	ptField[3] = cvPoint(images.center.x + width / 2, images.center.y + height / 2);
	ptField[4] = cvPoint(images.center.x - width / 2, images.center.y);
	ptField[5] = cvPoint(images.center.x + width / 2, images.center.y);

	// コーナー
	ptCorner[0] = cvPoint(ptField[0].x, ptField[0].y + cornerRad);
	ptCorner[1] = cvPoint(ptField[0].x + cornerRad, ptField[0].y);
	ptCorner[2] = cvPoint(ptField[1].x, ptField[1].y + cornerRad);
	ptCorner[3] = cvPoint(ptField[1].x - cornerRad, ptField[1].y);
	ptCorner[4] = cvPoint(ptField[2].x, ptField[2].y - cornerRad);
	ptCorner[5] = cvPoint(ptField[2].x + cornerRad, ptField[2].y);
	ptCorner[6] = cvPoint(ptField[3].x, ptField[3].y - cornerRad);
	ptCorner[7] = cvPoint(ptField[3].x - cornerRad, ptField[3].y);

	// ゴール
	ptGoal[0] = cvPoint(images.center.x - goalWidth / 2, images.center.y - height / 2);
	ptGoal[1] = cvPoint(images.center.x + goalWidth / 2, images.center.y - height / 2);
	ptGoal[2] = cvPoint(images.center.x - goalWidth / 2, images.center.y - height / 2 - goalHeight);
	ptGoal[3] = cvPoint(images.center.x + goalWidth / 2, images.center.y - height / 2 - goalHeight);
	ptGoal[4] = cvPoint(images.center.x - goalWidth / 2, images.center.y + height / 2);
	ptGoal[5] = cvPoint(images.center.x + goalWidth / 2, images.center.y + height / 2);
	ptGoal[6] = cvPoint(images.center.x - goalWidth / 2, images.center.y + height / 2 + goalHeight);
	ptGoal[7] = cvPoint(images.center.x + goalWidth / 2, images.center.y + height / 2 + goalHeight);

	// ゴールエリアの四角形4隅、上下で8点
	ptGoalArea[0] = cvPoint(images.center.x - goalAreaWidth / 2, images.center.y - height / 2);
	ptGoalArea[1] = cvPoint(images.center.x + goalAreaWidth / 2, images.center.y - height / 2);
	ptGoalArea[2] = cvPoint(images.center.x - goalAreaWidth / 2, images.center.y - height / 2 + goalAreaHeight);
	ptGoalArea[3] = cvPoint(images.center.x + goalAreaWidth / 2, images.center.y - height / 2 + goalAreaHeight);
	ptGoalArea[4] = cvPoint(images.center.x - goalAreaWidth / 2, images.center.y + height / 2);
	ptGoalArea[5] = cvPoint(images.center.x + goalAreaWidth / 2, images.center.y + height / 2);
	ptGoalArea[6] = cvPoint(images.center.x - goalAreaWidth / 2, images.center.y + height / 2 - goalAreaHeight);
	ptGoalArea[7] = cvPoint(images.center.x + goalAreaWidth / 2, images.center.y + height / 2 - goalAreaHeight);

	// ペナルティエリアの四角形4隅、上下で8点
	ptPenaltyArea[0] = cvPoint(images.center.x - penaltyAreaWidth / 2, images.center.y - height / 2);
	ptPenaltyArea[1] = cvPoint(images.center.x + penaltyAreaWidth / 2, images.center.y - height / 2);
	ptPenaltyArea[2] = cvPoint(images.center.x - penaltyAreaWidth / 2, images.center.y - height / 2 + penaltyAreaHeight);
	ptPenaltyArea[3] = cvPoint(images.center.x + penaltyAreaWidth / 2, images.center.y - height / 2 + penaltyAreaHeight);
	ptPenaltyArea[4] = cvPoint(images.center.x - penaltyAreaWidth / 2, images.center.y + height / 2);
	ptPenaltyArea[5] = cvPoint(images.center.x + penaltyAreaWidth / 2, images.center.y + height / 2);
	ptPenaltyArea[6] = cvPoint(images.center.x - penaltyAreaWidth / 2, images.center.y + height / 2 - penaltyAreaHeight);
	ptPenaltyArea[7] = cvPoint(images.center.x + penaltyAreaWidth / 2, images.center.y + height / 2 - penaltyAreaHeight);

	// 画像の初期化
	IplImage *cvMapBmp = cvCreateImage(images.size, IPL_DEPTH_8U, 1);
	cvSetZero(cvMapBmp);

	// センターサークル
	cvCircle(cvMapBmp, images.center, centerRad, cvScalarAll(255), lineWidth);

	// フィールド
	cvLine(cvMapBmp, ptField[0], ptField[1], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptField[1], ptField[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptField[3], ptField[2], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptField[2], ptField[0], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptField[4], ptField[5], cvScalarAll(255), lineWidth);

	// コーナー
	cvLine(cvMapBmp, ptCorner[0], ptCorner[1], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptCorner[2], ptCorner[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptCorner[4], ptCorner[5], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptCorner[6], ptCorner[7], cvScalarAll(255), lineWidth);

	// ゴール
	cvLine(cvMapBmp, ptGoal[0], ptGoal[2], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoal[1], ptGoal[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoal[2], ptGoal[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoal[4], ptGoal[6], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoal[5], ptGoal[7], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoal[6], ptGoal[7], cvScalarAll(255), lineWidth);

	// ゴールエリア
	cvLine(cvMapBmp, ptGoalArea[0], ptGoalArea[2], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoalArea[1], ptGoalArea[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoalArea[2], ptGoalArea[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoalArea[4], ptGoalArea[6], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoalArea[5], ptGoalArea[7], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptGoalArea[6], ptGoalArea[7], cvScalarAll(255), lineWidth);

	// フィールドエリア
	cvLine(cvMapBmp, ptPenaltyArea[0], ptPenaltyArea[2], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptPenaltyArea[1], ptPenaltyArea[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptPenaltyArea[2], ptPenaltyArea[3], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptPenaltyArea[4], ptPenaltyArea[6], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptPenaltyArea[5], ptPenaltyArea[7], cvScalarAll(255), lineWidth);
	cvLine(cvMapBmp, ptPenaltyArea[6], ptPenaltyArea[7], cvScalarAll(255), lineWidth);

	// 画像を保存
	int ret = cvSaveImage(filename, cvMapBmp);

	// メモリ解放
	cvReleaseImage(&cvMapBmp);

	return ret;
}

// --------------------------------------------------------------------------
// Vision::loadFieldMap(ファイル名)
// フィールドマップ(.bmp)の読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadFieldMap(const char *filename)
{
	// ファイルがなければ生成
	if (!muFileExist(filename)) saveFieldMap(filename);

	// 読み込み
	if (!(images.map = cvLoadImage(filename, 0))) {
		muError("フィールドマップの読み込みに失敗しました");
		return 0;
	}
	return 1;
}

// --------------------------------------------------------------------------
// Vision::loadLikelihoodMap(ファイル名)
// 尤度場マップ(.bmp)の読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadLikelihoodMap(const char *filename)
{
	// 尤度場マップの読み込み
	if (!(images.Likelihoodmap = cvLoadImage(filename, 0))) {
		muError("尤度場マップの読み込みに失敗しました");
		return 0;
	}

	return 1;
}

// --------------------------------------------------------------------------
// Vision::loadFieldMap(ファイル名)
// エラーマップ(.bmp)の読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadErrMap(const char *filename)
{
	// 誤差マップの読み込み
	if (!(images.Errmap = cvLoadImage(filename, 0))) {
		muError("誤差マップの読み込みに失敗しました");
		return 0;
	}

	return 1;
}
