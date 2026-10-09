#ifndef __HEADER_DRAWSTUFF_PLUS__
#define __HEADER_DRAWSTUFF_PLUS__

/*************************************************************************
 *                                                                       *
 * ds+ (Drawstuff Plus)                                                  *
 * Copyright (c) 2001-2011 Hibikino-Musashi. All rights reserved.        *
 * Web: http://robocup.ksrp.or.jp/hibikino-musashi/                      *
 *                                                                       *
 * This library is free software; you can redistribute it and/or         *
 * modify it under the terms of EITHER:                                  *
 *   (1) The GNU Lesser General Public License as published by the Free  *
 *       Software Foundation; either version 2.1 of the License, or (at  *
 *       your option) any later version. The text of the GNU Lesser      *
 *       General Public License is included with this library in the     *
 *       file LICENSE.TXT.                                               *
 *   (2) The BSD-style license that is included with this library in     *
 *       the file LICENSE-BSD.TXT.                                       *
 *                                                                       *
 * This library is distributed in the hope that it will be useful,       *
 * but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the files    *
 * LICENSE.TXT and LICENSE-BSD.TXT for more details.                     *
 *                                                                       *
 *************************************************************************/

#ifdef DRAWSTUFF_EXPORTS
#define DS_API __declspec(dllexport)
#define DS_EXPORTS DS_API
#else 
#define DS_API __declspec(dllimport)
#define DS_EXPORTS 
#endif

#ifdef __cplusplus
#define DS_EXTERN extern "C"
#define DS_INLINE inline
#else
#define DS_EXTERN 
#define DS_INLINE static
#endif

// dsFunctions
#define DS_VERSION				0x0001
#define DRAWSTUFF_TITLE			"Simulation test environment"
#define DRAWSTUFF_TEXTURE_PATH	".\\textures"

// dsGetKeyState
#define DS_BACKSPACE			8
#define DS_TAB					9
#define DS_ENTER				13
#define DS_SHIFT				16
#define DS_CTRL					17
#define DS_ESCAPE				27
#define DS_LEFT					37
#define DS_UP					38
#define DS_RIGHT				39
#define DS_DOWN					40
#define DS_F1					112
#define DS_F2					113
#define DS_F3					114
#define DS_F4					115
#define DS_F5					116
#define DS_F6					117
#define DS_F7					118
#define DS_F8					119
#define DS_F9					120
#define DS_DELETE				127

// dsGetJoyState
#define DS_JOY_AVAILABLE		0x00000000l
#define DS_JOY_BUTTON1			0x00000001l
#define DS_JOY_BUTTON2			0x00000002l
#define DS_JOY_BUTTON3			0x00000004l
#define DS_JOY_BUTTON4			0x00000008l
#define DS_JOY_BUTTON5			0x00000010l
#define DS_JOY_BUTTON6			0x00000020l
#define DS_JOY_BUTTON7			0x00000040l
#define DS_JOY_BUTTON8			0x00000080l
#define DS_JOY_BUTTON9			0x00000100l
#define DS_JOY_BUTTON10			0x00000200l
#define DS_JOY_BUTTON11			0x00000400l
#define DS_JOY_BUTTON12			0x00000800l
#define DS_JOY_X_AXIS			0x00010000l
#define DS_JOY_Y_AXIS			0x00020000l
#define DS_JOY_Z_AXIS			0x00040000l
#define DS_JOY_R_AXIS			0x00080000l
#define DS_JOY_POV				0x00100000l

// dsSetTexture
#define DS_NONE      0
#define DS_WOOD      1
#define DS_CHECKERED 2
#define DS_GROUND    3
#define DS_SKY       4

// dsDrawTriangle
#define DS_WIREFRAME 0
#define DS_POLYFILL  1

// 定数
const double DS_PI    = 3.14159265358979323846264338327;
const double DS_E     = 2.71828182845904523536028747135;
const double DS_SQRT2 = 1.41421356237309504880168872420;
const double DS_SQRT3 = 1.73205080756887729352744634150;
const double DS_TO_DEG	= 180.0/DS_PI;
const double DS_TO_RAD	= DS_PI/180.0;

// コールバック設定
typedef struct DS_EXPORTS _DS_FUNCTIONS {
	int version;					// バージョン
	void (*start)(void);			// 開始時に呼ばれる関数
	void (*stop)(void);				// 終了時に呼ばれる関数
	void (*step)(int pause);		// シミュレーションループ
	void (*command)(int cmd);		// キーが押されたときに呼ばれる
	void (*open)(char *filename);	// ファイルを開いたとき
	char *path_to_textures;			// テクスチャのパス
	char *title;					// タイトル
	_DS_FUNCTIONS();				// コンストラクタ
	virtual ~_DS_FUNCTIONS();		// デストラクタ
} dsFunctions;

// 三角メッシュ(.x)データ
typedef struct DS_EXPORTS _DS_TRIMESH {
	float        *vertices;			// 頂点
	int           vertexCount;		// 頂点数
	unsigned int *indices;			// インデックス
	int           indexCount;		// インデックス数
	float        *normals;			// 法線
	int           normalCount;		// 法線数
	_DS_TRIMESH();					// コンストラクタ
	virtual ~_DS_TRIMESH();			// デストラクタ
} *dsTriMesh;

// サウンド(.wav)
typedef const char *dsSound;

//-----------------------------------------------------------------------------
// dsSetTexture(テクスチャ番号[0:なし 1:木目 2チェック柄])
// 物体のテクスチャを設定します
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetTexture(int texture_number);

//-----------------------------------------------------------------------------
// dsSetColor(赤[0.0～1.0], 緑[0.0～1.0], 青[0.0～1.0], 透明度[0.0～1.0])
// 物体(文字)の色(R,G,B,A)を設定します
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetColor(float red, float green, float blue, float alpha = 1.0);

//-----------------------------------------------------------------------------
// dsSetBackgroundColor(赤[0.0～1.0], 緑[0.0～1.0], 青[0.0～1.0])
// 背景の色(R,G,B)を設定します
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetBackgroundColor(float red, float green, float blue);

//-----------------------------------------------------------------------------
// dsSetViewpoint(座標[m], 向き[deg])
// カメラの位置、角度を設定
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetViewpoint(float xyz[3], float hpr[3]);

//-----------------------------------------------------------------------------
// dsGetViewpoint(座標[m], 向き[deg])
// カメラの位置、角度を取得
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsGetViewpoint(float xyz[3], float hpr[3]);

//-----------------------------------------------------------------------------
// dsPrintf(メッセージ)
// 文字列の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsPrintf(const char *fmt, ...);

//-----------------------------------------------------------------------------
// dsDrawText(X座標, Y座標, メッセージ)
// 指定位置に文字列を描画する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawText(int x, int y, const char *msg);

//-----------------------------------------------------------------------------
// dsProject(モデル位置, ウィンドウ位置X, ウィンドウ位置Y)
// モデル座標をウィンドウ座標に変換する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsProject(const double pos[3], int *x, int *y, int *z = 0);

//-----------------------------------------------------------------------------
// dsUnProject(ウィンドウ位置X, ウィンドウ位置Y, モデル位置)
// ウィンドウ座標をモデル座標に変換する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsUnProject(int x, int y, double pos[3]);

//-----------------------------------------------------------------------------
// dsDrawSphere(位置, 姿勢, 半径)
// 球の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawSphere(const float pos[3], const float R[12], float radius);
DS_EXTERN DS_API void dsDrawSphereD(const double pos[3], const double R[12], double radius);

//-----------------------------------------------------------------------------
// dsSetSphereQuality(面分割数)
// 球のクオリティ設定（デフォルト：3）
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetSphereQuality(int n);

//-----------------------------------------------------------------------------
// dsDrawCylinder(位置, 姿勢, 長さ, 半径)
// 円柱の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawCylinder(const float pos[3], const float R[12], float length, float radius);
DS_EXTERN DS_API void dsDrawCylinderD(const double pos[3], const double R[12], double length, double radius);

//-----------------------------------------------------------------------------
// dsDrawCapsule(位置, 姿勢, 長さ, 半径)
// カプセルの描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawCapsule(const float pos[3], const float R[12], float length, float radius);
DS_EXTERN DS_API void dsDrawCapsuleD(const double pos[3], const double R[12], double length, double radius);

//-----------------------------------------------------------------------------
// dsSetCapsuleQuality(面分割数)
// カプセルのクオリティ設定（デフォルト：8）
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetCapsuleQuality(int n);

//-----------------------------------------------------------------------------
// dsDrawBox(位置, 姿勢, 寸法)
// 直方体の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawBox(const float pos[3], const float R[12], const float sides[3]);
DS_EXTERN DS_API void dsDrawBoxD(const double pos[3], const double R[12], const double sides[3]);

//-----------------------------------------------------------------------------
// dsDrawLine(位置1, 位置2)
// 位置1から位置2に向かう線の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawLine(const float pos1[3], const float pos2[3]);
DS_EXTERN DS_API void dsDrawLineD(const double _pos1[3], const double _pos2[3]);

//-----------------------------------------------------------------------------
// dsSetDrawMode(描画モード[0:ワイヤーフレーム 1:デフォルト])
// 描画モードの切り替え
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetDrawMode(int mode);

//-----------------------------------------------------------------------------
// dsDrawTriangle(位置, 姿勢, 頂点1, 頂点2, 頂点3, 描画モード)
// 三角メッシュの描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawTriangle(const float pos[3], const float R[12], const float *v0, const float *v1, const float *v2, int solid = DS_POLYFILL);
DS_EXTERN DS_API void dsDrawTriangleD(const double pos[3], const double R[12], const double *v0, const double *v1, const double *v2, int solid = DS_POLYFILL);

//-----------------------------------------------------------------------------
// dsDrawConvex(位置, 姿勢, 面, 面数, 頂点, 頂点数, ポリゴン)
// 凸包の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDrawConvex(const float pos[3], const float R[12], float *_planes, unsigned int _planecount, float *_points, unsigned int _pointcount, unsigned int *_polygons);
DS_EXTERN DS_API void dsDrawConvexD(const double pos[3], const double R[12], double *_planes, unsigned int _planecount, double *_points, unsigned int _pointcount, unsigned int *_polygons);

//-----------------------------------------------------------------------------
// dsSimulationLoop(引数の数, 引数リスト, 画面幅, 画面高さ, 設定情報)
// シミュレーションのメインループ
// オプション：-notex              テクスチャ無効
//             -noshadow           影無効
//             -pause              停止状態から開始
//             -fullscreen         全画面表示
//             -texturepath "..."  テクスチャのパス
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSimulationLoop(int argc, char **argv, int width, int height, dsFunctions *fn);

//-----------------------------------------------------------------------------
// dsGetKeyState(仮想キー[0～255])
// 指定されたキーの入力情報を返す
// 戻り値 押されていない:0 押された:1
//-----------------------------------------------------------------------------
DS_EXTERN DS_API int dsGetKeyState(int key);

//-----------------------------------------------------------------------------
// dsGetJoyState(入力)
// ジョイスティックの入力情報を返す
// 戻り値 入力されていない:0 入力された:1
//-----------------------------------------------------------------------------
DS_EXTERN DS_API int dsGetJoyState(int input);

//-----------------------------------------------------------------------------
// dsGetWindowHandle(引数なし)
// シミュレーション画面のウィンドウハンドルを取得します
// 戻り値 ウィンドウハンドル(HWND)
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void *dsGetWindowHandle(void);

//-----------------------------------------------------------------------------
// dsCreateTrackbar(トラックバーの名前, 最小値, 最大値, 値へのポインタ)
// トラックバーを作成します -32767～+32768の範囲で設定可能です
// 戻り値 失敗:0 成功:1
//-----------------------------------------------------------------------------
DS_EXTERN DS_API int dsCreateTrackbar(const char *name, int min = 0, int max = 255, int *val = 0);

//-----------------------------------------------------------------------------
// dsGetTrackbarPos(トラックバーの名前)
// トラックバーの値を取得します
// 戻り値 トラックバーの現在位置
//-----------------------------------------------------------------------------
DS_EXTERN DS_API int dsGetTrackbarPos(const char *name);

//-----------------------------------------------------------------------------
// dsSetTrackbarPos(設定値)
// トラックバーの位置を設定します
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsSetTrackbarPos(const char *name, int val);

//-----------------------------------------------------------------------------
// dsStop(終了コード)
// シミュレーションを終了させる
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsStop(int exit = 0);

//-----------------------------------------------------------------------------
// dsElapsedTime(シミュレーションステップの最大値)
// 最適なステップを与える
// 戻り値 ステップ[s]
//-----------------------------------------------------------------------------
DS_EXTERN DS_API float  dsElapsedTime(float maxStep = 0.05);
DS_EXTERN DS_API double dsElapsedTimeD(double maxStep = 0.05);

//-----------------------------------------------------------------------------
// dsGetTickCount(引数なし)
// 高精度タイマー
// 戻り値 システム起動からの経過時間[ms]
//-----------------------------------------------------------------------------
DS_EXTERN DS_API double dsGetTickCount(void);

//-----------------------------------------------------------------------------
// dsLoadSound(ファイル名);
// 指定されたサウンド(.wav)を読み込む
// 戻り値 成功:サウンドID 失敗:NULL
//-----------------------------------------------------------------------------
DS_EXTERN DS_API dsSound dsLoadSound(const char *filename);

//-----------------------------------------------------------------------------
// dsPlaySound(サウンド);
// サウンドを再生する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsPlaySound(dsSound sound);

//-----------------------------------------------------------------------------
// dsReleaseSound(サウンド);
// サウンドを解放する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsReleaseSound(dsSound sound);

//-----------------------------------------------------------------------------
// dsError(メッセージ)
// エラーを表示して終了する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsError(const char *msg, ...);

//-----------------------------------------------------------------------------
// dsDebug(メッセージ)
// エラーとコアダンプを出力して終了する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsDebug(const char *msg, ...);

//-----------------------------------------------------------------------------
// dsWarning(メッセージ)
// 警告を表示する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsWarning(const char *msg, ...);

//-----------------------------------------------------------------------------
// dsPrint(メッセージ)
// コンソール画面に文字を表示する
// 戻り値 なし
//-----------------------------------------------------------------------------
DS_EXTERN DS_API void dsPrint(const char *msg, ...);

//-----------------------------------------------------------------------------
// dsLoadMeshFromX(ファイル名)
// Xファイルを読み込んで、メッシュ情報をdsTriMesh構造体に代入する
// 戻り値 成功:三角メッシュ情報 失敗:NULL
//
// 3Dモデルを作成する場合は、四角形面を三角形化する必要があります。
// モデルの座標系をDirect3D等で使われる左手座標系にした場合は、ODEのAPIである
// dRFromAxisAndAngle関数を使ってモデルの向きを調整してください。
// ワンスキンメッシュのみ対応しています。
// UVマッピングや四角形メッシュには非対応です。
//
//-----------------------------------------------------------------------------
DS_EXTERN DS_API dsTriMesh dsLoadMeshFromX(const char *filename);

//---------------------------------------------------------------
// dsTriMeshDestroy(三角メッシュ情報)
// 確保したメモリを解放する
// 戻り値 なし
//---------------------------------------------------------------
DS_EXTERN DS_API void dsTriMeshDestroy(dsTriMesh trimesh);

//---------------------------------------------------------------
// dsDrawTriMesh(位置, 姿勢, 三角メッシュ情報, 描画モード)
// 三角メッシュ(.x)を描画
// 戻り値 なし
//---------------------------------------------------------------
DS_EXTERN DS_API void dsDrawTriMesh(const float pos[3], const float R[12], dsTriMesh trimesh, int solid = DS_POLYFILL);
DS_EXTERN DS_API void dsDrawTriMeshD(const double pos[3], const double R[12], dsTriMesh trimesh, int solid = DS_POLYFILL);

// 下位API互換
#define dsSetColorAlpha dsSetColor
#define dsDrawCappedCylinder dsDrawCapsule
#define dsDrawCappedCylinderD dsDrawCapsuleD
#define dsSetCappedCylinderQuality dsSetCapsuleQuality

// 単精度・倍精度互換
#ifdef dDOUBLE
#define dsDrawSphere   dsDrawSphereD
#define dsDrawBox      dsDrawBoxD
#define dsDrawCylinder dsDrawCylinderD
#define dsDrawCapsule  dsDrawCapsuleD
#define dsDrawLine	   dsDrawLineD
#define dsDrawTriangle dsDrawTriangleD
#define dsDrawConvex   dsDrawConvexD
#define dsDrawTriMesh  dsDrawTriMeshD
#define dsElapsedTime  dsElapsedTimeD
#endif

#endif