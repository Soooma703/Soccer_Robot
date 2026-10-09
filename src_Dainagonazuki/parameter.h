#ifndef __HEADER_PARAMETERS__
#define __HEADER_PARAMETERS__


// オプション
#define OUTPUT_LOG          1   // ログ出力         (0:OFF 1:ON)
#define DEFENSE_BEHAVIOR    4   // LIN (0: normal defense

// 1: big ball area             2: same as 1 + fixed positions
// 3: middle and big ball area  4: same as 3 + fixed positions
// 5: only fixed positions (to show, it isn't enough)
#define MULTITHREAD				1 // マルチスレッド化

// カメラ解像度用オプション
#define CAMERA_SIZE         0   // 解像度変更   (0:240 1:480)

// Configファイルパス(DIR_CONFIGにある)
#define DIR_CONFIG				"C:/musashi_config/"
#define DIR_LOG					"C:/musashi_config/log/"
#define DIR_LOG_FILE1			"C:/musashi_config/log/file1/"
#define DIR_LOG_FILE2			"C:/musashi_config/log/file2/"
#define DIR_LOG_FILE3			"C:/musashi_config/log/file3/"
#define DIR_LOG_CHIKUSHI		"C:/musashi_config/log/CHIKUSHI/"
#define DIR_LOG_MACHIDA			"C:/musashi_config/log/MACHIDA/"
#define DIR_LOG_MINAMI			"C:/musashi_config/log/MINAMI/"
#define FILE_CONFIG			    "player.ini"
#define FILE_CONFIG_SIMULATOR   "simulator.ini"

// Resourceファイルパス(VS-Projectと同じフォルダにある)
#define FILE_SPLASH             "imgs/splash.bmp"
#define FILE_START_SOUND        "wave/start.wav"
#define FILE_SHOOT_SOUND        "wave/shoot.wav"
#define FILE_PASS_SOUND         "wave/pass.wav"
#define FILE_DESTROY_SOUND      "wave/destroy.wav"
#define FILE_START_AC_SOUND     "wave/start-AC.wav"
#define FILE_PAGE_SOUND         "wave/page.wav"
#define FILE_MODE4_SOUND        "wave/mode4.wav"
#define FILE_MODE3_SOUND        "wave/mode3.wav"
#define FILE_MODE2_SOUND        "wave/mode2.wav"
#define FILE_MODE1_SOUND        "wave/mode1.wav"
#define FILE_DO_SOUND           "wave/do.wav"
#define FILE_AKAN_SOUND         "wave/akan_2_1.wav"
#define FILE_MIENAI_SOUND       "wave/mienai.wave"	
#define FILE_DEBUG_IMAGE		"others/rawimages_plus.png"	//2017 Tominaga


// Practice Big Field(2020.02.24)
//const double LINE_WIDTH = 0.125;   // ライン幅 line width
//const double FIELD_WIDTH = 13.3;   // フィールド幅 field y
//const double FIELD_HEIGHT = 20.80;   // フィールド高さ field x
//const double GOAL_WIDTH = 2.4;    // ゴール幅 goal y
//const double GOAL_HEIGHT = 1.0;    //  ゴール高さ goal x
//const double GOAL_AREA_WIDTH = 3.34;   // ゴールエリア幅 goal area y
//const double GOAL_AREA_HEIGHT = 0.73;    // ゴールエリア高さ goal area x
//const double PENALTY_AREA_WIDTH = 6.32;   // ペナルティエリア幅 penalty area y
//const double PENALTY_AREA_HEIGHT = 2.20;   // ペナルティエリア高さ penalty area x
//const double CENTER_RADIUS = 1.94;    // センターサークル半径 center circle r
//const double CORNER_RADIUS = 0.65;    // コーナー半径 coner r
//const double OFFSET_FIELD = 0.58;    // フィールド外の幅 outside field width

// micro(2023.03.7)
//const double LINE_WIDTH = 0.05;   // ライン幅
//const double FIELD_WIDTH = 1.50;    // フィールド幅
//const double FIELD_HEIGHT = 4.00;    // フィールド高さ
//const double GOAL_WIDTH = 1.50;    // ゴール幅
//const double GOAL_HEIGHT = 0.0;    // ゴール高さ
//const double GOAL_AREA_WIDTH = 1.50;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT = 0.50;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH = 1.50;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 0.50;    // ペナルティエリア高さ
//const double CENTER_RADIUS = 0.50;    // センターサークル半径
//const double CORNER_RADIUS = 0.00;    // コーナー半径
//const double OFFSET_FIELD = 0.58;    // フィールド外の幅
									 
//// Field Demo cloth
//const double LINE_WIDTH = 0.125; //0.10;       //0.125;   // ライン幅
//const double FIELD_WIDTH = 3.48;  //4.40;    // フィールド幅
//const double FIELD_HEIGHT = 8.96;// 5.7;     //9.00;    // フィールド高さ
//const double GOAL_WIDTH = 0.0; // 2.0;    // ゴール幅
//const double GOAL_HEIGHT = 0.0; // 1.00;    // ゴール高さ
//const double GOAL_AREA_WIDTH = 3.48; //4.40;     //  3.50;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT = 0.70; //1.0;     //  0.75;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH = 3.48;// .0;     //2.5;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 0.70;    // ペナルティエリア高さ
//const double CENTER_RADIUS       = 0.92;         //1.00;    // センターサークル半径
//const double CORNER_RADIUS       = 0.0;    // コーナー半径


//// Field Demo minimini
//const double LINE_WIDTH = 0.10; //0.10;       //0.125;   // ライン幅
//const double FIELD_WIDTH = 3.02;  //4.40;    // フィールド幅
//const double FIELD_HEIGHT = 4.90;// 5.7;     //9.00;    // フィールド高さ
//const double GOAL_WIDTH = 0.0; // 2.0;    // ゴール幅
//const double GOAL_HEIGHT = 0.0; // 1.00;    // ゴール高さ
//const double GOAL_AREA_WIDTH = 3.02; //4.40;     //  3.50;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT = 0.41; //1.0;     //  0.75;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH = 0.0;// .0;     //2.5;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 0.0;    // ペナルティエリア高さ
//const double CENTER_RADIUS       = 1.02;         //1.00;    // センターサークル半径
//const double CORNER_RADIUS       = 0.0;    // コーナー半径

//////// Field Demo mini
//const double LINE_WIDTH = 0.10; //0.10;       //0.125;   // ライン幅
//const double FIELD_WIDTH = 3.02;  //4.40;    // フィールド幅
//const double FIELD_HEIGHT = 6.06;// 5.7;     //9.00;    // フィールド高さ
//const double GOAL_WIDTH = 0.0; // 2.0;    // ゴール幅
//const double GOAL_HEIGHT = 0.0; // 1.00;    // ゴール高さ
//const double GOAL_AREA_WIDTH = 2.02; //4.40;     //  3.50;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT = 1.01; //1.0;     //  0.75;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH = 0.0;// .0;     //2.5;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 0.0;    // ペナルティエリア高さ
//const double CENTER_RADIUS = 1.02;         //1.00;    // センターサークル半径
//const double CORNER_RADIUS = 0.0;    // コーナー半径

////World Cup Sydney2019
//const double LINE_WIDTH = 0.125;   // ・ｽ・ｽ・ｽC・ｽ・ｽ・ｽ・ｽ
//const double FIELD_WIDTH         = 14.0;    // ・ｽt・ｽB・ｽ[・ｽ・ｽ・ｽh・ｽ・ｽ
//const double FIELD_HEIGHT        = 22.0;    // ・ｽt・ｽB・ｽ[・ｽ・ｽ・ｽh・ｽ・ｽ・ｽ・ｽ
//const double GOAL_WIDTH          = 2.4;    // ・ｽS・ｽ[・ｽ・ｽ・ｽ・ｽ
//const double GOAL_HEIGHT         = 1.0;    // ・ｽS・ｽ[・ｽ・ｽ・ｽ・ｽ・ｽ・ｽ
//const double GOAL_AREA_WIDTH     = 3.90;    // ・ｽS・ｽ[・ｽ・ｽ・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ
//const double GOAL_AREA_HEIGHT    = 0.75;    // ・ｽS・ｽ[・ｽ・ｽ・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ・ｽ・ｽ
//const double PENALTY_AREA_WIDTH  = 6.90;    // ・ｽy・ｽi・ｽ・ｽ・ｽe・ｽB・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ
//const double PENALTY_AREA_HEIGHT = 2.25;    // ・ｽy・ｽi・ｽ・ｽ・ｽe・ｽB・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ・ｽ・ｽ
//const double CENTER_RADIUS       = 2.00;    // ・ｽZ・ｽ・ｽ・ｽ^・ｽ[・ｽT・ｽ[・ｽN・ｽ・ｽ・ｽ・ｽ・ｽa
//const double CORNER_RADIUS       = 0.75;    // ・ｽR・ｽ[・ｽi・ｽ[・ｽ・ｽ・ｽa

////World Cup AC
//const double LINE_WIDTH = 0.125;   // ・ｽ・ｽ・ｽC・ｽ・ｽ・ｽ・ｽ
//const double FIELD_WIDTH = 11.0;    // ・ｽt・ｽB・ｽ[・ｽ・ｽ・ｽh・ｽ・ｽ
//const double FIELD_HEIGHT = 14.0;    // ・ｽt・ｽB・ｽ[・ｽ・ｽ・ｽh・ｽ・ｽ・ｽ・ｽ
//const double GOAL_WIDTH = 2.4;    // ・ｽS・ｽ[・ｽ・ｽ・ｽ・ｽ
//const double GOAL_HEIGHT = 1.0;    // ・ｽS・ｽ[・ｽ・ｽ・ｽ・ｽ・ｽ・ｽ
//const double GOAL_AREA_WIDTH = 4.00;    // ・ｽS・ｽ[・ｽ・ｽ・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ
//const double GOAL_AREA_HEIGHT = 0.70;    // ・ｽS・ｽ[・ｽ・ｽ・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ・ｽ・ｽ
//const double PENALTY_AREA_WIDTH = 4.00;    // ・ｽy・ｽi・ｽ・ｽ・ｽe・ｽB・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ
//const double PENALTY_AREA_HEIGHT = 0.70;    // ・ｽy・ｽi・ｽ・ｽ・ｽe・ｽB・ｽG・ｽ・ｽ・ｽA・ｽ・ｽ・ｽ・ｽ
//const double CENTER_RADIUS = 0.00;    // ・ｽZ・ｽ・ｽ・ｽ^・ｽ[・ｽT・ｽ[・ｽN・ｽ・ｽ・ｽ・ｽ・ｽa
//const double CORNER_RADIUS = 0.00;    // ・ｽR・ｽ[・ｽi・ｽ[・ｽ・ｽ・ｽa

////Field robofes 2019
//const double LINE_WIDTH = 0.128;   // ライン幅
//const double FIELD_WIDTH         = 6.0;    // フィールド幅
//const double FIELD_HEIGHT        = 8.0;    // フィールド高さ
//const double GOAL_WIDTH		 	 =  1.60;    // ゴール幅
//const double GOAL_HEIGHT		 = 1.00;    // ゴール高さ
//const double GOAL_AREA_WIDTH     = 3.00;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT    = 0.50;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH  = 4.00;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 1.50;    // ペナルティエリア高さ
//const double CENTER_RADIUS       = 1.00;    // センターサークル半径
//const double CORNER_RADIUS       = 0.50;    // コーナー半径

//Field RoboCup Japan 2024 (fieldmap_japan2024.bmp)
//const double LINE_WIDTH = 0.125;   // ライン幅
//const double FIELD_WIDTH         = 6.0;    // フィールド幅
//const double FIELD_HEIGHT        = 8.0;    // フィールド高さ
//const double GOAL_WIDTH		 	 =  2.0;    // ゴール幅
//const double GOAL_HEIGHT		 = 0.5;    // ゴール高さ
//const double GOAL_AREA_WIDTH     = 3.00;    // ゴールエリア幅
//const double GOAL_AREA_HEIGHT    = 0.50;    // ゴールエリア高さ
//const double PENALTY_AREA_WIDTH  = 4.00;    // ペナルティエリア幅
//const double PENALTY_AREA_HEIGHT = 1.50;    // ペナルティエリア高さ
//const double CENTER_RADIUS       = 1.00;    // センターサークル半径
//const double CORNER_RADIUS       = 0.50;    // コーナー半径

//Field KoGeiDai (fieldmap_japan2024.bmp)
const double LINE_WIDTH			 = 0.130;   // ライン幅
const double FIELD_WIDTH         = 6.2;    // フィールド幅
const double FIELD_HEIGHT        = 8.0;    // フィールド高さ
const double GOAL_WIDTH		 	 = 2.0;    // ゴール幅
const double GOAL_HEIGHT		 = 1.0;    // ゴール高さ
const double GOAL_AREA_WIDTH     = 3.00;    // ゴールエリア幅
const double GOAL_AREA_HEIGHT    = 0.50;    // ゴールエリア高さ
const double PENALTY_AREA_WIDTH  = 4.30;    // ペナルティエリア幅
const double PENALTY_AREA_HEIGHT = 1.50;    // ペナルティエリア高さ
const double CENTER_RADIUS       = 1.00;    // センターサークル半径
const double CORNER_RADIUS       = 0.50;    // コーナー半径

#endif