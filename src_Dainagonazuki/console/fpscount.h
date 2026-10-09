#ifndef __HEADER_FPSCOUNT__
#define __HEADER_FPSCOUNT__

#include <math.h>
#include "musashi.h"

class Fps {

public:
	int target_fps;	//設定したFPS
	float fps;             //fps

	Fps(int target_fps) {
		this->target_fps = target_fps;
		fps = 0.0;
	}

	void Update() {
		static double fps_start_time = muGetTickCount(); // 測定開始時刻
		static int count = 0; // カウンタ
		static double last = muGetTickCount();
		double now = muGetTickCount();
		double calc_time = now - last;
		double loop_time = 1000.0f / target_fps ;

		count++;

		if (now - fps_start_time > 1000.0f) {
			fps = count / (now - fps_start_time) * 1000.0f;
			count = 0;
			fps_start_time = now;
		}

		double factor = 0.5f; // Sleepはいい加減なので少し減らしておく
		int wait = (loop_time - calc_time) * factor;
		if (wait > 0) 
			Sleep(wait);

		// 時間を握りつぶす（GUIが遅くなる）
		// while (loop_time - (muGetTickCount() - last) > 0) {
		// 	Sleep(0); // 0は最少時間の待機
		// }

		last = muGetTickCount();
	}

};

#endif