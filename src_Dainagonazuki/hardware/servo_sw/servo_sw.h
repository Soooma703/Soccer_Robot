#ifndef __HEADER_SERVO_SW__
#define __HEADER_SERVO_SW__

#include <musashi.h>
#include "../clientBase/ClientBase.h"

class Servo_sw : public ClientBase
{
public:
	Servo_sw(Config::Manager *pConfig);	//コンストラクタ
	~Servo_sw();	//デストラクタ

	int initialize();
	int getState();
	void finalize();
};

#endif
