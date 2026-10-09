#ifndef __HEADER_SERVOMOTOR__
#define __HEADER_SERVOMOTOR__

#include "../clientBase/ClientBase.h"
#include <musashi.h>

#define KICKER_VERY_LOW			(0x0001)
#define KICKER_LOW				(0x0002)
#define KICKER_MID				(0x0003)
#define KICKER_HIGH				(0x0004)
#define KICKER_VERY_HIGH		(0x0005)
#define KICKER_MAX_HIGH		    (0x0008)
#define KICKER_GROUNDER			(0x0006)
#define KICKER_MOVING			(0x0007)

class ServoMotor : public ClientBase
{
public:
	ServoMotor(Config::Manager *pConfig);	//コンストラクタ
	~ServoMotor();	//デストラクタ

	int initialize();
	int set(int height, int option = 0);   // キッカー高さセット
	void finalize();
};
#endif