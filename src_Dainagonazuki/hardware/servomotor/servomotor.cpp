#include "servomotor.h"

ServoMotor::ServoMotor(Config::Manager *pConfig) : ClientBase(pConfig)
{
	// IP, ポート
	ip = "172.16.44.100";
	port = 12346;

	// Configからロード
	ip = pConfig->find_or_init("SERVOMOTOR_ETHERNET", "IP", ip, "");
	port = pConfig->find_or_init("SERVOMOTOR_ETHERNET", "PORT", port, "");

	setup();		//winsock初期化
}

ServoMotor::~ServoMotor()
{
}

int ServoMotor::initialize()
{
	//TCP/IPクライアント準備
	printf("Init. Variable kicker ...");
	printf("  %s:%d ", ip.c_str(), port);

	//サーバへ接続処理
	if (!Connect())	return 0;

	// 完了
	printf("OK!\n");
	return 1;
}

int ServoMotor::set(int height, int option)
{
	const int VARIABLEKICKER_WAIT_TIME = 300;
	static double variablekickerTime = muGetTickCount();
	int result = 0;

	if (muGetTickCount() - variablekickerTime < VARIABLEKICKER_WAIT_TIME) {
		result = KICKER_MOVING;
		return result;
	}

	if (height == KICKER_MAX_HIGH) {
		Send("6", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_MAX_HIGH;
	}
	else if (height == KICKER_VERY_HIGH) {
		Send("5", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_VERY_HIGH;
	}
	else if (height == KICKER_HIGH) {
		Send("4", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_HIGH;
	}
	else if (height == KICKER_MID) {
		Send("3", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_MID;
	}
	else if (height == KICKER_LOW) {
		Send("2", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_LOW;
	}
	else if (height == KICKER_VERY_LOW) {
		Send("1", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_VERY_LOW;
	}
	else if (height == KICKER_GROUNDER) {
		Send("g", 1);
		variablekickerTime = muGetTickCount();
		return KICKER_GROUNDER;
	}

	return 0;
}

void ServoMotor::finalize()
{
	printf("Variable kicker ...");

	Send("e", 1);

	// 閉じる
	Logout();

	printf("Closed.\n");
}
