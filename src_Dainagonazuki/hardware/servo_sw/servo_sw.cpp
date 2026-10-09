#include "servo_sw.h"

Servo_sw::Servo_sw(Config::Manager *pConfig) : ClientBase(pConfig)
{
	// 初期値
	ip = "172.16.44.100";
	port = 12347;	//各センサーサーバに対するポート番号を設定

	// Configからロード
	ip = pConfig->find_or_init("SERVO_SW_ETHERNET", "IP", ip, "");
	port = pConfig->find_or_init("SERVO_SW_ETHERNET", "PORT", port, "");

	setup();		//winsock初期化
}

Servo_sw::~Servo_sw()
{

}

int Servo_sw::initialize()
{
	printf("Init. Servo Switch...");
	printf("  %s:%d ", ip.c_str(), port);

	//サーバへ接続処理
	if (!Connect())	return 0;

	// 完了
	printf("OK!\n");
	return 1;
}

int Servo_sw::getState()
{
	static int last_sw_state = 0;

	char send[1] = { 'a' };
	Send(send, 1);

	int sw_state = 0;
	int ret = Recv((char*)&sw_state, 4);
	if (ret == 0)
		last_sw_state = sw_state;
	else
		sw_state = last_sw_state;

	if (sw_state == 1)
		return 1;
	else
		return 0;
}

void Servo_sw::finalize()
{
	printf("Servo Switch...");

	//ログアウトコード送信
	Send("e", 1);

	// 閉じる
	Logout();

	printf("Closed.\n");
	return;
}