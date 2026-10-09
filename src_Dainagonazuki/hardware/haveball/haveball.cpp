#include "HaveBall.h"

HaveBall::HaveBall(Config::Manager *pConfig) : ClientBase(pConfig)
{
	// 初期値
	ip = "172.16.44.100";
	port = 12349;	//各センサーサーバに対するポート番号を設定

	// Configからロード
	ip = pConfig->find_or_init("HAVEBALL_ETHERNET", "IP", ip, "");
	port = pConfig->find_or_init("HAVEBALL_ETHERNET", "PORT", port, "");

	setup();		//winsock初期化
}

HaveBall::~HaveBall()
{
}

int HaveBall::initialize()
{
	printf("Init. Have Ball Sensor ...");
	printf("  %s:%d ", ip.c_str(), port);

	//サーバへ接続処理
	if (!Connect())	return 0;

	// 完了
	printf("OK!\n");
	return 1;
}

int HaveBall::getDistance()
{
	static int last_distance = 100;

	char send[1] = { 'a' };
	Send(send, 1);

	int distance = 0;
	int ret = Recv((char*)&distance, 4);

	if (ret == 0)
		last_distance = distance;
	else
		distance = last_distance;

	return distance;
}

void HaveBall::finalize()
{
	printf("Have Ball Sensor ...");

	//ログアウトコマンドを送信
	Send("e", 1);

	// 閉じる
	Logout();

	printf("Closed.\n");
	return;
}
