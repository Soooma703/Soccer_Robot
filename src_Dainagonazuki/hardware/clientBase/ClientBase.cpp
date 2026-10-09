#include "ClientBase.h"
#include <musashi.h>

ClientBase::ClientBase(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	//printf("[%s] Create Instance\n", FILE);
}


ClientBase::~ClientBase()
{
}


int ClientBase::setup()
{
	int error;

	/* WinSockの初期化 */
	error = WSAStartup(MAKEWORD(2, 0), &wsaData);

	if (error != 0) {
		switch (error) {
		case WSASYSNOTREADY:
			printf("WSASYSNOTREADY\n");
			break;
		case WSAVERNOTSUPPORTED:
			printf("WSAVERNOTSUPPORTED\n");
			break;
		case WSAEINPROGRESS:
			printf("WSAEINPROGRESS\n");
			break;
		case WSAEPROCLIM:
			printf("WSAEPROCLIM\n");
			break;
		case WSAEFAULT:
			printf("WSAEFAULT\n");
			break;
		}
	}

	return error;
}

bool ClientBase::Connect()
{
	memset(&serverAddr, 0, sizeof(serverAddr));
	serverAddr.sin_family = AF_INET;						//アドレスファミリの指定
	serverAddr.sin_addr.S_un.S_addr = inet_addr(ip.c_str());		//サーバのIPアドレス指定
	serverAddr.sin_port = htons(port);						//サーバのポート番号指定

	serverSocket = socket(AF_INET, SOCK_STREAM, 0);

	if (serverSocket == INVALID_SOCKET) {
		printf("[%s/%d] Make Socket Failure : ", ip.c_str(), port);
		printf("Error Code[%d]\n", WSAGetLastError());
		return false;
	}


	if (connect(serverSocket, (sockaddr *)&serverAddr, sizeof(serverAddr)) == SOCKET_ERROR) {
		printf("[%s/%d] Can not Find Server : ", ip.c_str(), port);
		printf("Error Code[%d]\n", WSAGetLastError());
		return false;
	}

	/*** 同期・非同期設定 ***/
	//val = 0 で同期(ブロッキングモード)
	//val = 1 で非同期(ノンブロッキングモード)
	u_long val = 1;
	ioctlsocket(serverSocket, FIONBIO, &val);

	return true;
}


void ClientBase::Logout()
{
	closesocket(serverSocket);
	return;
}

// --------------------------------------------------------------------------
// ServerBase::Send(char strSend[], int size)
// クライアントへの送信処理
// 引数 
//		char strSend[]		: 送信文字列
//		int size			: 送信文字数
// 戻り値 bool
//		送信完了		: true
//		送信失敗		: false
// --------------------------------------------------------------------------
bool ClientBase::Send(char strSend[], int size)
{
	//送信
	if (send(serverSocket, strSend, size, 0) == SOCKET_ERROR) {
		return false;
	}
	return true;
}


// --------------------------------------------------------------------------
// ServerBase::Recv(char recv[], int recv_num)
// クライアントからの受信待機関数
// 引数 
//		char recv    : 受信バッファ
//		int recv_num : 受信バッファ容量
// 戻り値 RECV_STATUS
//		受信完了		: RECV_STATE::SUCCESSED
//		未受信			: RECV_STATE::STILL
//		切断 or エラー  : RECV_STATE::ERROR
// --------------------------------------------------------------------------
int ClientBase::Recv(char strRecv[], int size)
{
	//受信待機
	int ret = -1;
	double start = muGetTickCount();

	while (ret == -1) {

		//recv関数は非同期で受信状態をチェックしつづける
		// -1 : 未受信（なにも来ていない）
		// 0  : クライアントが切断した

		ret = ::recv(serverSocket, strRecv, size, 0);
		//printf_s("ret = %d \n", ret);	//デバグ用
		//printf("%s", strRecv);

		if (ret == -1 && muGetTickCount() - start > 5.0 ) {
			return -2; // タイムアウト
		}

		if (ret == 0) {
			serverSocket = NULL;
			return -1;
		}

		//Sleep(0);	//ちょっと休憩させてあげないとCPU、メモリの使用率が、、、
	}

	return 0;	//受信成功 -> recv[]のメモリに書き込まれている
}
