#pragma once

#include <stdio.h>
#include <string.h>
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock.h>
#include "../../musashi_player_base.hpp"

using namespace std;

class ClientBase : public MusashiPlayerBase{
protected:
	std::string ip;	//サーバIP
	int port;		//サーバPort
	
private:
	//Winsock用
	WSAData wsaData;

	/* Server ソケット関係 */
	SOCKET serverSocket;
	sockaddr_in serverAddr;

public:
	ClientBase(Config::Manager *pConfig);
	~ClientBase();


protected:
	int setup();		//winsock初期化処理
	
	bool Connect();								//サーバへ接続処理
	void Logout();								//サーバとの切断処理							

	bool Send(char strSend[], int size);		//送信処理
	int Recv(char strRecv[], int size);			//受信処理
};

