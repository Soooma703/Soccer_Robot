#ifndef __HEADER_HAVEBALL__
#define __HEADER_HAVEBALL__

#include "../clientBase/ClientBase.h"

class HaveBall : public ClientBase
{
public:
	HaveBall(Config::Manager *pConfig);
	~HaveBall();

	int initialize();
	int getDistance();
	void finalize();
};

#endif
