#pragma once

#include "config_manager.hpp"

// MusashiPlayerBaseクラス
class MusashiPlayerBase
{
public:
	// コンストラクタとデストラクタ
	MusashiPlayerBase(Config::Manager *pConfig);
	~MusashiPlayerBase();

public:
	Config::Manager *pConfig;
};
