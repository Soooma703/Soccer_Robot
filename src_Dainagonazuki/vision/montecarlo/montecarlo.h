#ifndef __HEADER_MONTECARLO__
#define __HEADER_MONTECARLO__

#include <musashi.h>
#include "opencv2/opencv.hpp"

// パーティクルの数
#define PARTICLE_NUM    (200)

// 尤度場マップ計算用
const double A_MAX = 0.14;
const double A_HIT = 0.85;
const double A_RAND = 0.01;

class MonteCarlo {
public:
	// コンストラクタとデストラクタ
	MonteCarlo();
	~MonteCarlo();

	// Particles構造体
	typedef struct Particles
	{
		double x;
		double y;
		double angle;
		double confidence;

	} Particles;

	// 外部からアクセスできるメンバ
	double estimate(double &x, double &y, double &angle);
	void motionmodelPF(double looptime, double velocity, double omega, double angle);
	void motionmodelodometry(double looptime, double odovelocity, double odoomega, double odoangle, double posx, double posy, double posangle);
	void motionmodelRPROP(double looptime, double &x, double &y, double &theta, double velocity, double omega, double angle);
	double normaldistribution(double sigma);
	void sampleassign(int i, double &x, double &y, double &angle);
	void assignconf(int i, double like);
	void lowVarianceSampler();
	void spread(double k, double compass);
	void reset(double compass);
	void noise(int num, double compass);
	void randomreset();
	void servoreset(int x1, int y1, double r1, int x2, int y2, double r2, int width);
	void resetpoint(int x, int y, double r, int width);
	void setParticles(int x, int y, double angle, double conf);
	double MinimizeErr(int num, double &elem, double &delta, double E, double Eplus);
	double RandRange(double range);

	// パーティクル表示
	void show(IplImage *image);

private:
	Particles particles[PARTICLE_NUM];
};

#endif