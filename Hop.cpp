#include"Hop.h"
#include"const.h"
#include<cmath>

double Hopfield(const double H, const double Elev)
{
	double RH, RH0, H0, p, p0, T, T0, e, hw, hd, Kw, Kd, delta_Trop;
	if (H < 0 || H>3e4)return 0;
	H0 = 0, T0 = 15 + 273.16, p0 = 1013.25, RH0 = 0.5, hw = 11000;
	RH = RH0 * exp(-0.0006396 * (H - H0));
	p = p0 * pow(1 - 0.0000226 * (H - H0), 5.225);
	T = T0 - 0.0065 * (H - H0);
	e = RH * exp(-37.2465 + 0.213166 * T - 0.000256908 * T * T);
	hd = 40136 + 148.72 * (T0 - 273.16);
	Kw = 155.2E-7 * 4810 * e * (hw - H) / (T * T);
	Kd = 155.2E-7 * p * (hd - H) / T0;
	delta_Trop = Kd / sin(sqrt(Elev * Elev + 6.25) * PI / 180.0) + Kw / sin(sqrt(Elev * Elev + 6.25) * PI / 180.0);
	return delta_Trop;
}