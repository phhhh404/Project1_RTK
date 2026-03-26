#include"Error.h"
#include"const.h"
#include<cmath>




void DetectOutlier(EPOCHOBSDATA* Obs)
{
	

	for (int i = 0; i < Obs->SatNum; i++)
		Obs->SatObs[i].Valid = true;
	MWGF CurComObs[MAXCHANNUM];
	double f1 = 0.0, f2 = 0.0;
	for (int i = 0; i < Obs->SatNum; i++)
	{
		CurComObs[i].Prn = Obs->SatObs[i].Prn;
		CurComObs[i].Sys = Obs->SatObs[i].System;
		if (fabs(Obs->SatObs[i].P[0]) < 1e-5 || fabs(Obs->SatObs[i].P[1]) < 1e-5 || fabs(Obs->SatObs[i].L[0]) < 1e-5 || fabs(Obs->SatObs[i].L[1]) < 1e-5)
		{
			Obs->SatObs[i].Valid = false;
			continue;
		}
		if (CurComObs[i].Sys == GPS) { f1 = FG1_GPS; f2 = FG2_GPS; }
		else if (CurComObs[i].Sys == BDS) { f1 = FG1_BDS; f2 = FG3_BDS; }
		CurComObs[i].MW = (Obs->SatObs[i].L[0] * f1 - Obs->SatObs[i].L[1] * f2) / (f1 - f2) - (Obs->SatObs[i].P[0] * f1 + Obs->SatObs[i].P[1] * f2) / (f1 + f2);
		CurComObs[i].GF = Obs->SatObs[i].L[0] - Obs->SatObs[i].L[1];
		CurComObs[i].PIF = (f1 * f1 * Obs->SatObs[i].P[0] - f2 * f2 * Obs->SatObs[i].P[1]) / (f1 * f1 - f2 * f2);
		CurComObs[i].n = 1;
		Obs->SatObs[i].Valid = true;
		for (int j = 0; j < MAXCHANNUM; j++)
		{
			if (CurComObs[i].Prn == Obs->ComObs[j].Prn && CurComObs[i].Sys == Obs->ComObs[j].Sys)
			{
				double dmw = fabs(CurComObs[i].MW - Obs->ComObs[j].MW);
				double dgf = fabs(CurComObs[i].GF - Obs->ComObs[j].GF);
				if (dmw < 3.0 && dgf < 0.05)
				{
					CurComObs[i].n += Obs->ComObs[j].n;
					CurComObs[i].MW = (CurComObs[i].MW + Obs->ComObs[j].MW*(CurComObs[i].n - 1)) / CurComObs[i].n;
					CurComObs[i].PIF = (f1 * f1 * Obs->SatObs[i].P[0] - f2 * f2 * Obs->SatObs[i].P[1]) / (f1 * f1 - f2 * f2);
					Obs->SatObs[i].Valid = true;
				}
				else Obs->SatObs[i].Valid = false;
				break;
			}
		}
	}
	for (int i = 0; i < MAXCHANNUM; i++)
	{
		Obs->ComObs[i] = CurComObs[i];
	}
}

