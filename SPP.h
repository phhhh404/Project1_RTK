#pragma once
#include"const.h"
#include"struct.h"

bool CalculateSatelliteInfo(int prn, GNSSsys sys, const GPSTIME* t_rec, double PIF, GPSEPHREC* GPSEph, GPSEPHREC* BDSEph, SATPVT* SatPVT);
bool SPP(EPOCHOBSDATA* Epoch, GPSEPHREC* GPSEph, GPSEPHREC* BDSEph, POSRES* Res);
bool SPV(EPOCHOBSDATA* Epoch, GPSEPHREC* GPSEph, GPSEPHREC* BDSEph, POSRES* Res);

