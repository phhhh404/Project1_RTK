#pragma once



#include "const.h"
#include"struct.h"
#include "sockets.h"


int TimeCom(FILE* FObs_base, FILE* FObs_rover, rawdata *rawdata, double dt);
int TimeSyn_ip(SOCKET* NetGps1, SOCKET* NetGps2, rawdata* rawdata, double dt);