#pragma once
#include<iostream>
#include<cmath>
#include"struct.h"
#include"SPP.h"
#include"Error.h"
#include <string>  // 确保包含string头文件
#include <sstream> // 备用方案
#include"M_new.h"

double DistanceCompute(POSRES* station, SATPVT* satpvt);
bool computeSD(rawdata*raw, SDEPOCHOBS*allsd);
void DetectSD(SDEPOCHOBS*allsd);
bool SelectforDD(rawdata* rawdata, SDEPOCHOBS* allsd, DDEPOCHOBS* alldd);
bool RTK_LSQ(rawdata* raw, M* rtkresult, std::vector<double>& Ambi, M& Qnn, std::vector<std::string>& AmbPrnInfo);
bool RTK_Fixed_Position1(rawdata* raw, const std::vector<double>& AmbiFixed, const M& Qnn, M& result_fixed);
bool RTK_Fixed_Position(const int nAmb, rawdata* raw, const std::vector<double> Ambi, const std::vector<double> FN, const M& Qnn, const M& Qab, M& result_fixed);
