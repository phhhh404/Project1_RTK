#include"single_diff.h"

#include <algorithm>   
//rover.POS==rover.pos,rover.Obs.PosRes==rover_best_pos

double DistanceCompute(POSRES* station, SATPVT* satpvt)
{
	double k0 = (station->Pos[0] - satpvt->SatPos[0])*(station->Pos[0] - satpvt->SatPos[0]);
	
	double k1 = (station->Pos[1] - satpvt->SatPos[1])*(station->Pos[1] - satpvt->SatPos[1]);
	double k2 = (station->Pos[2] - satpvt->SatPos[2])*(station->Pos[2] - satpvt->SatPos[2]);

	double k = sqrt(k0 + k1 + k2);
	
	return k;
}

bool computeSD(rawdata*raw, SDEPOCHOBS*allsd)
{
	DetectOutlier(&raw->rover.epoData);
	DetectOutlier(&raw->base.epoData);
	if (!SPP(&raw->rover.epoData, raw->rover.gps, raw->rover.bds, &raw->rover.pos)) return false;
	if (!SPP(&raw->base.epoData, raw->base.gps, raw->base.bds, &raw->base.pos)) return false;
	for (int i = 0; i < raw->rover.epoData.SatNum; i++)
	{
		if (!raw->rover.epoData.SatPVT[i].Valid)continue;


		bool find = false; int k = 0;
		for (; k < raw->base.epoData.SatNum; k++)
		{

			if (raw->base.epoData.SatObs[k].Prn == raw->rover.epoData.SatObs[i].Prn
				&& raw->base.epoData.SatObs[k].System == raw->rover.epoData.SatObs[i].System)
			{
				allsd->SdSatObs[allsd->SatNum].nBas = k;
				find = true; break;
			}
		}
		if (!find)continue;
		if (!raw->base.epoData.SatPVT[k].Valid)continue;

		allsd->SdSatObs[allsd->SatNum].nRov = i;
		allsd->SdSatObs[allsd->SatNum].Prn = raw->rover.epoData.SatObs[i].Prn;
		allsd->SdSatObs[allsd->SatNum].System = raw->rover.epoData.SatObs[i].System;
		allsd->SdSatObs[allsd->SatNum].dL[0] = raw->rover.epoData.SatObs[i].L[0] - raw->base.epoData.SatObs[k].L[0] - (raw->rover.epoData.SatPVT[i].SatClkOft - raw->base.epoData.SatPVT[k].SatClkOft);
		allsd->SdSatObs[allsd->SatNum].dL[1] = raw->rover.epoData.SatObs[i].L[1] - raw->base.epoData.SatObs[k].L[1] - (raw->rover.epoData.SatPVT[i].SatClkOft - raw->base.epoData.SatPVT[k].SatClkOft);
		allsd->SdSatObs[allsd->SatNum].dP[0] = raw->rover.epoData.SatObs[i].P[0] - raw->base.epoData.SatObs[k].P[0] - (raw->rover.epoData.SatPVT[i].SatClkOft - raw->base.epoData.SatPVT[k].SatClkOft);
		allsd->SdSatObs[allsd->SatNum].dP[1] = raw->rover.epoData.SatObs[i].P[1] - raw->base.epoData.SatObs[k].P[1] - (raw->rover.epoData.SatPVT[i].SatClkOft - raw->base.epoData.SatPVT[k].SatClkOft);
		
		allsd->SdSatObs[allsd->SatNum].Prn = raw->rover.epoData.SatObs[i].Prn;
		allsd->SdSatObs[allsd->SatNum].System = raw->rover.epoData.SatObs[i].System;
		allsd->SdCObs[allsd->SatNum].MW = raw->rover.epoData.ComObs[i].MW - raw->base.epoData.ComObs[k].MW;
		allsd->SdCObs[allsd->SatNum].GF = raw->rover.epoData.ComObs[i].GF - raw->base.epoData.ComObs[k].GF;
		allsd->SdCObs[allsd->SatNum].PIF = raw->rover.epoData.ComObs[i].PIF - raw->base.epoData.ComObs[k].PIF;

		allsd->SatNum++;
	}
	allsd->Time = raw->rover.epoData.Time;
	return true;
}

void DetectSD(SDEPOCHOBS*allsd)
{
	MWGF SDComObs[MAXCHANNUM]; // 存储当前历元组合观测值，初始化为0
	double f1 = 0.0, f2 = 0.0;        // 信号频率参数
	//遍历所有卫星观测数据
	for (int i = 0; i < allsd->SatNum; i++)
	{
		SDComObs[i].Prn = allsd->SdSatObs[i].Prn; SDComObs[i].Sys = allsd->SdSatObs[i].System;
		//1.检查观测值有效性（跳过无效值）
		/*if (fabs(allsdaobs->SDSatObs[i].dP[0]) < 1e-5 || fabs(allsdaobs->SDSatObs[i].dP[1]) < 1e-5 || fabs(allsdaobs->SDSatObs[i].dL[0]) < 1e-5 || fabs(allsdaobs->SDSatObs[i].dL[1]) < 1e-5)
		{
			allsdaobs->SDSatObs[i].Valid = false; continue;
		}*/
		//2.检查组合观测值有效性（与历史值不能偏差太大）
		   //2.1 根据卫星系统设置信号频率
		if (SDComObs[i].Sys == GPS) { f1 = FG1_GPS; f2 = FG2_GPS; }
		else if (SDComObs[i].Sys == BDS) { f1 = FG1_BDS; f2 = FG3_BDS; }
		//2.2 计算组合观测值
		SDComObs[i].n = 1;
		SDComObs[i].MW = (allsd->SdSatObs[i].dL[0] * f1 - allsd->SdSatObs[i].dL[1] * f2) / (f1 - f2) - (allsd->SdSatObs[i].dP[0] * f1 + allsd->SdSatObs[i].dP[1] * f2) / (f1 + f2);
		SDComObs[i].GF = allsd->SdSatObs[i].dL[0] - allsd->SdSatObs[i].dL[1];
		SDComObs[i].PIF = (f1 * f1 * allsd->SdSatObs[i].dP[0] - f2 * f2 * allsd->SdSatObs[i].dP[1]) / (f1 * f1 - f2 * f2);
		//2.3与历史组合观测值比较
		if (allsd->SdCObs[i].n >= 1)
		{
			for (int j = 0; j < MAXCHANNUM; j++)
			{
				if (SDComObs[i].Prn == allsd->SdCObs[j].Prn && SDComObs[i].Sys == allsd->SdCObs[j].Sys)
				{
					double dmw = fabs(SDComObs[i].MW - allsd->SdCObs[j].MW); double dgf = fabs(SDComObs[i].GF - allsd->SdCObs[j].GF);
					// 差异在阈值内，计算即将更新的组合观测值
					if (dmw < 3.0 && dgf < 0.05)
					{
						SDComObs[i].n += allsd->SdCObs[j].n;
						SDComObs[i].MW = (SDComObs[i].MW + allsd->SdCObs[j].MW * (SDComObs[i].n - 1)) / SDComObs[i].n;
						SDComObs[i].PIF = (f1 * f1 * allsd->SdSatObs[i].dP[0] - f2 * f2 * allsd->SdSatObs[i].dP[1]) / (f1 * f1 - f2 * f2);

					}
					else { allsd->SdSatObs[i].Valid = false; }  // 差异超出阈值，标记为异常
					break;
				}
			}

		}
	}
	//2.4更新所有组合观测值
	for (int i = 0; i < MAXCHANNUM; i++) {
		allsd->SdCObs[i] = SDComObs[i];
		if (allsd->SdCObs[i].n > SDComObs[i].n)
		{
			allsd->SdCObs[i].n = SDComObs[i].n;
		}
	}
}


//
//bool SelectforDD(rawdata* rawdata, SDEPOCHOBS*allsd, DDEPOCHOBS* alldd)



bool SelectforDD(rawdata* rawdata, SDEPOCHOBS* allsd, DDEPOCHOBS* alldd)
{
	computeSD(rawdata, allsd);
	DetectSD(allsd);

	double raw_GPSElev[MAXCHANNUM] = { -1 }, raw_GPScn0[MAXCHANNUM] = { -1 };
	double raw_BDSElev[MAXCHANNUM] = { -1 }, raw_BDScn0[MAXCHANNUM] = { -1 };
	int sorted_GPSElev[MAXCHANNUM] = { -1 }, sorted_GPScn0[MAXCHANNUM] = { -1 };
	int sorted_BDSElev[MAXCHANNUM] = { -1 }, sorted_BDScn0[MAXCHANNUM] = { -1 };
	int rank_GPSPRN[MAXCHANNUM] = { -1 }, rank_BDSPRN[MAXCHANNUM] = { -1 };
	int GPSnum = 0, BDSnum = 0;

	alldd->GPSNum = alldd->BDSNum = 0;

	// ---------------- Step 1. 收集有效卫星 ----------------
	for (int i = 0; i < allsd->SatNum; i++)
	{
		if (!allsd->SdSatObs[i].Valid) continue;
		int m = allsd->SdSatObs[i].nRov;
		int n = allsd->SdSatObs[i].nBas;
		if (!rawdata->rover.epoData.SatPVT[m].Valid || !rawdata->base.epoData.SatPVT[n].Valid) continue;

		double elev_sum = (rawdata->rover.epoData.SatPVT[m].Elevation + rawdata->base.epoData.SatPVT[n].Elevation) * 180 / PI;
		double cn0_sum = rawdata->rover.epoData.SatObs[m].cn0[0] + rawdata->rover.epoData.SatObs[m].cn0[1] +
			rawdata->base.epoData.SatObs[n].cn0[0] + rawdata->base.epoData.SatObs[n].cn0[1];

		if (rawdata->rover.epoData.SatObs[m].System == GPS)
		{
			sorted_GPSElev[GPSnum] = sorted_GPScn0[GPSnum] = allsd->SdSatObs[i].Prn;
			raw_GPSElev[GPSnum] = elev_sum;
			raw_GPScn0[GPSnum] = cn0_sum;
			alldd->GPSDDObs[alldd->GPSNum].Prn = allsd->SdSatObs[i].Prn;
			alldd->GPSDDObs[alldd->GPSNum].SD_Index = i;
			alldd->GPSNum++;
			GPSnum++;
		}
		else if (rawdata->rover.epoData.SatObs[m].System == BDS)
		{
			sorted_BDSElev[BDSnum] = sorted_BDScn0[BDSnum] = allsd->SdSatObs[i].Prn;
			raw_BDSElev[BDSnum] = elev_sum;
			raw_BDScn0[BDSnum] = cn0_sum;
			alldd->BDSDDObs[alldd->BDSNum].Prn = allsd->SdSatObs[i].Prn;
			alldd->BDSDDObs[alldd->BDSNum].SD_Index = i;
			alldd->BDSNum++;
			BDSnum++;
		}
	}

	// ---------------- Step 2~5. 选取 GPS 与 BDS 基准星（排序+综合排名） ----------------
	auto rankSelect = [](double* elev, double* cn0, int* sorted_elev, int* sorted_cn0,
		int* rank, int num) -> int
	{
		if (num <= 0) return -1;
		for (int i = 0; i < num - 1; i++)
		{
			for (int j = 0; j < num - i - 1; j++)
			{
				if (elev[j + 1] > elev[j]) { std::swap(elev[j], elev[j + 1]); std::swap(sorted_elev[j], sorted_elev[j + 1]); }
				if (cn0[j + 1] > cn0[j]) { std::swap(cn0[j], cn0[j + 1]); std::swap(sorted_cn0[j], sorted_cn0[j + 1]); }
			}
		}
		for (int i = 0; i < num; i++)
			for (int j = 0; j < num; j++)
				if (sorted_cn0[j] == sorted_elev[i]) { rank[i] = i + j; break; }

		int minIdx = 0, minVal = rank[0];
		for (int i = 1; i < num; i++)
			if (rank[i] < minVal) { minVal = rank[i]; minIdx = i; }
		return sorted_elev[minIdx];
	};

	alldd->GPS_Prn = rankSelect(raw_GPSElev, raw_GPScn0, sorted_GPSElev, sorted_GPScn0, rank_GPSPRN, GPSnum);
	alldd->BDS_Prn = rankSelect(raw_BDSElev, raw_BDScn0, sorted_BDSElev, sorted_BDScn0, rank_BDSPRN, BDSnum);

	// ---------------- Step 6. 查找对应 SD 索引 ----------------
	alldd->GPS_SD_Index = -1;
	alldd->BDS_SD_Index = -1;
	for (int i = 0; i < allsd->SatNum; i++)
	{
		if (allsd->SdSatObs[i].System == GPS && allsd->SdSatObs[i].Prn == alldd->GPS_Prn)
			alldd->GPS_SD_Index = i;
		if (allsd->SdSatObs[i].System == BDS && allsd->SdSatObs[i].Prn == alldd->BDS_Prn)
			alldd->BDS_SD_Index = i;
	}

	if (alldd->GPS_SD_Index == -1 && alldd->BDS_SD_Index == -1)
		return false;

	// ----------------  Step 7. 生成双差观测值（改进版，跳过基准星本身） ----------------
	int validGPSNum = 0, validBDSNum = 0;

	// ---- GPS ----
	for (int i = 0; i < alldd->GPSNum; i++)
	{
		int k0 = alldd->GPS_SD_Index;
		int k1 = alldd->GPSDDObs[i].SD_Index;
		if (k0 == k1) continue; // 跳过基准星自身

		alldd->GPSDDObs[validGPSNum] = alldd->GPSDDObs[i]; // 压缩保存
		alldd->GPSDDObs[validGPSNum].ddP[0] = allsd->SdSatObs[k1].dP[0] - allsd->SdSatObs[k0].dP[0];
		alldd->GPSDDObs[validGPSNum].ddP[1] = allsd->SdSatObs[k1].dP[1] - allsd->SdSatObs[k0].dP[1];
		alldd->GPSDDObs[validGPSNum].ddL[0] = allsd->SdSatObs[k1].dL[0] - allsd->SdSatObs[k0].dL[0];
		alldd->GPSDDObs[validGPSNum].ddL[1] = allsd->SdSatObs[k1].dL[1] - allsd->SdSatObs[k0].dL[1];
		validGPSNum++;
	}
	alldd->GPSNum = validGPSNum;  //  修正有效双差卫星数

	// ---- BDS ----
	for (int i = 0; i < alldd->BDSNum; i++)
	{
		int k0 = alldd->BDS_SD_Index;
		int k1 = alldd->BDSDDObs[i].SD_Index;
		if (k0 == k1) continue;

		alldd->BDSDDObs[validBDSNum] = alldd->BDSDDObs[i];
		alldd->BDSDDObs[validBDSNum].ddP[0] = allsd->SdSatObs[k1].dP[0] - allsd->SdSatObs[k0].dP[0];
		alldd->BDSDDObs[validBDSNum].ddP[1] = allsd->SdSatObs[k1].dP[1] - allsd->SdSatObs[k0].dP[1];
		alldd->BDSDDObs[validBDSNum].ddL[0] = allsd->SdSatObs[k1].dL[0] - allsd->SdSatObs[k0].dL[0];
		alldd->BDSDDObs[validBDSNum].ddL[1] = allsd->SdSatObs[k1].dL[1] - allsd->SdSatObs[k0].dL[1];
		validBDSNum++;
	}
	alldd->BDSNum = validBDSNum;

	std::cout << "双差选取完毕（GPS有效 " << validGPSNum << " 颗, BDS有效 " << validBDSNum << " 颗）" << endl;
	return true;
}



	


// 安全矩阵求逆函数（防卡死）已报废
M safeInverse(const M& A)
{
	int n = A.rows;
	M I(n, n);
	for (int i = 0; i < n; i++) I.data[i][i] = 1.0;

	M AA = A;
	for (int i = 0; i < n; i++) {
		if (fabs(AA.data[i][i]) < 1e-10)
			AA.data[i][i] += 1e-8;
	}

	for (int i = 0; i < n; i++) {
		double pivot = AA.data[i][i];
		if (fabs(pivot) < 1e-12) return I; // 奇异矩阵返回单位阵
		for (int j = 0; j < n; j++) {
			AA.data[i][j] /= pivot;
			I.data[i][j] /= pivot;
		}
		for (int k = 0; k < n; k++) {
			if (k == i) continue;
			double factor = AA.data[k][i];
			for (int j = 0; j < n; j++) {
				AA.data[k][j] -= factor * AA.data[i][j];
				I.data[k][j] -= factor * I.data[i][j];
			}
		}
	} 
	return I;
}





bool RTK_LSQ(rawdata* raw, M* rtkresult, std::vector<double>& Ambi, M& Qnn,
	std::vector<std::string>& AmbPrnInfo)
{
	using std::cout; using std::endl;
	cout << "\n[RTK_LSQ] ===== 启动（P1/P2 + 单位修正版 + 下标越界修复） =====" << endl;

	// ---------- 1) 预处理 ----------
	DetectOutlier(&raw->rover.epoData);
	DetectOutlier(&raw->base.epoData);
	bool spp_ok1, spp_ok2;

	spp_ok1 = SPP(&raw->rover.epoData, raw->rover.gps, raw->rover.bds, &raw->rover.ComPos);
	cout << "SPP流动站状态: " << (spp_ok1 ? "成功" : "失败") << endl;
	spp_ok2 = SPP(&raw->base.epoData, raw->base.gps, raw->base.bds, &raw->base.ComPos);
	cout << "SPP基站状态: " << (spp_ok2 ? "成功" : "失败") << endl;
	if (!spp_ok1 || !spp_ok2) {
		cout << "[错误] SPP解算失败，退出RTK" << endl;
		return false;
	}

	SDEPOCHOBS allsdaobs{};
	DDEPOCHOBS allddobs{};
	if (!SelectforDD(raw, &allsdaobs, &allddobs)) {
		cout << "[错误] 双差卫星选择失败" << endl;
		return false;
	}

	int GPSNum = allddobs.GPSNum;   // 已排除基准星
	int BDSNum = allddobs.BDSNum;
	int satnum = GPSNum + BDSNum;
	if (satnum <= 0) {
		cout << "[RTK_LSQ] 无有效双差卫星，退出" << endl;
		return false;
	}

	// ---------- 清空并初始化PRN信息数组 ----------
	AmbPrnInfo.clear();
	AmbPrnInfo.reserve(satnum * 2);  // 每颗卫星2个频率

	// ---------- 维度与权阵定义 ----------
	int nObs = satnum * 4;           // 每颗卫星4观测量（P1,P2,L1,L2）
	int nParam = 3 + satnum * 2;     // 3位置参数 + 每颗卫星2个模糊度
	M W(nObs, 1), B(nObs, nParam), P(nObs, nObs);

	// 观测权重系数（可根据需求调整）
	double GPS_P_Coe = 1.0 / (0.3 * 0.3);   // 伪距权重
	double GPS_L_Coe = 1.0 / (0.01 * 0.01); // 载波相位权重
	double BDS_P_Coe = 1.0 / (0.3 * 0.3);
	double BDS_L_Coe = 1.0 / (0.01 * 0.01);

	std::vector<double> N_float(satnum * 2, 0.0); // 浮点模糊度初始化

	// 迭代控制参数
	const int MAX_ITER = 30;
	int iter = 0;
	double dx_norm = 0.0, sig2 = 1.0;

	// ---------- 迭代求解 ----------
	while (iter < MAX_ITER)
	{
		// 清空矩阵
		for (int i = 0; i < B.rows; ++i) std::fill(B.data[i].begin(), B.data[i].end(), 0.0);
		for (int i = 0; i < W.rows; ++i) W.data[i][0] = 0.0;
		for (int i = 0; i < P.rows; ++i) std::fill(P.data[i].begin(), P.data[i].end(), 0.0);

		int row = 0;

		// ---------- GPS 双差部分 ----------
		for (int i = 0; i < GPSNum; ++i)
		{
			int globalIdx = i; // GPS卫星的全局索引（从0开始）
			int sdIdx = allddobs.GPSDDObs[i].SD_Index;
			int ref = allddobs.GPS_SD_Index;

			// 获取卫星PRN和系统信息
			short prn = allsdaobs.SdSatObs[sdIdx].Prn;
			GNSSsys sys = allsdaobs.SdSatObs[sdIdx].System;

			double f1 = FG1_GPS, f2 = FG2_GPS;
			double ddP1 = allddobs.GPSDDObs[i].ddP[0];
			double ddP2 = allddobs.GPSDDObs[i].ddP[1];
			double ddL1 = allddobs.GPSDDObs[i].ddL[0];
			double ddL2 = allddobs.GPSDDObs[i].ddL[1];

			// 定位到单差中的基站/流动站索引
			int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
			int rov_ref = allsdaobs.SdSatObs[ref].nRov;
			int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
			int bas_ref = allsdaobs.SdSatObs[ref].nBas;

			// 几何距离计算
			double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
			double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
			double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
			double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
			double geom = (dP0_k - dP0_refer);

			// 位置导数计算
			double lx = (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_k].SatPos[0]) / P0r_k
				- (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_ref].SatPos[0]) / P0r_ref;
			double ly = (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_k].SatPos[1]) / P0r_k
				- (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_ref].SatPos[1]) / P0r_ref;
			double lz = (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_k].SatPos[2]) / P0r_k
				- (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_ref].SatPos[2]) / P0r_ref;

			// 波长计算
			double lambda1 = C_Light / f1;  // L1波长
			double lambda2 = C_Light / f2;  // L2波长

			// 模糊度索引校验（防止越界）
			if (globalIdx * 2 + 0 >= N_float.size() || globalIdx * 2 + 1 >= N_float.size()) {
				cout << "[错误] GPS模糊度索引越界: globalIdx=" << globalIdx
					<< ", N_float大小=" << N_float.size() << endl;
				return false;
			}
			double N1 = N_float[globalIdx * 2 + 0];   // L1当前模糊度
			double N2 = N_float[globalIdx * 2 + 1]; // L2当前模糊度

			// 构建W矩阵
			W.data[row + 0][0] = ddP1 - geom;       // 伪距P1残差
			W.data[row + 1][0] = ddP2 - geom;       // 伪距P2残差
			W.data[row + 2][0] = ddL1 - geom - lambda1 * N1; // 相位L1残差（含模糊度项）
			W.data[row + 3][0] = ddL2 - geom - lambda2 * N2; // 相位L2残差（含模糊度项）

			// 填充设计矩阵B（位置导数）
			for (int q = 0; q < 3; ++q) {
				double v = (q == 0) ? lx : (q == 1) ? ly : lz;
				B.data[row + 0][q] = v;
				B.data[row + 1][q] = v;
				B.data[row + 2][q] = v;
				B.data[row + 3][q] = v;
			}

			// 填充设计矩阵B（模糊度项）
			int ambBase = 3 + globalIdx * 2;
			if (ambBase + 1 < nParam) {
				B.data[row + 2][ambBase] = C_Light / f1;  // L1模糊度系数（波长）
				B.data[row + 3][ambBase + 1] = C_Light / f2; // L2模糊度系数（波长）

				// 记录PRN信息（仅首次迭代）
				if (iter == 0) {
					std::string sys_str = (sys == GPS) ? "G" : "C";
					AmbPrnInfo.push_back(sys_str + std::to_string(prn) + "_L1");
					AmbPrnInfo.push_back(sys_str + std::to_string(prn) + "_L2");
				}
			}

			// 填充权重矩阵P
			P.data[row + 0][row + 0] = GPS_P_Coe;
			P.data[row + 1][row + 1] = GPS_P_Coe;
			P.data[row + 2][row + 2] = GPS_L_Coe;
			P.data[row + 3][row + 3] = GPS_L_Coe;

			row += 4;
		}

		// ---------- BDS 双差部分 ----------
		for (int i = 0; i < BDSNum; ++i)
		{
			int globalIdx = GPSNum + i; // BDS卫星的全局索引（GPSNum之后）
			int sdIdx = allddobs.BDSDDObs[i].SD_Index;
			int ref = allddobs.BDS_SD_Index;

			// 获取卫星PRN和系统信息
			short prn = allsdaobs.SdSatObs[sdIdx].Prn;
			GNSSsys sys = allsdaobs.SdSatObs[sdIdx].System;

			double f1 = FG1_BDS, f2 = FG3_BDS;
			double ddP1 = allddobs.BDSDDObs[i].ddP[0];
			double ddP2 = allddobs.BDSDDObs[i].ddP[1];
			double ddL1 = allddobs.BDSDDObs[i].ddL[0];
			double ddL2 = allddobs.BDSDDObs[i].ddL[1];

			int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
			int rov_ref = allsdaobs.SdSatObs[ref].nRov;
			int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
			int bas_ref = allsdaobs.SdSatObs[ref].nBas;

			// 几何距离计算
			double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
			double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
			double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
			double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
			double geom = (dP0_k - dP0_refer);

			// 位置导数计算
			double lx = (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_k].SatPos[0]) / P0r_k
				- (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_ref].SatPos[0]) / P0r_ref;
			double ly = (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_k].SatPos[1]) / P0r_k
				- (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_ref].SatPos[1]) / P0r_ref;
			double lz = (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_k].SatPos[2]) / P0r_k
				- (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_ref].SatPos[2]) / P0r_ref;

			// 波长计算
			double lambda1 = C_Light / f1;  // B1I波长
			double lambda2 = C_Light / f2;  // B3I波长

			// 模糊度索引校验（防止越界）
			if (globalIdx * 2 + 0 >= N_float.size() || globalIdx * 2 + 1 >= N_float.size()) {
				cout << "[错误] BDS模糊度索引越界: globalIdx=" << globalIdx
					<< ", N_float大小=" << N_float.size() << endl;
				return false;
			}
			double N1 = N_float[globalIdx * 2 + 0];   // B1I当前模糊度
			double N2 = N_float[globalIdx * 2 + 1]; // B3I当前模糊度

			// 构建W矩阵
			W.data[row + 0][0] = ddP1 - geom;       // 伪距P1残差
			W.data[row + 1][0] = ddP2 - geom;       // 伪距P2残差
			W.data[row + 2][0] = ddL1 - geom - lambda1 * N1; // 相位B1I残差（含模糊度项）
			W.data[row + 3][0] = ddL2 - geom - lambda2 * N2; // 相位B3I残差（含模糊度项）

			// 填充设计矩阵B（位置导数）
			for (int q = 0; q < 3; ++q) {
				double v = (q == 0) ? lx : (q == 1) ? ly : lz;
				B.data[row + 0][q] = v;
				B.data[row + 1][q] = v;
				B.data[row + 2][q] = v;
				B.data[row + 3][q] = v;
			}

			// 填充设计矩阵B（模糊度项）
			int ambBase = 3 + globalIdx * 2;
			if (ambBase + 1 < nParam) {
				B.data[row + 2][ambBase] = C_Light / f1;  // B1I模糊度系数（波长）
				B.data[row + 3][ambBase + 1] = C_Light / f2; // B3I模糊度系数（波长）

				// 记录PRN信息（仅首次迭代）
				if (iter == 0) {
					std::string sys_str = (sys == GPS) ? "G" : "C";
					AmbPrnInfo.push_back(sys_str + std::to_string(prn) + "_L1");
					AmbPrnInfo.push_back(sys_str + std::to_string(prn) + "_L2");
				}
			}

			// 填充权重矩阵P
			P.data[row + 0][row + 0] = BDS_P_Coe;
			P.data[row + 1][row + 1] = BDS_P_Coe;
			P.data[row + 2][row + 2] = BDS_L_Coe;
			P.data[row + 3][row + 3] = BDS_L_Coe;

			row += 4;
		}

		// ---------- 最小二乘求解 ----------
		M BT = B.transpose();
		M N = BT * P * B;
		M U = BT * P * W;
		if (!N.isInvertible()) {
			cout << "[错误] 法矩阵N无法求逆" << endl;
			return false;
		}
		M N_inv = N.inverse();
		M X = N_inv * U;

		// 计算位置修正量的范数（判断收敛）
		dx_norm = sqrt(X.data[0][0] * X.data[0][0] + X.data[1][0] * X.data[1][0] + X.data[2][0] * X.data[2][0]);

		// 更新位置与浮点模糊度
		for (int i = 0; i < 3; ++i) raw->rover.ComPos.Pos[i] += X.data[i][0];
		for (int k = 0; k < satnum * 2; ++k) {
			N_float[k] += X.data[3 + k][0];
		}

		// 收敛判断
		if (dx_norm < 1e-4) {
			cout << "[RTK_LSQ] 迭代收敛，dx_norm=" << dx_norm << endl;
			break;
		}
		iter++;
		if (iter >= MAX_ITER) {
			cout << "[警告] 迭代达到最大值(" << MAX_ITER << ")，强制退出" << endl;
		}
	}

	// ---------- 结果统计与精度评定 ----------
	M BT = B.transpose();
	if (!(BT * P * B).isInvertible()) {
		cout << "[错误] 精度评定矩阵无法求逆" << endl;
		return false;
	}
	M Qbb = (BT * P * B).inverse();
	M X_final = Qbb * (BT * P * W);
	M V = W - B * X_final;

	int dof = nObs - nParam;
	if (dof < 1) dof = 1; // 自由度至少为1
	double wres = (V.transpose() * P * V).data[0][0];
	sig2 = (wres / dof > 0) ? wres / dof : 1.0;

	// 提取模糊度协方差子矩阵
	Qnn = Qbb;
	for (int i = 0; i < Qnn.rows; ++i) {
		for (int j = 0; j < Qnn.cols; ++j) {
			Qnn.data[i][j] *= sig2;
		}
	}

	// 计算PDOP和位置精度
	double PDOP_geom = sqrt(fabs(Qnn.data[0][0] + Qnn.data[1][1] + Qnn.data[2][2]));
	double SigmaPos = sqrt(sig2) * PDOP_geom;

	// 输出残差最大值（质量控制）
	double maxRes = 0.0;
	for (int i = 0; i < V.rows; ++i) {
		maxRes = std::max(maxRes, fabs(V.data[i][0]));
	}
	cout << "[RTK_LSQ] 残差最大值: " << maxRes << "m，位置精度: " << SigmaPos << "m" << endl;

	// 输出最终模糊度与位置
	Ambi.resize(satnum * 2);
	for (int i = 0; i < satnum * 2; ++i) {
		Ambi[i] = N_float[i];
	}
	cout << "[OK] RTK 解算完成，最终位置: "
		<< "X=" << raw->rover.ComPos.Pos[0]
		<< " Y=" << raw->rover.ComPos.Pos[1]
		<< " Z=" << raw->rover.ComPos.Pos[2] << endl;
	cout << "dx= " << raw->rover.ComPos.Pos[0] - raw->base.pos.Pos[0] << "  dy:  " << raw->rover.ComPos.Pos[1] - raw->base.pos.Pos[1] << "  dz:  " << raw->rover.ComPos.Pos[2] - raw->base.pos.Pos[2] << endl;
	return true;
}

bool RTK_Fixed_Position(const int nAmb, rawdata* raw, const std::vector<double> Ambi, const std::vector<double> FN, const M& Qnn, const M& Qba, M& result_fixed)
{
	M QnnIN = Qnn.inverse();
	vector<double> _a;
	_a.resize(nAmb);
	M floatx(3,1);
	for (int i = 0; i < 3; i++)
	{
		floatx.data[i][0] = raw->rover.ComPos.Pos[i] - raw->base.pos.Pos[i];
	}

	for (int i = 0; i < nAmb; i++)
	{
		_a[i] = Ambi[i] - FN[i];
	}
	M M_a(nAmb, 1);
	for (int q = 0; q < nAmb; q++) {
		M_a.data[q][0] = _a[q];
	}
	for (int t = 0; t < 3; t++) {
		result_fixed.data[t][0] = (floatx - Qba * QnnIN*M_a).data[t][0];
	}
	return true;
	
}

//报废
bool RTK_Fixed_Position1(rawdata* raw, const std::vector<double>& AmbiFixed, const M& Qnn, M& result_fixed)
{
	using std::cout; using std::endl;
	cout << "\n[RTK_Fixed_Position] ===== 启动（固定模糊度+仅估位置） =====" << endl;

	// 基本预处理
	DetectOutlier(&raw->rover.epoData);
	DetectOutlier(&raw->base.epoData);
	bool spp_ok1 = SPP(&raw->rover.epoData, raw->rover.gps, raw->rover.bds, &raw->rover.ComPos);
	bool spp_ok2 = SPP(&raw->base.epoData, raw->base.gps, raw->base.bds, &raw->base.ComPos);
	if (!spp_ok1 || !spp_ok2) { cout << "[ERR] SPP解算失败" << endl; return false; }

	SDEPOCHOBS allsdaobs{};
	DDEPOCHOBS allddobs{};
	if (!SelectforDD(raw, &allsdaobs, &allddobs)) { cout << "[ERR] 双差卫星选择失败" << endl; return false; }

	int GPSNum = allddobs.GPSNum;
	int BDSNum = allddobs.BDSNum;
	int satnum = GPSNum + BDSNum;
	if (satnum <= 0) { cout << "[ERR] 无有效双差卫星" << endl; return false; }

	

	// --- 快速检查 Ambi 是否接近整数 ---
	bool amb_all_integer = true;
	for (size_t k = 0; k < AmbiFixed.size(); ++k) {
		double frac = fabs(AmbiFixed[k] - round(AmbiFixed[k]));
		if (frac > 1e-6) { amb_all_integer = false; break; }
	}
	if (!amb_all_integer) {
		cout << "[WARN] AmbiFixed 中发现非整数值（LAMBDA输出或单位可能有问题）。建议检查 LAMBDA 输出与传参。" << endl;
	}

	// 波长
	const double lambdaGPS1 = C_Light / FG1_GPS;
	const double lambdaGPS2 = C_Light / FG2_GPS;
	const double lambdaBDS1 = C_Light / FG1_BDS;
	const double lambdaBDS2 = C_Light / FG3_BDS;

	// 观测数与未知数
	int nObs = satnum * 4;
	int nParam = 3;
	M W(nObs, 1), B(nObs, nParam), P(nObs, nObs);

	double GPS_P_Coe = 1.0 / (0.3 * 0.3);   // pseudorange sigma=0.3 m
	double GPS_L_Coe = 1.0 / (0.01 * 0.01); // carrier phase sigma=0.01 m (tune if needed)
	double BDS_P_Coe = 1.0 / (0.3 * 0.3);
	double BDS_L_Coe = 1.0 / (0.01 * 0.01);

	const int MAX_ITER = 30;
	int iter = 0;
	double dx_norm = 0.0;

	// --- 自动检测 ddL 单位（cycle 或 meter）: 通过样本阈值判断 ---
	bool ddL_in_cycles = false;
	{
		double sample = 0.0;
		if (GPSNum > 0) sample = fabs(allddobs.GPSDDObs[0].ddL[0]);
		else if (BDSNum > 0) sample = fabs(allddobs.BDSDDObs[0].ddL[0]);
		// 如果数值非常大（>1000），通常是 cycle 单位
		ddL_in_cycles = (sample > 1000.0);
		cout << "[INFO] ddL sample = " << sample << " -> interpreted as "
			<< (ddL_in_cycles ? "cycles" : "meters") << endl;
	}

	// 若 ddL 是 cycles 则要乘以对应波长转为米
	auto convert_ddL_to_m = [&](double ddL, double lambda)->double {
		return ddL_in_cycles ? ddL * lambda : ddL;
	};

	// 主迭代（并内含诊断与符号自动修正尝试）
	bool use_flipped_sign = false; // 如果尝试发现翻转符号更好会设置为 true

	while (iter < MAX_ITER) {
		// 清零矩阵
		for (int i = 0; i < B.rows; ++i) std::fill(B.data[i].begin(), B.data[i].end(), 0.0);
		for (int i = 0; i < W.rows; ++i) W.data[i][0] = 0.0;
		for (int i = 0; i < P.rows; ++i) std::fill(P.data[i].begin(), P.data[i].end(), 0.0);

		int row = 0;
		// GPS 部分
		for (int i = 0; i < GPSNum; ++i) {
			int sdIdx = allddobs.GPSDDObs[i].SD_Index;
			int ref = allddobs.GPS_SD_Index;

			double f1 = FG1_GPS, f2 = FG2_GPS;
			double ddP1 = allddobs.GPSDDObs[i].ddP[0];
			double ddP2 = allddobs.GPSDDObs[i].ddP[1];
			double ddL1_raw = allddobs.GPSDDObs[i].ddL[0];
			double ddL2_raw = allddobs.GPSDDObs[i].ddL[1];

			int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
			int rov_ref = allsdaobs.SdSatObs[ref].nRov;
			int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
			int bas_ref = allsdaobs.SdSatObs[ref].nBas;

			double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
			double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
			double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
			double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
			double geom = (dP0_k - dP0_refer);

			double lx = (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_k].SatPos[0]) / P0r_k
				- (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_ref].SatPos[0]) / P0r_ref;
			double ly = (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_k].SatPos[1]) / P0r_k
				- (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_ref].SatPos[1]) / P0r_ref;
			double lz = (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_k].SatPos[2]) / P0r_k
				- (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_ref].SatPos[2]) / P0r_ref;

			double ddL1 = convert_ddL_to_m(ddL1_raw, lambdaGPS1);
			double ddL2 = convert_ddL_to_m(ddL2_raw, lambdaGPS2);

			// 默认约定（obs in meters）: residual = ddL_m - geom - Ambi*lambda
			double amb_m1 = AmbiFixed[2 * i] * lambdaGPS1;
			double amb_m2 = AmbiFixed[2 * i + 1] * lambdaGPS2;

			if (!use_flipped_sign) {
				W.data[row + 0][0] = ddP1 - geom;
				W.data[row + 1][0] = ddP2 - geom;
				W.data[row + 2][0] = ddL1 - geom - amb_m1;
				W.data[row + 3][0] = ddL2 - geom - amb_m2;
			}
			else {
				// 如果使用了翻转约定
				W.data[row + 0][0] = ddP1 - geom;
				W.data[row + 1][0] = ddP2 - geom;
				W.data[row + 2][0] = ddL1 - geom + amb_m1;
				W.data[row + 3][0] = ddL2 - geom + amb_m2;
			}

			for (int q = 0; q < 3; ++q) {
				double v = (q == 0) ? lx : (q == 1) ? ly : lz;
				B.data[row + 0][q] = v;
				B.data[row + 1][q] = v;
				B.data[row + 2][q] = v;
				B.data[row + 3][q] = v;
			}

			P.data[row + 0][row + 0] = GPS_P_Coe;
			P.data[row + 1][row + 1] = GPS_P_Coe;
			P.data[row + 2][row + 2] = GPS_L_Coe;
			P.data[row + 3][row + 3] = GPS_L_Coe;

			row += 4;
		}

		// BDS 部分（注意全局索引）
		for (int i = 0; i < BDSNum; ++i) {
			int i0 = GPSNum + i;
			int sdIdx = allddobs.BDSDDObs[i].SD_Index;
			int ref = allddobs.BDS_SD_Index;

			double f1 = FG1_BDS, f2 = FG3_BDS;
			double ddP1 = allddobs.BDSDDObs[i].ddP[0];
			double ddP2 = allddobs.BDSDDObs[i].ddP[1];
			double ddL1_raw = allddobs.BDSDDObs[i].ddL[0];
			double ddL2_raw = allddobs.BDSDDObs[i].ddL[1];

			int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
			int rov_ref = allsdaobs.SdSatObs[ref].nRov;
			int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
			int bas_ref = allsdaobs.SdSatObs[ref].nBas;

			double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
			double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
			double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
			double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
			double geom = (dP0_k - dP0_refer);

			double lx = (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_k].SatPos[0]) / P0r_k
				- (raw->rover.ComPos.Pos[0] - raw->rover.epoData.SatPVT[rov_ref].SatPos[0]) / P0r_ref;
			double ly = (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_k].SatPos[1]) / P0r_k
				- (raw->rover.ComPos.Pos[1] - raw->rover.epoData.SatPVT[rov_ref].SatPos[1]) / P0r_ref;
			double lz = (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_k].SatPos[2]) / P0r_k
				- (raw->rover.ComPos.Pos[2] - raw->rover.epoData.SatPVT[rov_ref].SatPos[2]) / P0r_ref;

			double ddL1 = convert_ddL_to_m(ddL1_raw, lambdaBDS1);
			double ddL2 = convert_ddL_to_m(ddL2_raw, lambdaBDS2);

			double amb_m1 = AmbiFixed[2 * i0] * lambdaBDS1;
			double amb_m2 = AmbiFixed[2 * i0 + 1] * lambdaBDS2;

			if (!use_flipped_sign) {
				W.data[row + 0][0] = ddP1 - geom;
				W.data[row + 1][0] = ddP2 - geom;
				W.data[row + 2][0] = ddL1 - geom - amb_m1;
				W.data[row + 3][0] = ddL2 - geom - amb_m2;
			}
			else {
				W.data[row + 0][0] = ddP1 - geom;
				W.data[row + 1][0] = ddP2 - geom;
				W.data[row + 2][0] = ddL1 - geom + amb_m1;
				W.data[row + 3][0] = ddL2 - geom + amb_m2;
			}

			for (int q = 0; q < 3; ++q) {
				double v = (q == 0) ? lx : (q == 1) ? ly : lz;
				B.data[row + 0][q] = v;
				B.data[row + 1][q] = v;
				B.data[row + 2][q] = v;
				B.data[row + 3][q] = v;
			}

			P.data[row + 0][row + 0] = BDS_P_Coe;
			P.data[row + 1][row + 1] = BDS_P_Coe;
			P.data[row + 2][row + 2] = BDS_L_Coe;
			P.data[row + 3][row + 3] = BDS_L_Coe;

			row += 4;
		}

		// 解法
		M BT = B.transpose();
		M N = BT * P * B;
		M U = BT * P * W;
		M N_inv = N.inverse();
		M X = N_inv * U;

		// 更新并计算残差
		dx_norm = sqrt(X.data[0][0] * X.data[0][0] + X.data[1][0] * X.data[1][0] + X.data[2][0] * X.data[2][0]);
		for (int i = 0; i < 3; ++i) raw->rover.ComPos.Pos[i] += X.data[i][0];

		// post-fit residuals RMS（用绝对值平均的RMS）
		M V = B * X - W;
		double sum2 = 0.0;
		for (int i = 0; i < nObs; ++i) { double r = V.data[i][0]; sum2 += r * r; }
		double rms = sqrt(sum2 / nObs);

		cout << "[ITER " << iter << "] dx_norm=" << dx_norm << "  post-fit RMS=" << rms << " m"
			<< "  (use_flipped_sign=" << (use_flipped_sign ? "Y" : "N") << ")\n";

		// 如果残差太大（例如 > 0.2 m），尝试翻转 Ambi 符号看是否能显著减小残差（若已翻转则不重复）
		if (rms > 0.2 && !use_flipped_sign) {
			// 尝试翻转符号并测试 RMS（不改变当前位置）
			// build W' with flipped sign quickly and compute residual RMS' without iterating
			double sum2f = 0.0;
			int rowf = 0;
			for (int i = 0; i < GPSNum; ++i) {
				int sdIdx = allddobs.GPSDDObs[i].SD_Index;
				int ref = allddobs.GPS_SD_Index;
				int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
				int rov_ref = allsdaobs.SdSatObs[ref].nRov;
				int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
				int bas_ref = allsdaobs.SdSatObs[ref].nBas;
				double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
				double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
				double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
				double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
				double geom = (dP0_k - dP0_refer);

				double ddL1 = convert_ddL_to_m(allddobs.GPSDDObs[i].ddL[0], lambdaGPS1);
				double ddL2 = convert_ddL_to_m(allddobs.GPSDDObs[i].ddL[1], lambdaGPS2);
				double amb_m1 = AmbiFixed[2 * i] * lambdaGPS1;
				double amb_m2 = AmbiFixed[2 * i + 1] * lambdaGPS2;

				double r1 = ddL1 - geom + amb_m1;
				double r2 = ddL2 - geom + amb_m2;
				sum2f += r1 * r1 + r2 * r2;
				rowf += 2;
			}
			for (int i = 0; i < BDSNum; ++i) {
				int i0 = GPSNum + i;
				int sdIdx = allddobs.BDSDDObs[i].SD_Index;
				int ref = allddobs.BDS_SD_Index;
				int rov_k = allsdaobs.SdSatObs[sdIdx].nRov;
				int rov_ref = allsdaobs.SdSatObs[ref].nRov;
				int bas_k = allsdaobs.SdSatObs[sdIdx].nBas;
				int bas_ref = allsdaobs.SdSatObs[ref].nBas;
				double P0r_ref = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_ref]);
				double P0r_k = DistanceCompute(&raw->rover.ComPos, &raw->rover.epoData.SatPVT[rov_k]);
				double dP0_refer = P0r_ref - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_ref]);
				double dP0_k = P0r_k - DistanceCompute(&raw->base.pos, &raw->base.epoData.SatPVT[bas_k]);
				double geom = (dP0_k - dP0_refer);

				double ddL1 = convert_ddL_to_m(allddobs.BDSDDObs[i].ddL[0], lambdaBDS1);
				double ddL2 = convert_ddL_to_m(allddobs.BDSDDObs[i].ddL[1], lambdaBDS2);
				double amb_m1 = AmbiFixed[2 * i0] * lambdaBDS1;
				double amb_m2 = AmbiFixed[2 * i0 + 1] * lambdaBDS2;

				double r1 = ddL1 - geom + amb_m1;
				double r2 = ddL2 - geom + amb_m2;
				sum2f += r1 * r1 + r2 * r2;
				rowf += 2;
			}
			double rms_flipped = (rowf > 0) ? sqrt(sum2f / (rowf)) : 1e9;
			cout << "[DIAG] try flipped-sign RMS = " << rms_flipped << " m (original " << rms << " m)\n";
			// 如果翻转后残差显著更小，则采用翻转约定（并重试迭代）
			if (rms_flipped + 1e-6 < rms) {
				cout << "[INFO] 采用翻转 Ambi 符号约定 (因为 RMS 下降)\n";
				use_flipped_sign = true;
				// 立即重新开始迭代（不计当前 iter），以用新的 sign 重构 W
				iter = 0;
				continue;
			}
			else {
				cout << "[INFO] 翻转符号未改善残差，继续使用当前约定\n";
			}
		}

		// 提前收敛
		if (dx_norm < 1e-4) break;
		iter++;
	} // end while
	/*cout << "\n[RESIDUAL_ANALYSIS] 固定解观测值残差详细分析:" << endl;
	cout << "==================================================" << endl;*/

	// 使用最后一次迭代的设计矩阵和观测向量计算最终残差
	M BT = B.transpose();
	M N = BT * P * B;
	M U = BT * P * W;
	M Ninv = N.inverse();
	M X_final = Ninv * U;
	M V_final = B * X_final - W;

	//int row = 0;
	//double max_residual = 0.0;
	//int large_residual_count = 0;

	//// GPS卫星残差分析
	//for (int i = 0; i < GPSNum; ++i) {
	//	int sdIdx = allddobs.GPSDDObs[i].SD_Index;
	//	short prn = allsdaobs.SdSatObs[sdIdx].Prn;

	//	double res_p1 = V_final.data[row + 0][0];
	//	double res_p2 = V_final.data[row + 1][0];
	//	double res_l1 = V_final.data[row + 2][0];
	//	double res_l2 = V_final.data[row + 3][0];

	//	// 更新最大残差
	//	max_residual = std::max(max_residual, fabs(res_p1));
	//	max_residual = std::max(max_residual, fabs(res_p2));
	//	max_residual = std::max(max_residual, fabs(res_l1));
	//	max_residual = std::max(max_residual, fabs(res_l2));

	//	// 统计大残差数量
	//	if (fabs(res_l1) > 0.1 || fabs(res_l2) > 0.1) large_residual_count++;

	//	cout << "G" << prn << ":" << endl;
	//	cout << "  P1残差: " << res_p1 << " m";
	//	if (fabs(res_p1) > 1.0) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  P2残差: " << res_p2 << " m";
	//	if (fabs(res_p2) > 1.0) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  L1残差: " << res_l1 << " m";
	//	if (fabs(res_l1) > 0.1) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  L2残差: " << res_l2 << " m";
	//	if (fabs(res_l2) > 0.1) cout << " ***过大***";
	//	cout << endl;

	//	// 检查载波相位残差的一致性
	//	if (fabs(res_l1 - res_l2) > 0.05) {
	//		cout << "  [WARN] L1/L2残差不一致，差值: " << fabs(res_l1 - res_l2) << " m" << endl;
	//	}

	//	row += 4;
	//}

	//// BDS卫星残差分析
	//for (int i = 0; i < BDSNum; ++i) {
	//	int sdIdx = allddobs.BDSDDObs[i].SD_Index;
	//	short prn = allsdaobs.SdSatObs[sdIdx].Prn;

	//	double res_p1 = V_final.data[row + 0][0];
	//	double res_p2 = V_final.data[row + 1][0];
	//	double res_l1 = V_final.data[row + 2][0];
	//	double res_l2 = V_final.data[row + 3][0];

	//	max_residual = std::max(max_residual, fabs(res_p1));
	//	max_residual = std::max(max_residual, fabs(res_p2));
	//	max_residual = std::max(max_residual, fabs(res_l1));
	//	max_residual = std::max(max_residual, fabs(res_l2));

	//	if (fabs(res_l1) > 0.1 || fabs(res_l2) > 0.1) large_residual_count++;

	//	cout << "C" << prn << ":" << endl;
	//	cout << "  P1残差: " << res_p1 << " m";
	//	if (fabs(res_p1) > 1.0) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  P2残差: " << res_p2 << " m";
	//	if (fabs(res_p2) > 1.0) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  L1残差: " << res_l1 << " m";
	//	if (fabs(res_l1) > 0.1) cout << " ***过大***";
	//	cout << endl;

	//	cout << "  L2残差: " << res_l2 << " m";
	//	if (fabs(res_l2) > 0.1) cout << " ***过大***";
	//	cout << endl;

	//	if (fabs(res_l1 - res_l2) > 0.05) {
	//		cout << "  [WARN] L1/L2残差不一致，差值: " << fabs(res_l1 - res_l2) << " m" << endl;
	//	}

	//	row += 4;
	//}

	//// 残差统计总结
	//cout << "==================================================" << endl;
	//cout << "残差统计分析:" << endl;
	//cout << "  最大残差: " << max_residual << " m" << endl;
	//cout << "  大残差卫星数(L>0.1m): " << large_residual_count << "/" << satnum << endl;
	//cout << "  总RMS: " << sqrt((V_final.transpose() * P * V_final).data[0][0] / nObs) << " m" << endl;

	//// 根据残差情况给出建议
	//if (max_residual > 1.0) {
	//	cout << "  [ALERT] 存在过大残差(>1.0m)，固定解可能不可靠" << endl;
	//}
	//if (large_residual_count > satnum / 3) {
	//	cout << "  [ALERT] 超过1/3卫星载波相位残差过大，可能存在系统性问题" << endl;
	//}
	//if (max_residual < 0.1 && large_residual_count == 0) {
	//	cout << "  [GOOD] 残差在正常范围内，固定解质量良好" << endl;
	//}
	//cout << "==================================================" << endl;

	//// ========== 新增：模糊度固定质量分析 ==========
	//cout << "\n[AMBIGUITY_QUALITY] 模糊度固定质量分析:" << endl;
	//cout << "==================================================" << endl;

	//row = 0;
	//for (int i = 0; i < GPSNum + BDSNum; ++i) {
	//	int sys_index = (i < GPSNum) ? i : GPSNum + (i - GPSNum);
	//	string sys_str = (i < GPSNum) ? "G" : "C";
	//	short prn = (i < GPSNum) ?
	//		allsdaobs.SdSatObs[allddobs.GPSDDObs[i].SD_Index].Prn :
	//		allsdaobs.SdSatObs[allddobs.BDSDDObs[i - GPSNum].SD_Index].Prn;

	//	double amb_l1 = AmbiFixed[2 * sys_index];
	//	double amb_l2 = AmbiFixed[2 * sys_index + 1];
	//	double res_l1 = V_final.data[row + 2][0];
	//	double res_l2 = V_final.data[row + 3][0];

	//	cout << sys_str << prn << ":" << endl;
	//	cout << "  L1模糊度: " << amb_l1 << ", 残差: " << res_l1 << " m";
	//	if (fabs(res_l1) > 0.1) cout << " ***可能固定错误***";
	//	cout << endl;

	//	cout << "  L2模糊度: " << amb_l2 << ", 残差: " << res_l2 << " m";
	//	if (fabs(res_l2) > 0.1) cout << " ***可能固定错误***";
	//	cout << endl;

	//	// 检查宽巷模糊度
	//	double wl_amb = amb_l1 - amb_l2;
	//	cout << "  宽巷模糊度: " << wl_amb;
	//	if (fabs(wl_amb - round(wl_amb)) > 0.1) {
	//		cout << " ***非整数，可能有问题***";
	//	}
	//	cout << endl;

	//	row += 4;
	//}
	//cout << "==================================================" << endl;

	// 输出固定位置
	result_fixed = M(3, 1);
	result_fixed.data[0][0] = raw->rover.ComPos.Pos[0];
	result_fixed.data[1][0] = raw->rover.ComPos.Pos[1];
	result_fixed.data[2][0] = raw->rover.ComPos.Pos[2];
	// 输出固定位置
	result_fixed = M(3, 1);
	result_fixed.data[0][0] = raw->rover.ComPos.Pos[0];
	result_fixed.data[1][0] = raw->rover.ComPos.Pos[1];
	result_fixed.data[2][0] = raw->rover.ComPos.Pos[2];

	// 计算位置协方差 N_inv（根据最后一次 B,P）
	{
		M BT = B.transpose();
		M N = BT * P * B;
		M Ninv = N.inverse();
		cout << "[INFO] 位置协方差(diag): "
			<< Ninv.data[0][0] << ", " << Ninv.data[1][1] << ", " << Ninv.data[2][2] << "\n";
		cout << "[INFO] 位置标准差(m): "
			<< sqrt(std::max(0.0, Ninv.data[0][0])) << ", "
			<< sqrt(std::max(0.0, Ninv.data[1][1])) << ", "
			<< sqrt(std::max(0.0, Ninv.data[2][2])) << "\n";
	}

	cout << "[OK] 固定解位置解算结束: "
		<< " X=" << result_fixed.data[0][0]
		<< " Y=" << result_fixed.data[1][0]
		<< " Z=" << result_fixed.data[2][0] << endl;
	cout << "[INFO] 迭代次数: " << iter << ", 收敛精度: " << dx_norm << endl;

	// 最后检查post-fit残差尺度（如仍然很大，提示用户进一步检查映射）
	{
		// 计算一次最终的 post-fit RMS
		M BT = B.transpose();
		M N = BT * P * B;
		M U = BT * P * W;
		M Ninv = N.inverse();
		M X = Ninv * U;
		M V = B * X - W;
		/*double sum2 = 0.0;
		for (int i = 0; i < nObs; ++i) { double r = V.data[i][0]; sum2 += r * r; }
		double final_rms = sqrt(sum2 / nObs);
		if (final_rms > 0.5) {
			cout << "[WARN] 最终 post-fit RMS 较大: " << final_rms
				<< " m. 可能仍存在 Ambi 映射错误或 LAMBDA 输入顺序不一致。\n"
				<< "建议：打印 LAMBDA 输入顺序与 AmbiFixed 的卫星对应关系，确认二者一致。\n";
		}*/
	}

	return true;
}
