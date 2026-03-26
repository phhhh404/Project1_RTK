#pragma once
#include"const.h"
#include<vector>

enum GNSSsys { GPS = 1, BDS };

union XYZ    //地心地固坐标系
{
	struct {
		double x;
		double y;
		double z;
	};
	double xyz[3];
};

union GEOCOOR    //大地坐标系
{
	struct {
		double longitude;   //经度
		double latitude;   //纬度
		double height;   //高程
	};
	double blh[3];
	GEOCOOR() : longitude(0.0), latitude(0.0), height(0.0) {}
};

union ENUCOOR    //测站地平坐标系
{
	struct {
		double east;   //东
		double north;   //北
		double up;   //天
	};
	double enu[3];
	ENUCOOR() : east(0.0), north(0.0), up(0.0) {}
};

struct COMMONTIME   //普通公历时间
{
	short Year;
	unsigned short Month;
	unsigned short Day;
	unsigned short Hour;
	unsigned short Minute;
	double Second;
	COMMONTIME() : Year(0), Month(0), Day(0), Hour(0), Minute(0), Second(0.0) {}
};

struct MJDTIME    //简化儒略日（MJD）从1858年11月17日子夜开始
{
	int Days;
	double FracDay;
	MJDTIME() : Days(0), FracDay(0.0) {}
};

struct GPSTIME   //GPS时间
{
	unsigned short Week;
	double SecOfWeek;
	GPSTIME() : Week(0), SecOfWeek(0.0) {}
};

struct SATOBSDATA    //卫星观测值数据结构体
{
	short Prn;
	GNSSsys System;
	double P[2], L[2], D[2];
	double cn0[2], LockTime[2];
	unsigned char half[2];
	bool Valid;
	SATOBSDATA()
	{
		Prn = 0;
		System = GPS;
		for (int i = 0; i < 2; i++)
		{
			P[i] = 0;
			L[i] = 0;
			D[i] = 0;
			cn0[i] = 0;
			LockTime[i] = 0;
			half[i] = 0;
		}
		Valid = false;
	}
};

struct SATPVT    //卫星位置速度时间数据结构体
{
	GNSSsys System;
	short Prn;

	double SatPos[3], SatVel[3];
	double SatClkOft, SatClkSft;
	double Elevation, Azimuth;
	double TropCorr;
	double Tgd1, Tgd2;
	bool Valid;
	SATPVT()
	{
		for (int i = 0; i < 3; i++)
		{
			SatPos[i] = 0;
			SatVel[i] = 0;
		}
		Elevation = PI / 2;
		Azimuth = 0;
		SatClkOft = SatClkSft = 0;
		Tgd1 = Tgd2 = TropCorr = 0;
		Valid = false;
	}
};

struct MWGF
{
	short Prn;
	GNSSsys Sys;
	double MW;
	double GF;
	double PIF;
	int n;
	MWGF()
	{
		Prn = 0;
		Sys = GPS;
		MW = 0;
		GF = 0;
		PIF = 0;
		n = 0;
	}
};

struct EPOCHOBSDATA    //观测值数据结构体
{
	GPSTIME Time;
	short SatNum;
	SATOBSDATA SatObs[MAXCHANNUM];
	MWGF ComObs[MAXCHANNUM];
	SATPVT SatPVT[MAXCHANNUM];
	
	EPOCHOBSDATA()
	{
		SatNum = 0;
	}
};

struct GPSEPHREC    //星历数据结构体
{
	short PRN;
	GNSSsys System;
	GPSTIME TOC, TOE;
	double ClkBias, ClkDrift, ClkDriftRate;
	double IODE, IODC;
	double SqrtA, M0, e, OMEGA, i0, omega;
	double Crs, Cuc, Cus, Cic, Cis, Crc;
	double DeltaN, OMEGADot, iDot;
	int SVHealth;
	double TGD1, TGD2;
	GPSEPHREC()
	{
		PRN = 0;
		IODC = IODE = 0;
		ClkBias = ClkDrift = ClkDriftRate = 0;
		SqrtA = M0 = e = OMEGA = i0 = omega = 0;
		Crs = Cuc = Cus = Cic = Cis = Crc = 0;
		DeltaN = OMEGADot = iDot = 0;
		SVHealth = 0;
		TGD1 = TGD2 = 0;
	}
};

struct POSRES	//定位结果数据结构体
{
	GPSTIME Time;
	double Pos[3], Vel[3];
	double PDOP, SigmaPos, SigmaVel;
	double BDS_clockBias, GPS_clockBias;
	int SatNum;
	POSRES()
	{

		for (int i = 0; i < 3; i++)
		{
			Pos[i] = 0.1;

			Vel[i] = 0;
		}
		PDOP = SigmaPos = SigmaVel = 0;
		BDS_clockBias = GPS_clockBias = 0;

		SatNum = 0;
	}
};



struct StationIO {
	FILE* fp = nullptr;              // 文件指针
	unsigned char Buff[MAXRAWLEN];   // 缓冲区
	int len = 0;                     // 缓冲区中有效字节数
	bool eof = false;                // 是否读到文件末尾
	EPOCHOBSDATA obs;                // 最近一次解出的一个历元观测数据
	bool has_obs = false;            // 是否已经有一个可用的历元缓存
};

//站数据
struct StationData {
	EPOCHOBSDATA epoData;
	GPSEPHREC gps[MAXGPSNUM], bds[MAXBDSNUM];
	POSRES pos;
	POSRES ComPos;
};
//流动站和基站数据汇总
struct rawdata {
	StationData base;
	StationData rover;
};

/*  每颗卫星的单差观测数据定义  */
struct SDSATOBS
{
	short    Prn;
	GNSSsys  System;
	short    Valid;
	double   dP[2], dL[2];   // m
	short    nBas, nRov;   // 存储单差观测值对应的基准和流动站的数值索引号

	SDSATOBS()
	{
		Prn = nBas = nRov = 0;
		System = GPS;
		dP[0] = dL[0] = dP[1] = dL[1] = 0.0;
		Valid = -1;
	}
};

/*  每个历元的单差观测数据定义  */
struct SDEPOCHOBS
{
	GPSTIME    Time;
	short      SatNum;
	SDSATOBS   SdSatObs[MAXCHANNUM];
	MWGF       SdCObs[MAXCHANNUM];

	SDEPOCHOBS()
	{
		SatNum = 0;
	}
};

/*  双差相关的数据定义  */
struct DDOBS
{
	//GNSSsys System;
	short Prn;
	int SD_Index;
	double ddP[2], ddL[2];
	DDOBS()
	{
		//System = GPS;
		Prn = 0;
		SD_Index = -1;
		for (int i = 0; i < 2; i++)
		{
			ddP[i] = 0.0; ddL[i] = 0.0;
		}
	}
};
//卫星组双差数据
struct DDEPOCHOBS
{
	GPSTIME Time;
	short GPS_Prn, BDS_Prn;
	int GPS_SD_Index, BDS_SD_Index;
	int GPSNum, BDSNum;
	DDOBS GPSDDObs[MAXGPSNUM - 1];
	DDOBS BDSDDObs[MAXBDSNUM - 1];
	DDEPOCHOBS()
	{
		GPS_Prn = BDS_Prn = -1;
		GPS_SD_Index = BDS_SD_Index = -1;
		GPSNum = BDSNum = 0;
	}
};

/* 每个历元单点定位和测速的结果及其精度指标 */
struct PPRESULT
{
	GPSTIME Time;
	double Position[3];
	double Velocity[3];
	double RcvClkOft[2];               /* 0 为GPS钟差; 1=BDS钟差 */
	double RcvClkSft;
	double PDOP, SigmaPos, SigmaVel;  // 精度指标
	short  GPSSatNum, BDSSatNum;      /* 单点定位使用的GPS卫星数 */
	short  AllSatNum;                /* 观测历元的所有卫星数   */
	bool   IsSuccess;                /* 单点定位是否成功, 1为成功, 0为失败 */

	PPRESULT()
	{
		for (int i = 0; i < 3; i++)		Position[i] = Velocity[i] = 0.0;
		RcvClkOft[0] = RcvClkOft[1] = RcvClkSft = 0.0;
		PDOP = SigmaPos = SigmaVel = 999.9;
		GPSSatNum = BDSSatNum = AllSatNum = 0;
		IsSuccess = false;
	}
};

/*  RTK定位的数据定义  */
struct RAWDAT {
	EPOCHOBSDATA BasEpk;
	EPOCHOBSDATA RovEpk;
	SDEPOCHOBS SdObs;
	DDOBS DDObs;
	GPSEPHREC GpsEph[MAXGPSNUM], BdsEph[MAXBDSNUM];
};

struct RTKEKF
{
	GPSTIME Time;
	double X[3 + MAXCHANNUM * 2], P[(3 + MAXCHANNUM * 2)*(3 + MAXCHANNUM * 2)];
	int Index[MAXCHANNUM], nSats, nPos[MAXCHANNUM];
	int FixAmb[MAXCHANNUM];          // 时间更新后上个历元已经固定并传递的模糊度， 1=已固定，-1=未固定或有周跳
	DDOBS DDObs, CurDDObs;           // 上一个历元和当前历元的双差观测值信息
	SDEPOCHOBS SDObs;                 // 上一个历元的单差观测值
	double X0[3 + MAXCHANNUM * 2], P0[(3 + MAXCHANNUM * 2)*(3 + MAXCHANNUM * 2)];  // 状态备份
	bool IsInit;                      // 滤波是否初始化

	RTKEKF() {
		IsInit = false;
		nSats = 0;
		for (int i = 0; i < MAXCHANNUM; i++) nPos[i] = Index[i] = FixAmb[i] = -1;
		for (int i = 0; i < 3 + MAXCHANNUM * 2; i++) {
			X[i] = X0[i] = 0.0;
			for (int j = 0; j < 3 + MAXCHANNUM * 2; j++) P[i*(3 + MAXCHANNUM * 2) + j] = P0[i*(3 + MAXCHANNUM * 2) + j] = 0.0;
		}
	}
};

struct ROVERCFGINFO   // 配置信息
{
	short  IsFileData, RTKProcMode;      // 1=FILE, 0=COM, 1=EKF, 2=LSQ
	int    RovPort, RovBaud;             // COM端口设置
	char   BasNetIP[20], RovNetIP[20];   // ip address
	short  BasNetPort, RovNetPort;       // port
	double CodeNoise, CPNoise;           // 伪距噪声
	double ElevThreshold;                // 高度角阈值
	double RatioThres;                   // Ratio检验阈值

	char  BasObsDatFile[256], RovObsDatFile[256];    //  观测数据的文件名
	char  ResFile[256];            //  结果数据文件名


	ROVERCFGINFO()
	{
		IsFileData = RTKProcMode = 1;
		RovPort = RovBaud = BasNetPort = RovNetPort = 0;
		CodeNoise = CPNoise = ElevThreshold = 0.0;
		RatioThres = 3.0;
	}
};
