
#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>



#include <cmath>
#include <vector>
#include <cstdio>
#include "RTKTime.h"
#include "Decode.h"

// ===========================================================
//   文件模式下：基站与流动站时间同步函数（最终版）
// ===========================================================

int TimeCom(FILE* FObs_base, FILE* FObs_rover, rawdata* rawdata, double dt)
{
	static unsigned char buff_base[MAXRAWLEN], buff_rover[MAXRAWLEN];
	static int lenD_base = 0, lenD_rover = 0;
	double delta_t = 0;
	int lenR_base, lenR_rover;

	while (!feof(FObs_rover))
	{
		lenR_rover = fread(buff_rover + lenD_rover, sizeof(unsigned char),MAXRAWLEN - lenD_rover, FObs_rover);
		if (lenR_rover <= 0) return -1;
		lenD_rover += lenR_rover;
		if (DecodeNovOem7Dat(buff_rover, lenD_rover,&rawdata->rover.epoData,rawdata->rover.gps,rawdata->rover.bds,&rawdata->rover.pos) == 1)break;
	}

	delta_t = (rawdata->rover.epoData.Time.Week - rawdata->base.epoData.Time.Week) * 604800.0 +
		(rawdata->rover.epoData.Time.SecOfWeek - rawdata->base.epoData.Time.SecOfWeek);

	if (fabs(delta_t) < 0.5 * dt) return 1;

	while (!feof(FObs_base))
	{
		lenR_base = fread(buff_base + lenD_base, sizeof(unsigned char),
			MAXRAWLEN - lenD_base, FObs_base);
		if (lenR_base <= 0) return -1;

		lenD_base += lenR_base;

		if (DecodeNovOem7Dat(buff_base, lenD_base,&rawdata->base.epoData,rawdata->base.gps,rawdata->base.bds,
			&rawdata->base.pos) == 1)
		{
			delta_t = (rawdata->rover.epoData.Time.Week - rawdata->base.epoData.Time.Week) * 604800.0 +
				(rawdata->rover.epoData.Time.SecOfWeek - rawdata->base.epoData.Time.SecOfWeek);

			if (fabs(delta_t) < 0.5 * dt) return 1;
			else if (delta_t < -0.5 * dt) return 0;
			else if (delta_t > 0.5) continue;
		}
	}
	return 0;
}


//int TimeSyn_ip(SOCKET* NetGps1, SOCKET* NetGps2, rawdata* rawdata, double dt)
//{
//	static int len_used_rover = MAXRAWLEN;
//	static int len_used_base = MAXRAWLEN;
//	static std::vector<unsigned char> buff_rover(MAXRAWLEN);
//	static std::vector<unsigned char> buff_base(MAXRAWLEN);
//
//	int recv_rover = recv(*NetGps1, reinterpret_cast<char*>(buff_rover.data()) + MAXRAWLEN - len_used_rover, len_used_rover, 0);
//	if (recv_rover <= 0) {
//		std::cerr << "[Error] 流动站网络接收失败或断开连接。" << std::endl;
//		return -1;  // 网络中断
//	}
//
//	DecodeNovOem7Dat(buff_rover.data(), len_used_rover,
//		&rawdata->rover.epoData, rawdata->rover.gps,
//		rawdata->rover.bds, &rawdata->rover.pos);
//
//	int recv_base = recv(*NetGps2, reinterpret_cast<char*>(buff_base.data()) + MAXRAWLEN - len_used_base, len_used_base, 0);
//	if (recv_base <= 0) {
//		std::cerr << "[Error] 基站网络接收失败或断开连接。" << std::endl;
//		return -1;
//	}
//
//	DecodeNovOem7Dat(buff_base.data(), len_used_base,
//		&rawdata->base.epoData, rawdata->base.gps,
//		rawdata->base.bds, &rawdata->base.pos);
//
//	// ---- 计算时间差（单位：秒） ----
//	double t_rover = rawdata->rover.epoData.Time.Week * 604800.0 + rawdata->rover.epoData.Time.SecOfWeek;
//	double t_base = rawdata->base.epoData.Time.Week  * 604800.0 + rawdata->base.epoData.Time.SecOfWeek;
//	double delta_t = t_rover - t_base;
//
//	// ---- 同步判定逻辑（与TimeCom保持一致） ----
//	if (std::fabs(delta_t) < 0.5 * dt) {
//		//  时间同步成功
//		return 1;
//	}
//	else if (delta_t < -0.5 * dt) {
//		
//		std::cout << "[Warn] Rover时间提前，跳过当前历元。" << std::endl;
//		return 0;
//	}
//	else if (delta_t > 0.5 * dt) {
//		//  流动站数据太晚，继续接收基站数据
//		std::cout << "[Warn] Base时间落后，等待同步..." << std::endl;
//		return 0;
//	}
//	else {
//		// 理论不会进入，但保底返回
//		return 0;
//	}
//}


int TimeSyn_ip(SOCKET* NetGps1, SOCKET* NetGps2, rawdata* rawdata, double dt)
{
	static std::vector<unsigned char> buff_rover(MAXRAWLEN);
	static std::vector<unsigned char> buff_base(MAXRAWLEN);
	static int len_rover = 0;
	static int len_base = 0;

	// ===================== Rover 接收 =====================
	int recv_r = recv(*NetGps1, (char*)buff_rover.data() + len_rover,
		MAXRAWLEN - len_rover, 0);
	if (recv_r <= 0) {
		std::cerr << "[Error] Rover 接收数据失败或连接断开" << std::endl;
		return -1;  // 网络断开
	}
	len_rover += recv_r;
	std::cout << "[Debug] Rover接收数据，接收到字节数：" << recv_r << ", 当前 len_rover = " << len_rover << std::endl;

	int used_r = DecodeNovOem7Dat(buff_rover.data(), len_rover,
		&rawdata->rover.epoData,
		rawdata->rover.gps,
		rawdata->rover.bds,
		&rawdata->rover.pos);

	// 增加合法性检查，确保 used_r 不超过缓冲区大小
	if (used_r < 0 || used_r > len_rover) {
		std::cerr << "[Error] Invalid used_r=" << used_r << " len_rover=" << len_rover << std::endl;
		len_rover = 0;  // 清空缓冲区，避免错误数据
		return 0;
	}

	// 如果解码成功，移动缓冲区内容
	if (used_r > 0) {
		memmove(buff_rover.data(), buff_rover.data() + used_r,
			len_rover - used_r);
		len_rover -= used_r;
	}

	// ===================== Base 接收 =====================
	int recv_b = recv(*NetGps2, (char*)buff_base.data() + len_base,
		MAXRAWLEN - len_base, 0);
	if (recv_b <= 0) {
		std::cerr << "[Error] Base 接收数据失败或连接断开" << std::endl;
		return -1;  // 网络断开
	}
	len_base += recv_b;
	std::cout << "[Debug] Base接收数据，接收到字节数：" << recv_b << ", 当前 len_base = " << len_base << std::endl;

	int used_b = DecodeNovOem7Dat(buff_base.data(), len_base,
		&rawdata->base.epoData,
		rawdata->base.gps,
		rawdata->base.bds,
		&rawdata->base.pos);

	// 增加合法性检查，确保 used_b 不超过缓冲区大小
	if (used_b < 0 || used_b > len_base) {
		std::cerr << "[Error] Invalid used_b=" << used_b << " len_base=" << len_base << std::endl;
		len_base = 0;  // 清空缓冲区，避免错误数据
		return 0;
	}

	// 如果解码成功，移动缓冲区内容
	if (used_b > 0) {
		memmove(buff_base.data(), buff_base.data() + used_b,
			len_base - used_b);
		len_base -= used_b;
	}

	// ------------------ 时间同步部分 ------------------
	if (rawdata->rover.epoData.SatNum == 0 ||
		rawdata->base.epoData.SatNum == 0)
		return 0;

	// 计算时间差
	double tR = rawdata->rover.epoData.Time.Week * 604800.0 +
		rawdata->rover.epoData.Time.SecOfWeek;
	double tB = rawdata->base.epoData.Time.Week * 604800.0 +
		rawdata->base.epoData.Time.SecOfWeek;

	double dtAB = tR - tB;

	// 如果时间差在 dt 阈值内，认为同步成功
	if (fabs(dtAB) < dt * 0.5) return 1;

	// 如果时间差过大，跳过当前历元
	if (dtAB < -dt * 0.5) return 0;
	if (dtAB > dt * 0.5) return 0;

	return 0;
}

