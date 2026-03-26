#include <iostream>
#include <fstream>
#include <iomanip>
#include <cstdio>
#include <cmath>
#include <sys/stat.h>  // 用于跨平台目录创建
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>    // 用于 usleep
#endif
#include "single_diff.h"
#include "RTKTime.h"
#include "Decode.h"
#include "struct.h"
#include "const.h"
#include "Error.h"
#include "fuhong.h"
#include "sockets.h"

// 坐标转换：ECEF到ENU（站心坐标系）
void ECEF2ENU(double refX, double refY, double refZ, double dx, double dy, double dz, double& dE, double& dN, double& dU) {
	// 计算参考点的经纬度（弧度）
	double lat = atan2(refZ, sqrt(refX * refX + refY * refY));
	double lon = atan2(refY, refX);

	// 旋转矩阵（ECEF到ENU）
	double sinLat = sin(lat), cosLat = cos(lat);
	double sinLon = sin(lon), cosLon = cos(lon);

	dE = -sinLon * dx - cosLon * sinLat * dy + cosLon * cosLat * dz;
	dN = cosLon * dx - sinLon * sinLat * dy + sinLon * cosLat * dz;
	dU = cosLat * dy + sinLat * dz;
}

// 将 M 转为 column-major 的 std::vector<double>
std::vector<double> M_to_rowmaj(const M& mat) {
	std::vector<double> v;
	v.resize(mat.rows * mat.cols);
	for (int i = 0; i < mat.rows; ++i) {
		for (int j = 0; j < mat.cols; ++j) {
			v[i * mat.cols + j] = mat.data[i][j];
		}
	}
	return v;
}

void M_from_colmaj(M& mat, const double* vec_ptr, int vec_len) {
	if (!vec_ptr) throw std::invalid_argument("M_from_colmaj: null pointer");
	if (vec_len != mat.rows * mat.cols) throw std::invalid_argument("M_from_colmaj: size mismatch");
	for (int j = 0; j < mat.cols; ++j) {
		for (int i = 0; i < mat.rows; ++i) {
			mat.data[i][j] = vec_ptr[j * mat.rows + i];
		}
	}
}

double* M_to_colmaj_new(const M& mat) {
	int n = mat.rows * mat.cols;
	double* arr = new double[n];
	for (int j = 0; j < mat.cols; ++j)
		for (int i = 0; i < mat.rows; ++i)
			arr[j * mat.rows + i] = mat.data[i][j];
	return arr;
}

using namespace std;

// 创建目录（如果不存在）
void createDirectory(const string& path) {
#ifdef _WIN32
    _mkdir(path.c_str());
#else
    mkdir(path.c_str(), 0777);
#endif
}

int mode;
int main() {
	// 创建输出目录
	const string outputDir = "./output";
	createDirectory(outputDir);

	// 初始化输出文件
	ofstream enuFile(outputDir + "/ENU_Errors.txt");         // ENU误差
	ofstream satCountFile(outputDir + "/Satellite_Counts.txt");  // 卫星数量
	ofstream fixStatusFile(outputDir + "/Fix_Status.txt");   // 固定解状态

	// 设置输出精度（便于MATLAB读取）
	enuFile << fixed << setprecision(6);
	satCountFile << fixed << setprecision(0);
	fixStatusFile << fixed << setprecision(0);

	// 写入文件头（列说明）
	enuFile << "Week SOW E(m) N(m) U(m)\n";
	satCountFile << "Week SOW GPS_Num BDS_Num\n";
	fixStatusFile << "Week SOW Is_Fixed(1=Yes,0=No)\n";

	cout << "请选择运行模式：" << endl;
	cout << "0 - 实时模式（网络Socket连接）" << endl;
	cout << "1 - 文件模式（读取本地BIN文件）" << endl;
	cout << "输入模式编号（0或1）：";
	cin >> mode;

	rawdata raw{};
	M result(1, 1);
	M Qnn(1, 1);
	vector<double> Ambi;
	int timeStatus;
	double dt = 1.0;
	int epoch = 0;

	if (mode == 1) {
		FILE* FBase = nullptr;
		FILE* FRover = nullptr;
		const char* baseFile = "./data/oem719-202510311730-base.bin";
		const char* roverFile = "./data/oem719-202510311730-rover.bin";

#ifdef _WIN32
		if (fopen_s(&FBase, baseFile, "rb") != 0 || !FBase) {
#else
		FBase = fopen(baseFile, "rb");
		if (!FBase) {
#endif
			cerr << "无法打开基站文件: " << baseFile << endl;
			return -1;
		}
#ifdef _WIN32
		if (fopen_s(&FRover, roverFile, "rb") != 0 || !FRover) {
#else
		FRover = fopen(roverFile, "rb");
		if (!FRover) {
#endif
			cerr << "无法打开流动站文件: " << roverFile << endl;
			fclose(FBase);
			return -1;
		}

		cout << "========== RTK 文件模式启动 ==========" << endl;

		while (true) {
			timeStatus = TimeCom(FBase, FRover, &raw, dt);
			if (timeStatus < 0) {
				cout << "[Info] 文件读取结束。" << endl;
				break;
			}
			if (timeStatus == 0) {
				cout << "[Warn] 时间不同步，跳过当前历元。" << endl;
				continue;
			}

			epoch++;
			cout << "\n========== Epoch " << epoch << " ==========" << endl;
			cout << "[Info] Rover卫星数 = " << raw.rover.epoData.SatNum
				<< ", Base卫星数 = " << raw.base.epoData.SatNum << endl;

			vector<string> AmbPrnInfo;
			bool ok = RTK_LSQ(&raw, &result, Ambi, Qnn, AmbPrnInfo);
			if (!ok) {
				cout << "[Fail] RTK_LSQ 浮点解算失败或卫星数不足。" << endl;
				continue;
			}

			// 计算ECEF基线误差
			double ddX = raw.rover.ComPos.Pos[0] - raw.base.pos.Pos[0];
			double ddY = raw.rover.ComPos.Pos[1] - raw.base.pos.Pos[1];
			double ddZ = raw.rover.ComPos.Pos[2] - raw.base.pos.Pos[2];

			// 转换为ENU误差（以基站为参考点）
			double dE, dN, dU;
			ECEF2ENU(raw.base.pos.Pos[0], raw.base.pos.Pos[1], raw.base.pos.Pos[2], ddX, ddY, ddZ, dE, dN, dU);

			// 统计GPS和BDS卫星数量
			int gpsNum = 0, bdsNum = 0;
			for (int i = 0; i < raw.rover.epoData.SatNum; i++) {
				if (raw.rover.epoData.SatObs[i].System == GPS) gpsNum++;
				else if (raw.rover.epoData.SatObs[i].System == BDS) bdsNum++;
			}

			// 模糊度固定流程
			int nAmb = (int)Ambi.size();
			M Q_amb = Qnn;
			if (Qnn.rows == nAmb + 3 && Qnn.cols == nAmb + 3) {
				for (int k = 0; k < 3; ++k)
					Q_amb = Q_amb.submatrix(0, 0);
			}
			else {
				cout << "[Warn] Qnn维度异常: " << Qnn.rows << "×" << Qnn.cols << endl;
			}

			M Q_ab = Qnn;
			if (Qnn.rows == nAmb + 3 && Qnn.cols == nAmb + 3) {
				for (int k = 0; k < 3; ++k) Q_ab = Q_ab.removeCol(0);
				for (int n = 0; n < nAmb; n++) Q_ab = Q_ab.removeRow(3);
			}
			else {
				cout << "[Warn] Qnn维度异常: " << Qnn.rows << "×" << Qnn.cols << endl;
			}

			// LAMBDA模糊度固定
			cout << "[Step] 开始 LAMBDA 模糊度固定..." << endl;
			M a(nAmb, 1);
			for (int i = 0; i < nAmb; i++) a.data[i][0] = Ambi[i];

			int m = 2;
			vector<double> a_col = M_to_rowmaj(a);
			vector<double> Q_col = M_to_rowmaj(Q_amb);
			vector<double> F_col(nAmb * m, 0.0);
			vector<double> s_col(m, 0.0);
			int info = lambda_solve(nAmb, m, a_col.data(), Q_col.data(), F_col.data(), s_col.data());

			bool isFixed = false;
			if (info == 0) {
				double ratio = (s_col[1] > 1e-10) ? (s_col[1] / s_col[0]) : 0.0;
				cout << "[LAMBDA] ratio = " << ratio << endl;

				if (ratio > 1.0) {
					M result_fixed(3, 1);
					isFixed = RTK_Fixed_Position(nAmb, &raw, Ambi, F_col, Q_amb, Q_ab, result_fixed);
					if (isFixed) {
						cout << "dx: " << result_fixed.data[0][0]
							<< "  dy: " << result_fixed.data[1][0]
							<< "  dz: " << result_fixed.data[2][0] << endl;
						// 更新ENU误差为固定解结果
						ECEF2ENU(raw.base.pos.Pos[0], raw.base.pos.Pos[1], raw.base.pos.Pos[2],
							result_fixed.data[0][0], result_fixed.data[1][0], result_fixed.data[2][0],
							dE, dN, dU);
					}
				}
			}

			// 写入结果到文件（时间用GPS周和周内秒）
			GPSTIME currTime = raw.rover.epoData.Time;
			enuFile << currTime.Week << " " << currTime.SecOfWeek << " " << dE << " " << dN << " " << dU << "\n";
			satCountFile << currTime.Week << " " << currTime.SecOfWeek << " " << gpsNum << " " << bdsNum << "\n";
			fixStatusFile << currTime.Week << " " << currTime.SecOfWeek << " " << (isFixed ? 1 : 0) << "\n";
		}

		fclose(FBase);
		fclose(FRover);
	}
	else if (mode == 0) {
		SOCKET base_sockets;
		SOCKET rover_sockets;

		if (!OpenSocket(base_sockets, "8.148.22.229", 7002)) {
			cout << "base连接ip失败" << endl;
			return -1;
		}
		if (!OpenSocket(rover_sockets, "8.148.22.229", 5002)) {
			cout << "rover连接ip失败" << endl;
			CloseSocket(base_sockets);
			return -1;
		}

		cout << "========== RTK 实时模式启动 ==========" << endl;

		while (true) {
#ifdef _WIN32
			Sleep(980);
#else
			usleep(980 * 1000);  // 980毫秒 = 980,000微秒
#endif
			timeStatus = TimeSyn_ip(&rover_sockets, &base_sockets, &raw, dt);
			if (timeStatus < 0) {
				cout << "[Info] 网络断开，结束RTK进程。" << endl;
				break;
			}
			if (timeStatus == 0) {
				cout << "[Warn] 时间不同步，等待下一历元..." << endl;
				continue;
			}

			epoch++;
			cout << "\n========== Epoch " << epoch << " ==========" << endl;
			cout << "[Info] Rover卫星数 = " << raw.rover.epoData.SatNum
				<< ", Base卫星数 = " << raw.base.epoData.SatNum << endl;

			vector<string> AmbPrnInfo;
			bool ok = RTK_LSQ(&raw, &result, Ambi, Qnn, AmbPrnInfo);
			if (!ok) {
				cout << "[Fail] RTK_LSQ 浮点解算失败或卫星数不足。" << endl;
				continue;
			}

			// 计算ECEF基线误差
			double ddX = raw.rover.ComPos.Pos[0] - raw.base.pos.Pos[0];
			double ddY = raw.rover.ComPos.Pos[1] - raw.base.pos.Pos[1];
			double ddZ = raw.rover.ComPos.Pos[2] - raw.base.pos.Pos[2];

			// 转换为ENU误差
			double dE, dN, dU;
			ECEF2ENU(raw.base.pos.Pos[0], raw.base.pos.Pos[1], raw.base.pos.Pos[2], ddX, ddY, ddZ, dE, dN, dU);

			// 统计GPS和BDS卫星数量
			int gpsNum = 0, bdsNum = 0;
			for (int i = 0; i < raw.rover.epoData.SatNum; i++) {
				if (raw.rover.epoData.SatObs[i].System == GPS) gpsNum++;
				else if (raw.rover.epoData.SatObs[i].System == BDS) bdsNum++;
			}

			// 模糊度固定流程
			int nAmb = (int)Ambi.size();
			M Q_amb = Qnn;
			if (Qnn.rows == nAmb + 3 && Qnn.cols == nAmb + 3) {
				for (int k = 0; k < 3; ++k)
					Q_amb = Q_amb.submatrix(0, 0);
			}
			else {
				cout << "[Warn] Qnn维度异常: " << Qnn.rows << "×" << Qnn.cols << endl;
			}

			M Q_ab = Qnn;
			if (Qnn.rows == nAmb + 3 && Qnn.cols == nAmb + 3) {
				for (int k = 0; k < 3; ++k) Q_ab = Q_ab.removeCol(0);
				for (int n = 0; n < nAmb; n++) Q_ab = Q_ab.removeRow(3);
			}
			else {
				cout << "[Warn] Qnn维度异常: " << Qnn.rows << "×" << Qnn.cols << endl;
			}

			// LAMBDA模糊度固定
			cout << "[Step] 开始 LAMBDA 模糊度固定..." << endl;
			M a(nAmb, 1);
			for (int i = 0; i < nAmb; i++) a.data[i][0] = Ambi[i];

			int m = 2;
			vector<double> a_col = M_to_rowmaj(a);
			vector<double> Q_col = M_to_rowmaj(Q_amb);
			vector<double> F_col(nAmb * m, 0.0);
			vector<double> s_col(m, 0.0);
			int info = lambda_solve(nAmb, m, a_col.data(), Q_col.data(), F_col.data(), s_col.data());

			bool isFixed = false;
			if (info == 0) {
				double ratio = (s_col[1] > 1e-10) ? (s_col[1] / s_col[0]) : 0.0;
				cout << "[LAMBDA] ratio = " << ratio << endl;

				if (ratio > 3.0) {
					M result_fixed(3, 1);
					isFixed = RTK_Fixed_Position(nAmb, &raw, Ambi, F_col, Q_amb, Q_ab, result_fixed);
					if (isFixed) {
						cout << "dx: " << result_fixed.data[0][0]
							<< "  dy: " << result_fixed.data[1][0]
							<< "  dz: " << result_fixed.data[2][0] << endl;
						// 更新ENU误差为固定解结果
						ECEF2ENU(raw.base.pos.Pos[0], raw.base.pos.Pos[1], raw.base.pos.Pos[2],
							result_fixed.data[0][0], result_fixed.data[1][0], result_fixed.data[2][0],
							dE, dN, dU);
					}
				}
			}

			// 写入结果到文件
			GPSTIME currTime = raw.rover.epoData.Time;
			enuFile << currTime.Week << " " << currTime.SecOfWeek << " " << dE << " " << dN << " " << dU << "\n";
			satCountFile << currTime.Week << " " << currTime.SecOfWeek << " " << gpsNum << " " << bdsNum << "\n";
			fixStatusFile << currTime.Week << " " << currTime.SecOfWeek << " " << (isFixed ? 1 : 0) << "\n";
		}

		CloseSocket(base_sockets);
		CloseSocket(rover_sockets);
	}

	// 关闭文件流
	enuFile.close();
	satCountFile.close();
	fixStatusFile.close();
	return 0;
}