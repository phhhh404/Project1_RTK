#pragma once
#include <vector>
#include <stdexcept>
#include"M_new.h"

// 将 M 转为 column-major 的 std::vector<double>
// 列主序存储： element (i,j) -> vec[j*rows + i]
std::vector<double> M_to_colmaj(const M& mat) {
	std::vector<double> v;
	v.resize(mat.rows * mat.cols);
	for (int j = 0; j < mat.cols; ++j) {
		for (int i = 0; i < mat.rows; ++i) {
			v[j * mat.rows + i] = mat.data[i][j];
		}
	}
	return v;
}

// 将列主序的一维数组（长度 = rows*cols）填回 M（用于把 lambda 的结果还原回 M）
// 参数 vec 可以是 std::vector<double> 或 C 风格 double*
// 如果 vec_ptr == nullptr 或 size 不匹配会抛出异常
void M_from_colmaj(M& mat, const double* vec_ptr, int vec_len) {
	if (!vec_ptr) throw std::invalid_argument("M_from_colmaj: null pointer");
	if (vec_len != mat.rows * mat.cols) throw std::invalid_argument("M_from_colmaj: size mismatch");
	for (int j = 0; j < mat.cols; ++j) {
		for (int i = 0; i < mat.rows; ++i) {
			mat.data[i][j] = vec_ptr[j * mat.rows + i];
		}
	}
}

// 便利函数：为 column-major 分配 C-style 数组并复制数据（需要调用方 delete[]）
// 如果你要把数据传给旧的 lambda C API（需要 double*），使用该函数。
double* M_to_colmaj_new(const M& mat) {
	int n = mat.rows * mat.cols;
	double* arr = new double[n];
	for (int j = 0; j < mat.cols; ++j)
		for (int i = 0; i < mat.rows; ++i)
			arr[j * mat.rows + i] = mat.data[i][j];
	return arr; // 用完请 delete[] arr;
}