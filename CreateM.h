#pragma once
#include <iostream>
#include <stdexcept>  // 用于异常处理（非法参数、内存分配失败）

// 核心函数M：创建rows行cols列的二维double数组，返回数组指针
double** MA(int rows, int cols);

// 辅助函数1：释放二维double数组的内存（必须调用，避免内存泄漏）
void freeDoubleMatrix(double** arr, int rows);
//矩阵转置,rows:行数,cols:列数
double** transposeMatrix(double** matrix, int rows, int cols);
// 矩阵加法：两个rows×cols的矩阵相加，结果仍为rows×cols的矩阵
double** addMatrix(double** matrix1, double** matrix2, int rows, int cols);
// 矩阵乘法：rows1×cols1的矩阵乘以cols1×rows2的矩阵，结果为rows1×rows2的矩阵
double** multiplyMatrix(double** matrix1, int rows1, int cols1, double** matrix2, int rows2, int cols2);